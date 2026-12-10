"""One checked entry for the supported bench's reviewed Q2/Q3 rise.

Defaults to read-only checks. No historical result selection, automatic retry,
gripper movement, homing, or reset from an unsupported pose.
"""
import argparse
import json
import math
import signal
import time
from pathlib import Path

from .commissioning import healthy, motor_flags, probe, reset_supported_stop, ENABLE_SPEED_POLICY
from collection.following import SpeedMonitor
from collection.settings import settings,parameter,SETTINGS_PATH
from collection.robot_bridge import PiperRobot
from .supported_hold import degrees, in_limits, send_joints, execute as step
from collection.timeline import ROOT, config, now, read, vector, write


def validate_config(p, station):
    if (p.get('kind') != 'supported_q23_rise_v1' or p.get('can') != station['can']
            or p.get('firmware') != station['expected_firmware']):
        raise ValueError('初始化配置与设备不符')
    if not p['waypoints_q23_deg']:raise ValueError('起身路径为空')
    for q in p['waypoints_q23_deg']:
        if not in_limits(vector(q,2),p['joint_limits_deg'][1:3]):raise ValueError('路径超过关节自身范围')
    for key in ('park_bounds_deg','joint_limits_deg'):
        if len(p[key])!=6:raise ValueError('需要六个关节范围')
        for pair in p[key]:
            lo,hi=vector(pair,2)
            if lo>=hi:raise ValueError('关节范围无效')
    for key in ('step_deg','intermediate_hold_s','final_hold_s'):
        if vector([p[key]],1)[0]<=0:raise ValueError(key)
    soft,hard,duration=vector([p['motion_speed_policy'][k] for k in
        ('speed_soft_mrad_s','speed_hard_mrad_s','speed_confirm_s')],3)
    if not 0<soft<hard or duration<=0:raise ValueError('速度监测参数无效')


def classify(fb, p):
    q = degrees(fb)
    if in_limits(q, p['park_bounds_deg']): return 'parked'
    if (all(p['park_bounds_deg'][i][0] <= q[i] <= p['park_bounds_deg'][i][1] for i in (0,3,4,5))
            and max(abs(a-b) for a,b in zip(q[1:3], p['waypoints_q23_deg'][-1])) <= p['ready_tolerance_deg']
            and in_limits(q, p['joint_limits_deg'])):
        return 'ready'
    raise ValueError('当前位置既非本工位停放区也非目标初态；不自动恢复、使能或续走')


def targets(base, p):
    result = []
    current = list(base)
    for index, q23 in enumerate(p['waypoints_q23_deg']):
        goal = list(current)
        goal[1:3] = q23
        # Escape the small out-of-limit unpowered park in one <=3 degree step.
        count = 1 if index == 0 else math.ceil(max(abs(a-b) for a,b in zip(goal,current))/p['step_deg'])
        if index == 0 and max(abs(a-b) for a,b in zip(goal,current)) > p['max_first_step_deg']:
            raise ValueError('停放位置无法通过已核对的小步进入有效范围')
        for i in range(1, count+1):
            result.append([a+(b-a)*i/count for a,b in zip(current,goal)])
        current = goal
    return result


def fallback(robot, safety, p, clock):
    """Prefer enabled measured joint hold; damping only when that is unavailable."""
    fb = None
    try:
        fb = robot.read()
        healthy(fb, clock(), safety, speed_limit_mrad_s=None)
        q = degrees(fb)
        if (not all(motor_flags(fb)) or fb['device']['ctrl_mode'] != 1
                or fb['device']['mode_feed'] != 1 or not in_limits(q,p['joint_limits_deg'])):
            raise ValueError('当前状态不能生成关节保持目标')
        send_joints(robot,q)
        return dict(fallback='hold_requested', fallback_target_deg=q)
    except BaseException as exc:
        try:
            robot.stop(fb,safety)
            return dict(fallback='damped_stop_requested',hold_error=str(exc))
        except BaseException as stop_error:
            return dict(fallback='stop_unconfirmed',stop_error=str(stop_error))


def run(robot, station, safety, p, record, execute=False, site_ready=False, clock=now, sleep=time.sleep):
    stage = '检查'
    changed = False
    fb = None
    def phase(name, **values):
        nonlocal stage
        stage = name
        record(dict(event='stage',stage=stage,t=clock(),**values))
    try:
        validate_config(p,station)
        if execute and not site_ready: raise ValueError('执行需要现场确认支撑、空爪、整段路径和人员退出')
        phase('检查')
        deadline = clock()+p['preflight_timeout_s']
        while True:
            fb = robot.read()
            if (fb['valid'] and 0 <= clock()-fb['source_s'] <= safety['max_feedback_age_s']
                    and fb['device'].get('firmware_matches')): break
            if clock() >= deadline: raise ValueError('等待新鲜设备反馈超时')
            sleep(p['poll_s'])
        location = classify(fb,p)
        baseline = degrees(fb)
        recovering = fb['device'].get('arm_status') == 1
        if recovering and location != 'parked': raise ValueError('停止状态仅能在确认的支撑停放区恢复')
        flags = motor_flags(fb)
        if any(flags) and not all(flags): raise ValueError('六个电机使能不一致，请先核对设备状态')
        monitor = SpeedMonitor(p['motion_speed_policy'] if location=='ready' else ENABLE_SPEED_POLICY)
        started = clock()
        while clock()-started < p['preflight_s']:
            fb = robot.read()
            checked = dict(fb)
            d = fb['device']
            if recovering:
                if (d.get('arm_status')!=1 or d.get('ctrl_mode')!=0 or d.get('err_code')!=0
                        or any(c & 0xbf for c in d['motor_status_codes']) or d.get('gripper_status_code',0) & 0x3f):
                    raise ValueError('停止状态伴随其他故障，拒绝自动恢复')
                checked['fault'] = False  # Only this exact stop state is recoverable.
            healthy(checked,clock(),safety,speed_limit_mrad_s=None)
            monitor.update(checked,clock())
            if max(abs(a-b) for a,b in zip(degrees(fb),baseline)) > p['joint_still_deg']:
                raise ValueError('检查期间机械臂未停稳')
            if motor_flags(fb)!=flags: raise ValueError('检查期间使能状态发生变化')
            if any(clock()-robot.raw.last.get(i,-100)<p['external_control_quiet_s'] for i in [*range(0x150,0x160),0x471]):
                raise ValueError('检测到其他控制来源，请先退出旧服务并关闭主臂')
            record(dict(event='preflight',t=clock(),feedback=fb))
            sleep(p['poll_s'])
        d=fb['device']
        if not recovering and not (d['ctrl_mode']==0 or (d['ctrl_mode']==1 and d.get('mode_feed')==1)):
            raise ValueError('当前不是待机或关节保持模式')
        if location=='ready' and (not all(flags) or d['ctrl_mode']!=1 or d.get('mode_feed')!=1):
            raise ValueError('目标初态未在使能关节保持，不在悬空位置自动使能')
        planned = targets(baseline,p) if location=='parked' else []
        record(dict(event='plan',location=location,reset_required=recovering,steps=len(planned),
                    baseline_deg=baseline,target_deg=planned[-1] if planned else baseline))
        if not execute:
            return dict(result='check_passed',stage=stage,location=location,reset_required=recovering,
                        steps=len(planned),target_deg=planned[-1] if planned else baseline,feedback=fb)
        if recovering:
            phase('支撑位恢复')
            changed=True
            result=reset_supported_stop(robot,safety,record,clock,sleep)
            if result['result']=='aborted': return dict(result,stage=stage)
            # Let our reset leave the quiet-bus observation window.
            sleep(p['post_reset_wait_s'])
            fb=result['feedback']
        if not all(motor_flags(fb)):
            phase('使能观察')
            changed=True
            result=probe(robot,safety,'enable-only',record,clock,sleep)
            if result['result']=='aborted': return dict(result,stage=stage)
            fb=result['feedback']
        if planned:
            # Do not silently accept drift during enable as a new route baseline.
            if max(abs(a-b) for a,b in zip(degrees(fb),baseline)) > p['joint_still_deg']:
                raise ValueError('使能后位置偏离检查基线，请核对后再启动')
            previous=baseline
            for i,target in enumerate(planned,1):
                phase('低速起身',step=i,total=len(planned))
                fb=robot.read()
                base=degrees(fb)
                if max(abs(a-b) for a,b in zip(base,previous))>p['path_tolerance_deg']:
                    raise ValueError('机械臂偏离预定起身路径')
                if max(abs(base[j]-baseline[j]) for j in (0,3,4,5))>p['path_tolerance_deg']:
                    raise ValueError('不参与起身的关节发生偏移')
                goal=[target[j] if j in (1,2) else base[j] for j in range(6)]
                plan=dict(can=station['can'],firmware=station['expected_firmware'],baseline_deg=base,
                          target_deg=goal,limits_deg=p['joint_limits_deg'],
                          start_mode='standby' if fb['device']['ctrl_mode']==0 else 'joint_hold',
                          max_endpoint_displacement_mm=p['max_endpoint_displacement_mm'] if i==1 else p['max_later_endpoint_displacement_mm'])
                changed=True
                result=step(robot,station,safety,plan,record,clock,sleep,
                            speed_policy=p['motion_speed_policy'],
                            hold_seconds=p['final_hold_s'] if i==len(planned) else p['intermediate_hold_s'])
                if result['result']=='aborted':
                    if 'fallback' not in result: result.update(fallback(robot,safety,p,clock))
                    return dict(result,stage=stage,step=i)
                fb=result['feedback']
                previous=target
        phase('初态保持完成')
        width=vector([fb['width_m']],1)[0]
        return dict(result='initial_pose_ready',stage=stage,feedback=fb,gripper_moved=False,
                    web_gripper_range_ready=parameter(safety,'gripper_min_m')<=width<=parameter(safety,'gripper_command_max_m'),
                    note='这是工程试控初态；网页还需当前净空和参考检查，不自动启用遥操')
    except BaseException as exc:
        result=dict(result='aborted',stage=stage,reason=str(exc) or type(exc).__name__,feedback=fb)
        if changed: result.update(fallback(robot,safety,p,clock))
        try: record(result)
        except Exception: pass
        return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute',action='store_true',help='检查通过后使能并低速进入试控初态')
    parser.add_argument('--site-ready',action='store_true',help='现场已明确确认，省略终端确认问题')
    parser.add_argument('--config',type=Path,default=ROOT/'config/control.json')
    args=parser.parse_args()
    if args.config.resolve()!=SETTINGS_PATH.resolve():parser.error('当前只使用 config/control.json')
    p=settings('initialization')
    if args.execute and not args.site_ready:
        print('仅适用于原固定工位。确认从臂折叠有稳固支撑、空爪、主臂断电、人员工具退出；'
              '上方25厘米/向桌面前方20厘米路径通畅、线缆有余量，可现场操作电源。'
              '必要恢复会先移除力矩；之后只动二三关节，SDK速度由 initialization.sdk_speed_percent 配置，夹爪不动。')
        try: answer=input('确认后输入 开始（其他输入取消）：').strip()
        except (EOFError,KeyboardInterrupt): return 1
        if answer!='开始': print('已取消，未连接机械臂。');return 1
    def interrupted(signum,frame): raise KeyboardInterrupt('收到中止信号 %d'%signum)
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP): signal.signal(sig,interrupted)
    station,safety,_=config()
    safety['gripper_motion_enabled']=False
    folder=ROOT/'.local/checks/prepare'/time.strftime('%Y%m%d-%H%M%S')
    folder.mkdir(parents=True,exist_ok=False)
    robot=None
    with (folder/'events.jsonl').open('x',encoding='utf8') as log:
        def record(event):
            log.write(json.dumps(event,ensure_ascii=False,allow_nan=False)+'\n');log.flush()
            if event.get('event')=='stage':
                print('[%s]%s'%(event['stage'],(' %s/%s'%(event['step'],event['total'])) if 'step' in event else ''),flush=True)
        try:
            validate_config(p,station)
            robot=PiperRobot(station,safety,folder)
            result=run(robot,station,safety,p,record,args.execute,args.execute)
        except BlockingIOError:
            result=dict(result='aborted',stage='连接',reason='CAN正被其他采集/检查程序占用；先正常退出旧程序，不要删除锁文件。')
        except BaseException as exc:
            result=dict(result='aborted',stage='连接',reason=str(exc) or type(exc).__name__)
        finally:
            if robot is not None: robot.close()  # sockets only, retain holding torque
        write(folder/'result.json',result)
    print(json.dumps({k:v for k,v in result.items() if k!='feedback'},ensure_ascii=False),flush=True)
    print('详细记录：'+str(folder),flush=True)
    return 1 if result['result']=='aborted' else 0


if __name__=='__main__': raise SystemExit(main())
