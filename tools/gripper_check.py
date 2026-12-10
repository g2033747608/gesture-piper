"""Empty-gripper commissioning; never sends arm motion, reset, or disable."""
from collection.settings import settings
CHECKS=settings('gripper_check')
import argparse
import json
import math
import signal
import struct
import time
from pathlib import Path

from .commissioning import healthy, motor_flags
from collection.robot_bridge import PiperRobot
from collection.timeline import ROOT, config, now, vector


def restrict_transmit(bus, record, clock=now):
    original = bus.SendCanMessage
    def send(ident, data):
        raw = bytes(data)
        if ident == 0x477:
            if raw != bytes.fromhex('0400000003000000'):
                raise ValueError('只允许查询夹爪参数')
        elif ident == 0x159 and len(raw) == 8:
            width, effort, code, zero = struct.unpack('>iHBB', raw)
            if not (0 <= width <= 100000 and 0 <= effort <= CHECKS['effort_max_raw'] and code in (0, 1) and zero == 0):
                raise ValueError('夹爪测试指令越界或包含清零/清错')
        else:
            raise ValueError('夹爪检查禁止向机械臂关节发送指令')
        result = original(ident, data)
        try: record(dict(event='can_tx_returned', t=clock(), ident=ident, data=raw.hex()))
        except Exception: pass
        return result
    bus.SendCanMessage = send


def query_parameters(robot):
    requested = time.time()
    robot.arm.ArmParamEnquiryAndConfig(param_enquiry=4, param_setting=0,
        data_feedback_0x48x=0, end_load_param_setting_effective=0, set_end_load=3)
    deadline = now()+CHECKS['query_timeout_s']
    while now() < deadline:
        msg = robot.arm.GetGripperTeachingPendantParamFeedback()
        if msg.time_stamp > requested:
            return dict(vars(msg.arm_gripper_teaching_param_feedback))
        time.sleep(CHECKS['poll_s'])
    raise TimeoutError('未收到新鲜的夹爪参数应答')


def validate_plan(plan, station, parameters, fb):
    if plan['can'] != station['can'] or plan['firmware'] != station['expected_firmware']:
        raise ValueError('计划的设备或固件不匹配')
    maximum = parameters['max_range_config']
    if maximum not in (70, 100) or plan['max_width_mm'] != maximum:
        raise ValueError('计划与控制器最大行程不匹配')
    vector(plan['joint_reference_deg'], 6)
    start, goal = vector([plan['start_width_mm'], plan['target_width_mm']], 2)
    if not 0 <= start <= maximum+CHECKS['start_extra_mm'] or not CHECKS['target_min_mm'] <= goal <= maximum-CHECKS['end_margin_mm']:
        raise ValueError('本次空爪测试不触及行程端点')
    if abs(fb['width_m']*1000-start) > CHECKS['start_tolerance_mm']:
        raise ValueError('起始开度已改变，需重新计划')
    if bool(fb['device']['gripper_status_code'] & 64) != plan['initially_enabled']:
        raise ValueError('夹爪使能状态与计划不同')
    if type(plan['effort_raw']) is not int or not 1 <= plan['effort_raw'] <= CHECKS['effort_max_raw']:
        raise ValueError('本次空爪测试扭矩限值超出范围')


def execute(robot, station, safety, plan, parameters, record, clock=now, sleep=time.sleep):
    attempted = False
    last_target = None
    fb = None
    maximum = parameters['max_range_config']
    observed_enable = False
    def checked():
        value = robot.read()
        # The arm is actively holding, not in the unpowered stationary test.
        # Keep the same instantaneous ceiling as the verified supported hold;
        # independently reject joint displacement above 0.2 degrees below.
        healthy(value, clock(), safety, speed_limit_mrad_s=CHECKS['joint_speed_mrad_s'])
        d = value['device']
        if not all(motor_flags(value)) or d['ctrl_mode'] != 1 or d['mode_feed'] != 1:
            raise ValueError('六关节未处于已验证的保持模式')
        if d['gripper_mode'] != 0:
            raise ValueError('夹爪不是宽度模式')
        q = [math.degrees(x) for x in vector(value['joint_rad'], 6)]
        if max(abs(a-b) for a,b in zip(q, plan['joint_reference_deg'])) > CHECKS['joint_drift_deg']:
            raise ValueError('六关节偏离原保持位置超过配置阈值')
        width = vector([value['width_m']], 1)[0]*1000
        lo, hi = sorted([plan['start_width_mm'], plan['target_width_mm']])
        if not max(0,lo-CHECKS['path_margin_mm']) <= width <= hi+CHECKS['path_margin_mm']:
            raise ValueError('夹爪越过本次计划开度范围')
        if any(clock()-robot.raw.last.get(i,-100)<CHECKS['external_control_quiet_s'] for i in [*range(0x150,0x160),0x471,0x47D]):
            raise ValueError('检测到其他控制来源')
        return value
    def command(width, code=1, effort=None):
        nonlocal attempted, last_target
        if not 0 <= width <= maximum:
            raise ValueError('禁止发送控制器行程之外的目标')
        attempted = True
        last_target = width
        robot.arm.GripperCtrl(round(width*1000), plan['effort_raw'] if effort is None else effort, code, 0)
    def sample(phase, require_enable=True):
        nonlocal fb, observed_enable
        fb = checked()
        enabled = bool(fb['device']['gripper_status_code'] & 64)
        if require_enable and observed_enable and not enabled:
            raise ValueError('夹爪丢失使能')
        observed_enable = observed_enable or enabled
        record(dict(event='sample',phase=phase,t=clock(),target_mm=last_target,feedback=fb))
        return fb, enabled
    def settle(goal, phase):
        started = clock()
        stable = None
        stable_width = None
        while clock()-started < CHECKS['settle_timeout_s']:
            measured, enabled = sample(phase)
            width = measured['width_m']*1000
            if clock()-started > CHECKS['enable_timeout_s'] and not enabled:
                raise ValueError('未在配置时限内确认夹爪使能')
            if enabled and abs(width-goal) <= CHECKS['arrival_tolerance_mm']:
                if stable is None or abs(width-stable_width) > CHECKS['stable_drift_mm']:
                    stable, stable_width = clock(), width
                elif clock()-stable >= CHECKS['stable_s']:
                    return measured
            else: stable = None
            sleep(CHECKS['poll_s'])
        raise TimeoutError('夹爪未在配置时限内到达目标附近并停稳')
    try:
        ready_until = clock()+CHECKS['feedback_timeout_s']
        while True:
            try: fb=checked();break
            except ValueError:
                if clock()>=ready_until:raise
                sleep(CHECKS['poll_s'])
        validate_plan(plan, station, parameters, fb)
        start = clock()
        while clock()-start < CHECKS['preflight_s']:
            fb=checked()
            validate_plan(plan, station, parameters, fb)
            sleep(CHECKS['poll_s'])
        record(dict(event='plan',t=clock(),plan=plan,parameters=parameters,feedback=fb))
        initial = min(plan['start_width_mm'], maximum-CHECKS['end_margin_mm'])
        command(initial)
        fb=settle(initial,'enable_hold')
        record(dict(event='initial_grip_ready',t=clock(),width_mm=fb['width_m']*1000))
        goal=plan['target_width_mm']
        cursor=initial
        # 0.5mm per 0.1s limits command progression, not certified physical speed.
        while abs(goal-cursor)>1e-6:
            fb,_=sample('ramp')
            if abs(fb['width_m']*1000-cursor)>CHECKS['tracking_error_mm']:
                raise ValueError('夹爪跟随误差超过2毫米')
            cursor=round(cursor+max(-CHECKS['step_mm'],min(CHECKS['step_mm'],goal-cursor)),3)
            command(cursor)
            deadline=clock()+CHECKS['step_period_s']
            while clock()<deadline:
                sample('ramp')
                sleep(CHECKS['poll_s'])
        fb=settle(goal,'settle')
        hold_width=fb['width_m']*1000
        record(dict(event='hold_requested',t=clock(),width_mm=hold_width))
        command(hold_width)
        holding=clock();max_drift=0.
        while clock()-holding<CHECKS['hold_s']:
            fb,_=sample('hold')
            drift=abs(fb['width_m']*1000-hold_width)
            max_drift=max(max_drift,drift)
            if drift>CHECKS['hold_drift_mm']:raise ValueError('夹爪保持漂移超过配置阈值')
            sleep(CHECKS['poll_s'])
        return dict(result='gripper_move_hold_observed',target_mm=goal,hold_width_mm=hold_width,
                    max_hold_drift_mm=max_drift,feedback=fb,arm_commands_sent=False,
                    object_grasp_tested=False)
    except BaseException as exc:
        result=dict(result='aborted',reason=str(exc),gripper_attempted=attempted,arm_commands_sent=False)
        if attempted:
            try:
                measured=robot.read();d=measured['device'];width=measured['width_m']*1000
                if (not 0<=clock()-measured['source_s']<=safety['max_feedback_age_s']
                        or d['gripper_mode']!=0 or d['gripper_status_code'] & 0x3f
                        or not d['gripper_status_code'] & 64 or not 0<=width<=maximum):
                    raise ValueError('不能形成有效夹爪保持目标')
                command(width)
                result.update(fallback='gripper_hold_requested',hold_width_mm=width)
            except BaseException as hold_error:
                result['hold_error']=str(hold_error)
                try:
                    command(min(maximum,max(0,last_target or 0)),code=0,effort=0)
                    result['fallback']='empty_gripper_disabled_only'
                except BaseException as error:
                    result.update(fallback='gripper_stop_unconfirmed',stop_error=str(error))
        try:record(result)
        except Exception:pass
        return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',type=Path)
    parser.add_argument('--execute-empty-gripper',action='store_true')
    args=parser.parse_args()
    if args.execute_empty_gripper and args.plan is None:parser.error('必须提供现场核对的计划')
    station,safety,_=config()
    folder=ROOT/'.local/checks/commissioning'/('gripper-'+time.strftime('%Y%m%d-%H%M%S'))
    folder.mkdir(parents=True,exist_ok=False)
    robot=None
    def interrupted(signum,frame):raise KeyboardInterrupt('signal %d'%signum)
    for signum in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(signum,interrupted)
    with (folder/'events.jsonl').open('x',encoding='utf8') as log:
        def record(event):
            log.write(json.dumps(event,ensure_ascii=False,allow_nan=False)+'\n');log.flush()
            if event.get('event') in ('initial_grip_ready','hold_requested'):
                print(json.dumps(event,ensure_ascii=False),flush=True)
        try:
            robot=PiperRobot(station,safety,folder)
            restrict_transmit(robot.arm.GetCanBus(),record)
            parameters=query_parameters(robot)
            if args.execute_empty_gripper:
                plan=json.loads(args.plan.read_text(encoding='utf8'))
                result=execute(robot,station,safety,plan,parameters,record)
            else:
                result=dict(result='parameters_read',parameters=parameters,feedback=robot.read())
        finally:
            if robot is not None:robot.close()
        (folder/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(dict(result,evidence=str(folder)),ensure_ascii=False),flush=True)
    return 1 if result['result']=='aborted' else 0


if __name__=='__main__':raise SystemExit(main())
