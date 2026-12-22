"""Shared startup/return-to-pose in one CAN owner, using measured six-joint angles.

Joint interpolation assumes an operator-cleared route; it is not collision planning.
No fault reset, jaw movement, disable, or fixed per-step dwell is issued here.
"""
import math
import time
from .timeline import now,vector
from .following import SpeedMonitor
from .motion_guard import require_gripper_width
from .stop import request_stop

def degrees(fb):return [math.degrees(x) for x in vector(fb['joint_rad'],6)]
def motor_flags(fb):
    codes=fb['device']['motor_status_codes']
    if len(codes)!=6:raise ValueError('六电机反馈不完整')
    return [bool(x & 0x40) for x in codes]
def inside(q,limits):return all(lo<=v<=hi for v,(lo,hi) in zip(q,limits))

def teaching_finished(device):
    # This workstation's firmware reports END_RECORDING after the wrist button is released.
    return (device.get('firmware')=='S-V1.9-0' and device.get('ctrl_mode')==2
            and device.get('teach_status')==2 and device.get('arm_status')==0)

def validate_startup(p, safety):
    target=vector(p['target_joint_deg'],6)
    limits=[[math.degrees(x) for x in pair] for pair in safety['joint_limits_rad']]
    if not inside(target,limits):raise ValueError('初始化目标超出关节自身范围')
    for k in ('step_deg','start_limit_tolerance_deg'):
        if not math.isfinite(p[k]) or p[k]<=0:raise ValueError('初始化参数无效：'+k)
    for k,v in p.items():
        if isinstance(v,(int,float)) and not isinstance(v,bool) and (not math.isfinite(v) or v<=0):raise ValueError('初始化参数无效：'+k)
    if type(p['sdk_speed_percent']) is not int or not 1<=p['sdk_speed_percent']<=100:raise ValueError('SDK速度比例无效')
    if type(p['auto_initialize']) is not bool:raise ValueError('auto_initialize 必须为布尔值')
    width=p.get('home_gripper_width_m')
    if width is not None and (type(width) not in (int,float)
            or not safety['gripper_min_m']<=width<=safety['gripper_command_max_m']):
        raise ValueError('初态开度超出夹爪指令范围')

def targets(base,p,safety):
    current=vector(base,6);goal=vector(p['target_joint_deg'],6);rows=[]
    limits=[[math.degrees(x) for x in pair] for pair in safety['joint_limits_rad']]
    # Supported, power-off positions have previously reported Q2/Q3 slightly
    # beyond zero. Never send an outside target.
    entry=[min(hi,max(lo,v)) for v,(lo,hi) in zip(current,limits)]
    if max(abs(a-b) for a,b in zip(current,entry))>p['start_limit_tolerance_deg']:
        raise ValueError('当前关节读数超出自身范围及启动读数容差；未发送使能或运动')
    # An upper-limit recovery must target inside the limit with enough margin
    # that a sample within arrival tolerance is inside too. Targeting J5 at
    # exactly the bound can stall the entire return on small tracking error.
    j5_lower,j5_upper=limits[4]
    if current[4]>=j5_upper:
        inward_margin=p['arrival_tolerance_deg']+.1
        entry[4]=max(j5_lower,j5_upper-inward_margin)
    if current!=entry:rows.append(entry);current=entry
    span=max(abs(a-b) for a,b in zip(current,goal))
    if span>p['ready_tolerance_deg']:
        count=max(1,math.ceil(span/p['step_deg']))
        rows.extend([[a+(b-a)*i/count for a,b in zip(current,goal)] for i in range(1,count+1)])
        rows[-1]=list(goal)
    return rows

def run(robot,station,safety,record,may_continue=lambda:True,clock=now,sleep=time.sleep):
    p=safety['startup'];fb=None;changed=False;stage='checking';last_fresh=None
    allow_finished_teach=False
    limits=[[math.degrees(x) for x in pair] for pair in safety['joint_limits_rad']]
    def phase(name,**values):
        nonlocal stage
        stage=name;record(dict(event='startup_phase',phase=name,t=clock(),**values))
    def cancelled():
        if not may_continue():raise InterruptedError('初始化已被暂停或退出请求取消')
    def checked(monitor=None):
        nonlocal fb,last_fresh
        cancelled();fb=robot.read();d=fb['device'];tick=clock()
        if not fb['valid'] or not 0<=tick-fb['source_s']<=safety['max_feedback_age_s']:
            raise ValueError('初始化反馈缺失或过期')
        input_ok = d.get('ctrl_mode') in (0,1) or (allow_finished_teach and teaching_finished(d) and all(motor_flags(fb)))
        if fb['fault'] or d.get('firmware_matches') is not True or not input_ok:
            raise ValueError('设备故障、停止状态或控制来源不符；不自动复位')
        if safety['gripper_motion_enabled']:
            require_gripper_width(fb, safety)
        vector(fb['joint_rad'],6);vector(fb['xyz_m'],3)
        if len(d['drives'])!=6 or not all(x['low_fresh'] and x['high_fresh'] for x in d['drives']):
            raise ValueError('初始化电机反馈不完整或过期')
        if monitor:monitor.update(fb,tick)
        if last_fresh is not None and fb['source_s']<last_fresh:raise ValueError('反馈时间倒退')
        last_fresh=fb['source_s']
        record(dict(event='startup_feedback',t=tick,feedback=fb))
        return fb
    def send(q):
        nonlocal changed
        cancelled();record(dict(event='startup_target',t=clock(),target_joint_deg=q))
        changed=True;robot.arm.JointCtrl(*[round(v*1000) for v in q])
    try:
        validate_startup(p,safety);phase('checking')
        if station['can']!=safety['can'] or station['expected_firmware']!=safety['firmware']:
            raise ValueError('控制配置与工作站 CAN/固件不一致')
        started=clock()
        while True:
            cancelled();fb=robot.read()
            if (fb.get('valid') and fb.get('device',{}).get('firmware_matches') is True
                    and 0<=clock()-fb['source_s']<=safety['max_feedback_age_s']):break
            if clock()-started>=p['feedback_timeout_s']:raise ValueError('等待设备反馈超时')
            sleep(p['poll_s'])
        allow_finished_teach = p.get('home_gripper_width_m') is not None and teaching_finished(fb['device'])
        checked();baseline=degrees(fb);flags=motor_flags(fb)
        entry_mode=fb['device']['ctrl_mode']
        planned=targets(baseline,p,safety)
        record(dict(event='startup_plan',t=clock(),start_joint_deg=baseline,
                    target_joint_deg=p['target_joint_deg'],steps=len(planned),
                    sdk_speed_percent=p['sdk_speed_percent']))
        if any(flags) and not all(flags):raise ValueError('六电机使能状态不一致')
        monitor=SpeedMonitor(p['motion_speed_policy'] if all(flags) else p['enable_speed_policy'])
        started=clock()
        while clock()-started<p['preflight_s']:
            checked(monitor)
            if fb['device']['ctrl_mode']!=entry_mode:raise ValueError('预检期间控制来源改变')
            if max(abs(a-b) for a,b in zip(degrees(fb),baseline))>p['joint_still_deg']:raise ValueError('启动检查期间位置改变')
            if motor_flags(fb)!=flags:raise ValueError('启动检查期间使能状态改变')
            # Observe new commands during this quiet interval. Old commands can
            # be our own previous pause/teleop and must not block a return.
            if any(robot.raw.last.get(i,-1e9)>=started for i in [*range(0x150,0x160),0x471]):
                raise ValueError('检测到其他 CAN 控制来源')
            sleep(p['poll_s'])
        if not all(flags):
            phase('enabling');cancelled();changed=True;robot.arm.EnableArm(7);sent=clock()
            while True:
                checked(monitor)
                if max(abs(a-b) for a,b in zip(degrees(fb),baseline))>p['joint_still_deg']:raise ValueError('使能后位置偏移')
                if all(motor_flags(fb)) and fb['source_s']>sent:break
                if clock()-sent>=p['enable_timeout_s']:raise ValueError('等待六关节使能超时')
                sleep(p['poll_s'])
        monitor=SpeedMonitor(p['motion_speed_policy'])
        # An ended wrist recording may still report teach control. Confirm standby
        # before requesting CAN joint control, as specified by the PiPER manual.
        def switch_mode(mode):
            nonlocal changed
            checked(monitor)
            previous=fb['device']['ctrl_mode']
            phase('position_mode');cancelled();changed=True
            origin=degrees(fb)
            robot.arm.MotionCtrl_2(mode,1,p['sdk_speed_percent'],0);sent=clock()
            while True:
                checked(monitor)
                if not all(motor_flags(fb)) or max(abs(a-b) for a,b in zip(degrees(fb),origin))>p['mode_drift_deg']:raise ValueError('控制模式切换期间状态异常')
                if (fb['device'].get('status_source_s',0)>sent and fb['device']['ctrl_mode']==mode
                        and (mode==0 or fb['device'].get('mode_feed')==1)):break
                if clock()-sent>=p['mode_timeout_s']:
                    if entry_mode==2 and fb['device'].get('status_source_s',0)>sent and fb['device']['ctrl_mode']==previous:
                        # The enabled arm is stationary in its previous mode.
                        # A rejected handover has sent no joint or jaw targets.
                        changed=False
                    raise ValueError('等待待机模式确认超时' if mode==0 else '等待关节模式确认超时')
                sleep(p['poll_s'])
        if entry_mode==2:
            switch_mode(0)
            allow_finished_teach=False
        if planned or fb['device']['ctrl_mode']!=1 or fb['device'].get('mode_feed')!=1:
            switch_mode(1)
        for i,target in enumerate(planned,1):
            phase('initializing',progress=dict(step=i,total=len(planned)))
            checked(monitor);origin=degrees(fb);send(target);sent=clock()
            while True:
                checked(monitor);q=degrees(fb)
                if not all(motor_flags(fb)) or fb['device']['ctrl_mode']!=1 or fb['device'].get('mode_feed')!=1:raise ValueError('初始化失去关节控制或使能')
                for joint,(v,a,b) in enumerate(zip(q,origin,target),1):
                    deviation=max(min(a,b)-v,v-max(a,b),0.)
                    if deviation>p['path_margin_deg']:
                        raise ValueError('第%d关节偏离返回路径 %.3f°，容差 %.3f°'%(joint,deviation,p['path_margin_deg']))
                if fb['source_s']>sent and inside(q,limits) and max(abs(a-b) for a,b in zip(q,target))<=p['arrival_tolerance_deg']:break
                if clock()-sent>=p['arrival_timeout_s']:
                    outside=next((n for n,(v,(lo,hi)) in enumerate(zip(q,limits),1) if not lo<=v<=hi),None)
                    if outside is not None:
                        lo,hi=limits[outside-1]
                        raise ValueError('回程超时：第%d关节反馈 %.3f° 仍在允许范围 %.3f° 至 %.3f° 之外'%
                                         (outside,q[outside-1],lo,hi))
                    j=max(range(6),key=lambda n:abs(q[n]-target[n]))
                    raise ValueError('初始化目标到位超时：第%d关节实测 %.3f°，目标 %.3f°，误差 %.3f°，到位容差 %.3f°'%
                                     (j+1,q[j],target[j],abs(q[j]-target[j]),p['arrival_tolerance_deg']))
                sleep(p['poll_s'])
        # Leave the final configured goal active. Replacing it with the first
        # measurement inside arrival tolerance freezes the residual error.
        phase('settling');started=clock();stable=None;hold=None
        while True:
            checked(monitor);q=degrees(fb)
            if not all(motor_flags(fb)) or fb['device']['ctrl_mode']!=1 or fb['device'].get('mode_feed')!=1:raise ValueError('初态保持状态异常')
            errors=[abs(a-b) for a,b in zip(q,p['target_joint_deg'])]
            if not inside(q,limits) or max(errors)>max(p['path_margin_deg'],p['ready_tolerance_deg']):
                raise ValueError('初态收尾超出关节范围或返回路径容差')
            if fb['source_s']>started:
                if max(errors)>p['ready_tolerance_deg']:
                    stable=None;hold=None
                elif stable is None or max(abs(a-b) for a,b in zip(q,hold))>p['hold_drift_deg']:
                    stable=fb['source_s'];hold=list(q)
                elif fb['source_s']-stable>=p['settle_s']:break
            if clock()-started>=p['arrival_timeout_s']:
                j=max(range(6),key=lambda n:errors[n])
                raise ValueError('等待初态稳定超时：第%d关节误差 %.3f°，到位容差 %.3f°'%
                                 (j+1,errors[j],p['ready_tolerance_deg']))
            sleep(p['poll_s'])
        phase('ready')
        return dict(result='initial_pose_ready',feedback=fb,steps=len(planned),gripper_moved=False)
    except (Exception,KeyboardInterrupt) as exc:
        result=dict(result='aborted',phase=stage,reason=str(exc),feedback=fb)
        if changed:
            stop,_=request_stop(robot,safety,str(exc),clock=clock);result['stop']=stop
        try:record(dict(event='startup_failed',**result))
        except Exception:pass
        return result
