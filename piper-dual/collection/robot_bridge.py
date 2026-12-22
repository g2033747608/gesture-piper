"""Separate interpreter and single writer for PiPER. JSONL over private pipes."""
import argparse
import contextlib
import json
import itertools
import math
import queue
import sys
import threading
import time
import uuid
import signal
from pathlib import Path
from .motion_guard import InputDropped, JointLimitReached, usable, trial_feedback, within
from .command_stream import CommandStream, PeriodicClock
from .gripper_control import home_release_required
from .timeline import now, config
from .settings import settings,parameter
from .sdk_contract import SDK_VERSION,SDK_INTERFACE,create_interface,check_transmit_results

from .piper_robot import PiperRobot, MotionNotSent
from .mock_robot import MockRobot
from .runtime_state import RuntimeState
from .stop import request_stop,feedback_rejection
from .startup import run as initialize_robot
from .settings import apply_trial

def feedback_diagnostic(fb):
    """Copy the pre-command measurement; a subsequent hold must not overwrite it."""
    if not fb:return None
    device=fb.get('device',{})
    return dict(source_s=fb.get('source_s'),xyz_m=list(fb['xyz_m']),
                joint_rad=list(fb['joint_rad']),rpy_rad=list(fb['rpy_rad']),
                width_m=fb['width_m'],mode_feed=device.get('mode_feed'),
                drives=[{k:d.get(k) for k in ('motor','speed_mrad_s','position_sdk_raw',
                                             'high_receipt_s','high_fresh','low_fresh')}
                        for d in device.get('drives',[])])

class CommandInbox:
    """Stops overtake queued actions and invalidate earlier arm/control requests."""
    def __init__(self):
        self.queue=queue.PriorityQueue()
        self.lock=threading.Lock()
        self.serial=itertools.count()
        self.generation=0
        self.active_generation=0

    def put(self,msg):
        urgent=msg.get('op') in ('pause','exit') or (msg.get('op')=='control' and msg.get('mode')=='HOLD')
        with self.lock:
            if urgent or msg.get('op')=='initialize':self.generation+=1
            self.queue.put((0 if urgent else 1,next(self.serial),self.generation,msg))

    def get(self,timeout):
        _,_,generation,msg=self.queue.get(timeout=timeout)
        with self.lock:
            hold=msg.get('op')=='control' and msg.get('mode')=='HOLD'
            cancelled=generation!=self.generation and msg.get('op') in ('initialize','arm','control') and not hold
            self.active_generation=generation
        return msg,cancelled

    def active_motion_allowed(self):
        with self.lock:return self.active_generation==self.generation

    def active_token(self):
        with self.lock:return self.active_generation

    def permits(self,token):
        with self.lock:return token==self.generation


def run(robot,mode,station,safety,src,out,initialize=False):
    inbox=CommandInbox()
    previous_signals={}
    if threading.current_thread() is threading.main_thread():
        for signum in (signal.SIGINT,signal.SIGTERM):
            previous_signals[signum]=signal.getsignal(signum)
            signal.signal(signum,lambda *_:inbox.put({'op':'exit'}))
    def receive():
        try:
            for line in src:
                inbox.put(json.loads(line))
        finally:
            inbox.put({'op':'exit'})

    threading.Thread(target=receive,daemon=True).start()
    guard=CommandStream(safety)
    command_clock=PeriodicClock(safety['command_send_hz'],now())
    input_generation=None
    command_sequence=0
    runtime=RuntimeState("waiting" if initialize else "read-only" if mode=="read-only" else "ready")
    runtime.initialized=not initialize and mode!="read-only"
    outgoing=queue.Queue(settings('transport')['bridge_outgoing_capacity'])
    output_failed=threading.Event()
    def publish():
        try:
            while True:
                item=outgoing.get()
                if item is None:return
                out.write(json.dumps(item,allow_nan=False)+'\n')
                out.flush()
        except Exception:
            output_failed.set()
    writer=threading.Thread(target=publish,daemon=True)
    writer.start()
    def emit(kind,**fields):
        if output_failed.is_set():raise IOError("采集进程通信中断")
        # Disk or a blocked parent pipe cannot suspend the motion watchdog.
        outgoing.put_nowait(dict(kind=kind,t=now(),**fields))
    last_stop=None
    gesture_holding=False
    cartesian_active=False
    def disarm(reason, hard=False, joint_limit_hold=False):
        nonlocal fb,last_stop
        if not guard.armed:return last_stop
        # Revoke permission before I/O. Queued gestures cannot resume the robot.
        guard.armed=False
        guard.lease=None
        trigger_feedback=feedback_diagnostic(fb)
        planned_target=dict(xyz_m=list(guard.xyz),rpy_rad=list(guard.rpy),width_m=guard.width)
        guard.discard_pending()
        last_stop=dict(action='stop_unconfirmed',reason=reason,requested_s=now())
        last_stop,held=request_stop(robot,safety,reason,hard)
        if joint_limit_hold:
            last_stop['joint_limit_hold'] = True
        if held is not None:fb=held
        phase = ('limit_hold' if joint_limit_hold else 'paused') if last_stop['action']=='hold_requested' else 'fault'
        runtime.update(phase,reason)
        emit('disarmed',reason=reason,stop=last_stop,runtime=runtime.snapshot(fb),
             trigger_feedback=trigger_feedback,planned_target=planned_target)
        return last_stop

    def hold_expired_input():
        """Stop expired motion once, keeping the lease until receipt watchdog.

        A resume requires a fresh observation captured after the hold. Old
        targets, queued pre-hold motion and their velocity cannot be replayed.
        """
        nonlocal fb,last_stop,cartesian_active,gesture_holding
        if not guard.armed or guard.mode=='HOLD':return
        before=feedback_diagnostic(fb)
        planned=guard.target()
        guard.discard_pending()
        last_stop,held=request_stop(robot,safety,'input_expired')
        if held is not None:fb=held
        cartesian_active=False
        if last_stop['action']!='hold_requested':
            guard.armed=False;guard.lease=None
            runtime.update('fault','过期输入保持失败')
            emit('disarmed',reason='input_hold_failed',stop=last_stop,
                 runtime=runtime.snapshot(fb),trigger_feedback=before,planned_target=planned)
            return
        guard.suspend_input(fb,now());gesture_holding=True
        runtime.update('input_hold','等待保持之后采集的新鲜手势')
        emit('input_hold',reason='input_expired',armed=True,stop=last_stop,
             runtime=runtime.snapshot(fb),trigger_feedback=before,planned_target=planned,
             resume_after_s=guard.resume_after)

    def dispatch_tick(slot):
        nonlocal fb,cartesian_active,gesture_holding,command_sequence
        if (not guard.armed or guard.latest is None or guard.mode=='HOLD'
                or not inbox.permits(input_generation)):
            return
        source=dict(guard.latest)
        target=None;sent=False;send_started=False
        started=returned=None;reason=None;ok=True
        handling=now();before=feedback_diagnostic(fb)
        try:
            fb=robot.read();before=feedback_diagnostic(fb)
            if guard.gripper.blocks_arm_motion() and cartesian_active:
                # Direct mode changes may arrive without an intervening HOLD.
                # Stop following the old Cartesian target before jaw-only ticks.
                send_started=True
                held=robot.hold(fb)
                fb=held if held is not None else fb
                guard.hold_arm_at(fb)
                cartesian_active=False
                send_started=False
            previous=guard.target()
            target=guard.advance(fb,now())
            target['arm_motion']=cartesian_active or any(target[k]!=previous[k] for k in ('xyz_m','rpy_rad'))
            if not target['arm_motion'] and not target.get('gripper_write',False):return
            send_started=True;started=now()
            sent=robot.send(target,may_send=lambda:guard.armed and not output_failed.is_set()
                and inbox.permits(input_generation) and guard.input_expiry(now()) is None) is not False
            returned=now()
            if sent:command_clock.after_send(returned)
            cartesian_active=target['arm_motion'];gesture_holding=False
        except Exception as exc:
            ok=False;reason=str(exc)
            unsent=isinstance(exc,(MotionNotSent,JointLimitReached))
            limit_hold=isinstance(exc,JointLimitReached) or isinstance(exc.__cause__,JointLimitReached)
            if isinstance(exc,MotionNotSent) and not limit_hold and not inbox.permits(input_generation):
                # The queued urgent HOLD/pause must run next. Cancelling a
                # not-yet-sent target is not a driver fault or a lost lease.
                guard.discard_pending()
            elif not limit_hold and (str(exc)=='input_expired' or
                    isinstance(exc,MotionNotSent) and guard.input_expiry(now())=='input_expired'):
                hold_expired_input()
            else:
                disarm(reason,hard=send_started and not unsent,joint_limit_hold=limit_hold)
            sent=None if send_started and not unsent else False
        command_sequence+=1
        emit('command',id=uuid.uuid4().hex,command_sequence=command_sequence,
             source_sequence=source['sequence'],measurement_id=source['measurement_id'],
             source_capture_s=source['capture_s'],mode=guard.mode if ok else None,
             ok=ok,reason=reason,target=target,sent=sent,armed=guard.armed,stop=last_stop,
             runtime=runtime.snapshot(fb),feedback_before=before,regulation=guard.regulation,
             goal_regulation=guard.goal_regulation,
             trajectory_state=guard.follower.state(),
             dispatch_reason='scheduled_cartesian_target' if target and target.get('arm_motion') else 'scheduled_gripper_target',handling_s=handling,
             dispatch_started_s=started,dispatch_returned_s=returned,
             command_send_hz=safety['command_send_hz'],**slot)
    fb=None
    due=now()
    try:
        while True:
            t=now()
            if t>=due:
                due=t+1/station['robot_poll_hz']
                fb=robot.read()
                if guard.armed:
                    feedback_reason,hard=feedback_rejection(fb,now(),safety)
                    if feedback_reason:
                        disarm(feedback_reason,hard)
                    else:
                        try:
                            guard.check_feedback(fb,now())
                            if not within(fb['xyz_m'],safety):raise ValueError('实测位置越过工作区或桌面净空下限')
                            expiry=guard.input_expiry(now())
                            if expiry=='input_timeout':disarm(expiry)
                            elif expiry=='input_expired':hold_expired_input()
                        except ValueError as exc:
                            disarm(str(exc), joint_limit_hold=isinstance(exc, JointLimitReached))
                emit('feedback',feedback=fb,armed=guard.armed,stop=last_stop,runtime=runtime.snapshot(fb))
            slot=command_clock.take(now())
            if slot is not None:dispatch_tick(slot)
            try:
                msg,cancelled=inbox.get(timeout=max(0.,min(due,command_clock.next)-now()))
            except queue.Empty:
                continue
            op=msg.get('op')
            if op=='exit':
                break
            target=None
            sent=False
            send_started=False
            handling_s=now()
            dispatch_started_s=dispatch_returned_s=None
            dispatch_reason=None
            feedback_before=feedback_diagnostic(fb)
            startup_finished=False
            release_attempted=False
            if cancelled:
                # An urgent HOLD can leave older input requests in the queue.
                # Discard those requests without stopping the newer held lease.
                dropped=op=='control'
                emit('result',id=msg.get('id'),op=op,ok=dropped,dropped=dropped,
                     reason='input_cancelled_dropped' if dropped else '请求已被停止操作撤销',
                     target=None,sent=False,measurement_id=msg.get('measurement_id'),armed=guard.armed,
                     stop=last_stop,runtime=runtime.snapshot(fb),feedback_before=feedback_before,
                     dispatch_reason='cancelled',regulation=[],handling_s=handling_s,
                     dispatch_started_s=None,dispatch_returned_s=None)
                continue
            try:
                if op=='initialize':
                    if mode=='mock' and not guard.armed:
                        robot=MockRobot()
                        fb=robot.read()
                        guard=CommandStream(safety)
                        last_stop=None
                        gesture_holding=False
                        cartesian_active=False
                        runtime.update('ready',initialized=True)
                        emit('startup_complete',ok=True,feedback=fb,runtime=runtime.snapshot(fb))
                        continue
                    if not initialize or mode!='live':raise ValueError('当前模式不能回初态')
                    if guard.armed:raise ValueError('请先暂停遥操，再回初态')
                    runtime.update('checking',initialized=False)
                    width=(safety['startup'].get('home_gripper_width_m')
                           if safety['gripper_motion_enabled'] else None)
                    def allowed():
                        return inbox.active_motion_allowed() and not output_failed.is_set()
                    def observe_gripper(sample):
                        nonlocal fb
                        fb=sample
                        emit('feedback',feedback=sample,armed=False,runtime=runtime.snapshot(sample))
                    def mark_release():
                        nonlocal release_attempted
                        release_attempted=True
                    def startup_event(event):
                        nonlocal fb
                        if event.get('feedback') is not None:fb=event['feedback']
                        if event.get('event')=='startup_phase':
                            if width is not None and event['phase']=='ready':
                                runtime.update('aligning_gripper',detail=f'夹爪张开至 {width*1000:g} mm')
                            else:
                                runtime.update(event['phase'],progress=event.get('progress'))
                        emit('startup',event=event,feedback=fb,runtime=runtime.snapshot(fb))
                    if width is not None:
                        fb=robot.read()
                        usable(fb,now(),safety)
                        if home_release_required(fb,safety,width):
                            if msg.get('release_held') is not True:
                                raise ValueError('夹爪可能仍在夹持，请确认物体已放稳或夹爪为空，再回初态并张爪')
                            if not allowed():raise InterruptedError('回初态已取消')
                            runtime.update('aligning_gripper',detail=f'原地张爪至 {width*1000:g} mm，再回初态')
                            emit('startup',event=dict(event='home_gripper_release',target_width_m=width),
                                 feedback=fb,runtime=runtime.snapshot(fb))
                            fb=robot.align_home_gripper(width,allowed,observe_gripper,
                                                        release_at_rest=True,before_send=mark_release)
                    result=initialize_robot(robot,station,safety,startup_event,may_continue=allowed)
                    fb=result.get('feedback')
                    if result['result']!='initial_pose_ready':
                        last_stop=result.get('stop')
                        runtime.update('failed',result['reason'],initialized=False)
                        with inbox.lock:inbox.generation+=1
                        emit('startup_complete',ok=False,reason=result['reason'],stop=last_stop,runtime=runtime.snapshot(fb))
                        continue
                    startup_finished=True
                    if safety['gripper_motion_enabled']:
                        fb=robot.enable_gripper(may_continue=allowed)
                        if width is not None:
                            runtime.update('aligning_gripper',initialized=False)
                            fb=robot.align_home_gripper(width,allowed,observe_gripper)
                    reference={k:fb[k] for k in ('joint_rad','xyz_m','rpy_rad','width_m')}
                    _,bound=apply_trial(station,safety,dict(safety,reference=reference))
                    safety.clear();safety.update(bound);guard=CommandStream(safety)
                    last_stop=None;gesture_holding=False;cartesian_active=False
                    runtime.update('ready',initialized=True)
                    # Input queued during startup must never activate after it.
                    with inbox.lock:inbox.generation+=1
                    emit('startup_complete',ok=True,feedback=fb,reference=reference,stop=None,runtime=runtime.snapshot(fb))
                    continue
                if op=='arm':
                    if not runtime.initialized:raise ValueError('初始化尚未完成：'+runtime.detail)

                    if mode=='read-only' or guard.armed:
                        raise ValueError("当前模式不可启用遥操")
                    if last_stop and last_stop.get('joint_limit_hold'):
                        raise ValueError('关节限位保持已锁定遥操；成功回初态后才能重新启用')
                    if last_stop and last_stop['action']!='hold_requested':
                        raise ValueError('故障停止后需现场检查并重新启动采集，不能直接恢复遥操')
                    if not fb or fb['device'].get('firmware_matches',True) is not True:
                        raise ValueError("固件尚未核实")
                    guard.arm(fb,now(),msg['lease'])
                    command_clock=PeriodicClock(safety['command_send_hz'],now())
                    input_generation=None
                    runtime.update('teleop')
                    last_stop=None
                    gesture_holding=False
                    cartesian_active=False
                elif op=='pause':
                    stopped=disarm('operator_pause')
                    if stopped and stopped['action']!='hold_requested':
                        if stopped['action']=='damped_stop_requested':
                            raise ValueError('无法确认保持；已尝试故障停止，机械臂可能下落')
                        raise ValueError('无法确认保持；请现场检查机械臂和夹爪')
                elif op=='control':
                    target=guard.accept(msg,fb,now())
                    input_generation=inbox.active_token()
                    if runtime.phase=='input_hold' and msg['mode']!='HOLD':
                        last_stop=None;runtime.update('teleop')
                    if msg['mode']!='HOLD':
                        # Receipt acknowledges only the goal. Every actual SDK
                        # dispatch is emitted separately by the 50 Hz clock.
                        dispatch_reason='goal_updated' if target!=guard.target() else 'unchanged_held_target'
                    elif not gesture_holding:
                        dispatch_reason='gesture_hold'
                        fb=robot.read()
                        usable(fb,now(),safety)
                        if not fb['enabled']:raise ValueError('驱动未就绪，无法保持')
                        send_started=True
                        dispatch_started_s=now()
                        held=robot.hold(fb)
                        dispatch_returned_s=now()
                        if held is not None:fb=held
                        # Freeze once on entering HOLD, rather than following drift.
                        guard.freeze(fb,now())
                        target={k:fb[k] for k in ('xyz_m','rpy_rad','width_m')}
                        sent=True
                        gesture_holding=True
                        cartesian_active=False
                    else:
                        dispatch_reason='already_holding'
                else:
                    raise ValueError("unknown bridge operation")
                emit('result',id=msg['id'],op=op,ok=True,target=target,
                     accepted=op=='control',scheduled=op=='control' and msg['mode']!='HOLD',
                     sent=sent,measurement_id=msg.get('measurement_id'),armed=guard.armed,stop=last_stop,runtime=runtime.snapshot(fb),
                     feedback_before=feedback_before,dispatch_reason=dispatch_reason,
                     regulation=guard.regulation,
                     handling_s=handling_s,dispatch_started_s=dispatch_started_s,dispatch_returned_s=dispatch_returned_s)
            except InputDropped as exc:
                emit('result',id=msg.get('id'),op=op,ok=True,reason=str(exc),dropped=True,
                     target=dict(xyz_m=list(guard.xyz),rpy_rad=list(guard.rpy),width_m=guard.width),
                     sent=False,measurement_id=msg.get('measurement_id'),armed=guard.armed,
                     stop=last_stop,feedback_before=feedback_before,dispatch_reason='stale_input_dropped',
                     regulation=[],handling_s=handling_s,dispatch_started_s=None,dispatch_returned_s=None)
            except Exception as exc:
                if op=='initialize':
                    if startup_finished or release_attempted:
                        last_stop,held=request_stop(robot,safety,str(exc),damped_fallback=startup_finished)
                        if held is not None:fb=held
                    if not runtime.initialized:runtime.update('failed',str(exc),initialized=False)
                    emit('startup_complete',ok=False,reason=str(exc),stop=last_stop,runtime=runtime.snapshot(fb))
                if guard.armed:
                    limit_hold = (isinstance(exc, JointLimitReached)
                                  or isinstance(exc.__cause__, JointLimitReached))
                    disarm(str(exc), hard=send_started and not isinstance(exc, (MotionNotSent, JointLimitReached)),
                           joint_limit_hold=limit_hold)
                sent=None if send_started and not isinstance(exc,(MotionNotSent,JointLimitReached)) else False
                emit('result',id=msg.get('id'),op=op,ok=False,reason=str(exc),target=target,
                     sent=sent,measurement_id=msg.get('measurement_id'),armed=False,stop=last_stop,runtime=runtime.snapshot(fb),
                     feedback_before=feedback_before,dispatch_reason=dispatch_reason,
                     handling_s=handling_s,dispatch_started_s=dispatch_started_s,dispatch_returned_s=dispatch_returned_s)
    finally:
        try:
            disarm('bridge_exit')
        finally:
            robot.close()
            try:outgoing.put_nowait(None)
            except queue.Full:pass
            writer.join(timeout=.5)
            for signum,handler in previous_signals.items():signal.signal(signum,handler)

class Bridge:
    def __init__(self,python,mode,folder,callback,device_folder,config_dir=None):
        import os, subprocess
        from .timeline import ROOT
        self.lock=threading.Lock()
        self.pending={}
        self.stderr=(folder/'bridge.log').open('a',encoding='utf8')
        command=[python,'-B','-u','-m','collection.robot_bridge',mode,str(device_folder)]
        self.proc=subprocess.Popen(command,
                cwd=str(ROOT),env=(dict(os.environ,PIPER_DUAL_CONFIG=str(config_dir)) if config_dir else None),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.stderr,
                encoding='utf8',errors='strict')
        def listen():
            try:
                for line in self.proc.stdout:
                    event=json.loads(line)
                    if event['kind']=='result' and event.get('id'):
                        # Signal the caller before acquiring a recording/service lock.
                        with self.lock:
                            slot=self.pending.get(event['id'])
                        if slot:slot.put(event)
                    callback(event)
            finally:
                callback({'kind':'bridge_offline','t':now()})
        self.reader=threading.Thread(target=listen,daemon=True)
        self.reader.start()

    def initialize(self,release_held=False):
        with self.lock:
            self.proc.stdin.write(json.dumps(dict(op='initialize',id=uuid.uuid4().hex,
                                                  release_held=release_held))+'\n')
            self.proc.stdin.flush()

    def submit(self,op,**fields):
        """Queue immediately so a pair stop reaches both pipes before awaiting either."""
        ident=uuid.uuid4().hex
        slot=queue.Queue(1)
        with self.lock:
            self.pending[ident]=slot
            try:
                self.proc.stdin.write(json.dumps(dict(fields,op=op,id=ident),allow_nan=False)+'\n')
                self.proc.stdin.flush()
            except Exception:
                self.pending.pop(ident,None)
                raise

        def result():
            try:
                return slot.get(timeout=settings('transport')['bridge_request_timeout_s'])
            except queue.Empty:
                raise ValueError("控制进程未确认；请检查反馈")
            finally:
                with self.lock:self.pending.pop(ident,None)
        return result

    def request(self,op,**fields):
        return self.submit(op,**fields)()

    def close(self):
        try:
            self.proc.stdin.close()
        except BrokenPipeError:
            pass
        self.proc.wait(timeout=5)
        self.reader.join(timeout=2)
        self.proc.stdout.close()
        self.stderr.close()

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['mock','read-only','live'])
    parser.add_argument('folder',type=Path)
    args=parser.parse_args()
    protocol_out=sys.stdout
    with contextlib.redirect_stdout(sys.stderr):
        st,s,_=config(args.mode=='mock')
        if args.mode=='live':
            st['tool_id']=s['tool_id']
            for camera in st['cameras']:
                if camera['name']=='policy_rgb':camera['mount']=s['camera_mount']
        try:
            robot=MockRobot() if args.mode=='mock' else PiperRobot(st,s,None if args.mode=='read-only' else args.folder)
        except Exception as exc:
            reason=('CAN已被其他程序占用，请正常退出旧服务；不要删除锁文件'
                    if isinstance(exc,BlockingIOError) else str(exc))
            failed=RuntimeState('failed');failed.detail=reason
            protocol_out.write(json.dumps(dict(kind='startup_complete',t=now(),ok=False,
                               reason=reason,runtime=failed.snapshot()),ensure_ascii=False)+'\n')
            protocol_out.flush()
            raise SystemExit(1)
        run(robot,args.mode,st,s,sys.stdin,protocol_out,initialize=args.mode=='live')
