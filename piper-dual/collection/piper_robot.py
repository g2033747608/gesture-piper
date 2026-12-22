import math
import time
import threading
import json
from pathlib import Path
from .timeline import now
from .following import SpeedMonitor
from .settings import settings, parameter
from .motion_guard import usable, usable_arm, valid_gripper_width, trial_feedback, within
from .sdk_contract import SDK_VERSION, SDK_INTERFACE, create_interface, check_transmit_results

class MotionNotSent(ValueError):
    """Preparation was cancelled or rejected before a Cartesian target was sent."""

class RawCan:
    """Receive every available CAN frame, including non-motion diagnostics, with host receipt time."""
    def __init__(self,interface,folder):
        import socket
        self.socket=socket.socket(socket.PF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
        self.socket.bind((interface,))
        self.socket.settimeout(.1)
        self.socket.setsockopt(socket.SOL_SOCKET,40,1)  # Linux SO_RXQ_OVFL
        self.healthy=True
        self.stop=threading.Event()
        self.last={}
        self.drops=0
        self.file=(folder/'can.jsonl').open('x',encoding='utf8') if folder is not None else None
        self.thread=threading.Thread(target=self.run,daemon=True)
        self.thread.start()

    def run(self):
        import socket, struct
        try:
            while not self.stop.is_set():
                try:
                    msg,anc,_,_=self.socket.recvmsg(16,128)
                except socket.timeout:
                    continue
                tick=now()
                ident,size,raw=struct.unpack('=IB3x8s',msg)
                for level,kind,value in anc:
                    if level==socket.SOL_SOCKET and kind==40:
                        self.drops=struct.unpack('=I',value[:4])[0]
                self.last[ident]=tick
                if self.file is not None:
                    self.file.write(json.dumps([tick,ident,raw[:size].hex(),self.drops])+'\n')
        except Exception:
            self.healthy=False
        finally:
            if self.file is not None:self.file.close()

    def close(self):
        self.stop.set()
        self.thread.join(1)
        self.socket.close()

class PiperRobot:
    def __init__(self,station,safety,folder):
        import fcntl, os, re
        if not re.fullmatch('[a-zA-Z0-9_-]+',station['can']):
            raise ValueError("invalid CAN name")
        # A second copy on the same bench must not become another SDK writer.
        runtime=Path(os.environ.get('XDG_RUNTIME_DIR','/tmp'))
        self.owner=(runtime/('piper-collection-'+station['can']+'.lock')).open('a')
        fcntl.flock(self.owner,fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.safety=safety
        self.arm=create_interface(station['can'])
        check_transmit_results(self.arm.GetCanBus())
        self.arm.ConnectPort(piper_init=False)
        self.raw=RawCan(station['can'],folder)
        self.wall_to_monotonic=now()-time.time()
        self.arm.SearchPiperFirmwareVersion()  # read-only diagnostic query
        self.firmware=station['expected_firmware']

    def read(self):
        a=self.arm
        joint=a.GetArmJointMsgs()
        pose=a.GetArmEndPoseMsgs()
        gripper=a.GetArmGripperMsgs()
        gripper_v3=a.GetArmGripperMsgs_V3()
        status=a.GetArmStatus()
        low=a.GetArmLowSpdInfoMsgs()
        high=a.GetArmHighSpdInfoMsgs()
        firmware=a.GetPiperFirmwareVersion()
        joints=[math.radians(getattr(joint.joint_state,'joint_'+str(i))*.001) for i in range(1,7)]
        xyz=[getattr(pose.end_pose,x+'_axis')*1e-6 for x in 'XYZ']
        angles=[math.radians(getattr(pose.end_pose,'R'+x+'_axis')*.001) for x in 'XYZ']
        # Complete position, joint, jaw, status and enable feedback must all be current.
        arm_ids = [*range(0x2A1,0x2A8), *range(0x261,0x267)]
        arm_raw_source = min(self.raw.last.get(i,0.) for i in arm_ids)
        stamps=[m.time_stamp for m in (joint,pose,gripper,status,low)]
        wall=time.time()
        offset=now()-wall
        if abs(offset-self.wall_to_monotonic)>parameter(self.safety,'transport')['sdk_clock_jump_s']:
            self.wall_to_monotonic=offset
        # Repeated reads of the same cached SDK packet retain the same time.
        arm_stamps = [m.time_stamp for m in (joint, pose, status, low)]
        stamp_limit = wall + parameter(self.safety,'transport')['sdk_wallclock_tolerance_s']
        arm_valid = arm_raw_source > 0 and all(0 < stamp <= stamp_limit for stamp in arm_stamps)
        arm_source = min(arm_raw_source, min(arm_stamps) + self.wall_to_monotonic)
        jaw_source = min(self.raw.last.get(0x2a8,0.), gripper.time_stamp + self.wall_to_monotonic)
        jaw_valid = jaw_source > 0 and 0 < gripper.time_stamp <= stamp_limit
        source = min(arm_source, jaw_source)
        driver=status.arm_status
        state_code=getattr(driver.arm_status,'value',driver.arm_status)
        g=gripper.gripper_state
        gripper_mode=getattr(gripper_v3.gripper_state.mode,'value',gripper_v3.gripper_state.mode)
        # SDK feedback units per its GetArmGripperMsgs API.
        width=g.grippers_angle*1e-6 if gripper_mode==0 else None
        motor_codes=[getattr(low,'motor_'+str(i)).foc_status_code for i in range(1,7)]
        drives=[]
        sampled=now()
        for i in range(1,7):
            lo=getattr(low,'motor_'+str(i))
            hi=getattr(high,'motor_'+str(i))
            low_s=self.raw.last.get(0x260+i)
            high_s=self.raw.last.get(0x250+i)
            drives.append(dict(motor=i,low_receipt_s=low_s,high_receipt_s=high_s,
                low_fresh=low_s is not None and sampled-low_s<=self.safety['max_feedback_age_s'],
                high_fresh=high_s is not None and sampled-high_s<=self.safety['max_feedback_age_s'],
                voltage_dV=lo.vol,driver_temp_c=lo.foc_temp,motor_temp_c=lo.motor_temp,bus_current_mA=lo.bus_current,
                speed_mrad_s=hi.motor_speed,current_mA=hi.current,position_sdk_raw=hi.pos,effort_sdk_estimate_raw=hi.effort))
        ctrl_mode=getattr(driver.ctrl_mode,'value',driver.ctrl_mode)
        motor_enabled=all(a.GetArmEnableStatus())
        control_mode_ready=ctrl_mode==1
        arm_fault=bool(driver.err_code or state_code or any(code & 0xbf for code in motor_codes) or not self.raw.healthy)
        gripper_fault=bool(gripper_mode!=0 or (g.status_code & 0x3f))
        return dict(motor_enabled=motor_enabled,control_mode_ready=control_mode_ready,source_s=source,joint_rad=joints,xyz_m=xyz,rpy_rad=angles,width_m=width,
                    fault=arm_fault or gripper_fault,
                    valid=gripper_mode==0 and arm_valid and jaw_valid,
                    enabled=gripper_mode==0 and motor_enabled and control_mode_ready
                            and (g.foc_status.driver_enable_status or not self.safety.get('gripper_motion_enabled',True)),device={
                        'sdk_version':SDK_VERSION,'sdk_interface':SDK_INTERFACE,'gripper_mode':gripper_mode,
                        'arm_fault':arm_fault,'gripper_fault':gripper_fault,
                        'gripper_enabled':bool(g.foc_status.driver_enable_status),
                        'gripper_source_s':jaw_source, 'gripper_valid':jaw_valid and gripper_mode==0,
                        'arm_source_s':arm_source, 'arm_valid':arm_valid,
                        'gripper_hold_target_m':getattr(self,'_gripper_hold_target_m',None),
                        'gripper_control_state':getattr(self,'_gripper_control_state','idle'),
                        'firmware':firmware,'firmware_matches':firmware==self.firmware,
                        'err_code':driver.err_code,'arm_status':state_code,
                        'ctrl_mode':ctrl_mode,
                        'teach_status':getattr(getattr(driver,'teach_status',None),'value',getattr(driver,'teach_status',None)),
                        'mode_feed':getattr(driver.mode_feed,'value',driver.mode_feed),
                        'motion_status':getattr(driver.motion_status,'value',driver.motion_status),
                        'trajectory_num':driver.trajectory_num,
                        'status_source_s':min(self.raw.last.get(0x2A1,0.),status.time_stamp+self.wall_to_monotonic),
                        'motor_status_codes':motor_codes,'drives':drives,
                        'gripper_angle_raw':g.grippers_angle,'gripper_effort_raw':g.grippers_effort,
                        'gripper_status_code':g.status_code,'can_rx_drops':self.raw.drops,'sdk_timestamps':stamps})

    def send(self,target,may_send=lambda:True):
        s=self.safety
        move_mode=parameter(s,'cartesian_move_mode')
        def check():
            if not may_send():raise MotionNotSent('运动请求已撤销或过期')
            measured=self.read()
            try:
                usable(measured,now(),s)
                trial_feedback(measured,s)
                if not measured['enabled'] or measured['device'].get('firmware_matches') is not True:
                    raise ValueError('末端控制需要有效的已使能反馈')
                if not within(target['xyz_m'],s) or math.dist(target['xyz_m'],measured['xyz_m'])>s['max_tracking_error_m']:
                    raise ValueError('末端目标超出范围或跟踪误差限制')
            except ValueError as exc:raise MotionNotSent(str(exc)) from exc
            return measured
        measured=check()
        arm_motion=target.get('arm_motion',True)
        if arm_motion and (measured['device'].get('mode_feed')!=move_mode or getattr(self,'_cartesian_mode_configured',None)!=move_mode):
            self._last_cartesian_pose=None
            requested=now()
            self.arm.MotionCtrl_2(0x01,move_mode,s['sdk_speed_percent'],0)
            while True:
                measured=check()
                if (measured['device'].get('ctrl_mode')==1 and measured['device'].get('mode_feed')==move_mode
                    and measured['device'].get('status_source_s',0.)>requested):break
                if now()-requested>=parameter(self.safety,'transport')['mode_confirmation_s']:raise MotionNotSent('末端控制模式确认超时')
                time.sleep(settings('transport')['mode_poll_s'])
            self._cartesian_mode_configured=move_mode
        check()
        pose=[round(x*1e6) for x in target['xyz_m']]+[round(math.degrees(x)*1000) for x in target['rpy_rad']]
        # MOVE P follows the manufacturer's streamed-position example. MOVE L
        # must not keep restarting an unchanged point-to-point trajectory.
        pose_changed=arm_motion and (move_mode==0 or tuple(pose)!=getattr(self,'_last_cartesian_pose',None))
        if pose_changed:
            self.arm.EndPoseCtrl(*pose)
            self._last_cartesian_pose=tuple(pose)
        jaw_write=s.get('gripper_motion_enabled',True) and target.get('gripper_write',True)
        if jaw_write:
            check()
            if not 0<=target['width_m']<=s['gripper_max_m']:raise MotionNotSent('夹爪目标开度越界')
            self.arm.GripperCtrl(round(target['width_m']*s['gripper_sdk_units_per_m']),s['gripper_effort_raw'],1,0)
            target['gripper_effort_raw']=s['gripper_effort_raw']
            self._gripper_hold_target_m=target['width_m'] if target.get('gripper_hold') else None
            self._gripper_control_state=target.get('gripper_state','controlled')
        return pose_changed or jaw_write

    def arm_hold_feedback(self,fb):
        """An isolated jaw fault/disable must not force healthy arm motors off."""
        result=dict(fb);d=fb.get('device',{})
        isolated=d.get('arm_fault') is False and d.get('gripper_fault') is True
        # Only replace aggregate validity/time when the jaw packet itself is
        # invalid or stale and we have independent timestamps for the arm.
        if 'arm_source_s' in d and (not d['gripper_valid'] or
                not 0 <= now()-d['gripper_source_s'] <= self.safety['max_feedback_age_s']):
            result['valid'] = d['arm_valid']
            result['source_s'] = d['arm_source_s']
        if isolated:result['fault']=False
        if (isolated or d.get('gripper_enabled') is False) and fb.get('motor_enabled') and fb.get('control_mode_ready'):
            result['enabled']=True
        return result

    def enable_gripper(self,may_continue=lambda:True):
        fb=self.read();usable(fb,now(),self.safety)
        if not fb['motor_enabled'] or not fb['control_mode_ready'] or fb['device']['mode_feed']!=1:
            raise ValueError('使能夹爪前机械臂必须保持在关节模式')
        if fb['device']['gripper_enabled']:return fb
        if not may_continue():raise InterruptedError('夹爪使能已取消')
        requested=now()
        self.arm.GripperCtrl(round(fb['width_m']*self.safety['gripper_sdk_units_per_m']),self.safety['gripper_effort_raw'],1,0)
        while True:
            if not may_continue():raise InterruptedError('夹爪使能已取消')
            fb=self.read();usable(fb,now(),self.safety)
            if not fb['motor_enabled'] or not fb['control_mode_ready'] or fb['device']['mode_feed']!=1:
                raise ValueError('等待夹爪使能时机械臂状态改变')
            if fb['device']['gripper_enabled'] and fb['device']['gripper_source_s']>requested:return fb
            if now()-requested>self.safety['gripper_policy']['enable_timeout_s']:raise TimeoutError('未确认夹爪使能')
            time.sleep(parameter(self.safety,'transport')['mode_poll_s'])

    def align_home_gripper(self, goal, may_continue, observe=lambda fb:None, *,
                           release_at_rest=False, before_send=lambda:None):
        s = self.safety
        if not s['gripper_min_m'] <= goal <= s['gripper_command_max_m']:
            raise ValueError('初态开度超出夹爪指令范围')
        policy = s['gripper_policy']
        check = s['gripper_check']
        period = 1 / s['command_send_hz']
        stable_since = last_target = None
        last_stamp = progress_stamp = progress_error = None
        units = s['gripper_sdk_units_per_m']
        goal_raw = round(goal * units)
        arrival_raw = round(check['arrival_tolerance_mm'] * units / 1000)
        drift_raw = round(check['stable_drift_mm'] * units / 1000)
        lead = min(policy['max_target_lead_m'], check['tracking_error_mm'] / 1000)
        effort_limit = min(s['gripper_effort_raw'], check['effort_max_raw'])
        startup = s['startup']
        monitor = SpeedMonitor(startup['motion_speed_policy']) if release_at_rest else None
        baseline = None
        release_sent = False
        started = now()
        timeout = s['gripper_max_m'] / s['gripper_speed_m_s'] + check['settle_timeout_s']
        if release_at_rest:
            timeout += startup['preflight_s']
        while now() - started < timeout:
            fb = self.read()
            t = now()
            usable(fb, t, s)
            d = fb['device']
            observe(fb)
            if not (fb['enabled'] and d['firmware_matches'] and d['ctrl_mode']==1 and d['mode_feed']==1
                    and d['gripper_enabled'] and not d['gripper_fault']):
                raise ValueError('夹爪对齐期间设备控制状态改变')
            if not may_continue():
                raise InterruptedError('夹爪对齐已取消')
            joints = [math.degrees(q) for q in fb['joint_rad']]
            if release_at_rest:
                if baseline is None:
                    baseline = joints
                if (d.get('motion_status') != 0 or monitor.update(fb, t)
                        or any(abs(drive['speed_mrad_s']) > check['joint_speed_mrad_s'] for drive in d['drives'])
                        or max(abs(a-b) for a,b in zip(joints,baseline)) > startup['joint_still_deg']):
                    raise ValueError('机械臂未停稳，无法原地张爪')
                # After the first jaw command, 0x159 also carries our own writes.
                control_ids = [*range(0x150, 0x159), *range(0x15a, 0x160), 0x471, 0x47d]
                if not release_sent:
                    control_ids.append(0x159)
                if any(self.raw.last.get(i, -1e9) >= started for i in control_ids):
                    raise ValueError('原地张爪时检测到其他机械臂控制指令')
            elif any(abs(q-target)>startup['ready_tolerance_deg']
                     for q,target in zip(joints,startup['target_joint_deg'])):
                raise ValueError('夹爪对齐期间关节偏离初态')
            measured = fb['width_m']
            effort = d.get('gripper_effort_raw')
            if type(effort) not in (int,float) or not math.isfinite(effort):
                raise ValueError(f'夹爪力矩反馈无效：原值 {effort!r}，实测 {measured*1000:.1f} mm，'
                                 f'初态目标 {goal*1000:g} mm')
            if not release_at_rest and d.get('gripper_hold_target_m') is not None:
                raise ValueError('夹爪仍在保持夹持。请确认木块已放稳或夹爪为空后，再回初态并张爪。')
            stamp = d.get('gripper_source_s')
            if (not d.get('gripper_valid') or type(stamp) not in (int,float)
                    or not 0 <= t-stamp <= s['max_feedback_age_s']
                    or (last_stamp is not None and stamp < last_stamp)):
                raise ValueError('夹爪开度或力矩反馈缺失、过期或时间倒退')
            if stamp == last_stamp:
                time.sleep(period)
                continue
            if release_at_rest and t-started < startup['preflight_s']:
                time.sleep(period)
                continue
            if last_stamp is not None and stamp-last_stamp > s['max_feedback_age_s']:
                stable_since = None
            last_stamp = stamp
            measured_raw = round(measured * units)
            error_raw = max(0, goal_raw-measured_raw) if release_at_rest else abs(goal_raw-measured_raw)
            if last_target is None:
                last_target = min(goal, measured) if release_at_rest else measured
                progress_stamp, progress_error = stamp, error_raw
            elif progress_error-error_raw >= max(1, drift_raw):
                # Only new measured progress towards the goal extends the deadline.
                progress_stamp, progress_error = stamp, error_raw
            if release_at_rest:
                last_target = min(goal, max(last_target, measured))
            error = goal - last_target
            step = s['gripper_speed_m_s'] * period
            next_target = goal if abs(error)<=step else last_target + math.copysign(step, error)
            if (next_target != last_target and abs(next_target-measured) <= lead
                    and (not release_at_rest or round(next_target*units) > measured_raw)):
                if not may_continue():
                    raise InterruptedError('夹爪对齐已取消')
                before_send()
                self._gripper_hold_target_m = None
                self._gripper_control_state = 'opening'
                self.arm.GripperCtrl(round(next_target*units),effort_limit,1,0)
                release_sent = True
                last_target = next_target
                if last_target == goal:
                    progress_stamp = stamp
            if last_target == goal and error_raw <= arrival_raw:
                if stable_since is None:
                    stable_since, low, high = stamp, measured_raw, measured_raw
                low, high = min(low, measured_raw), max(high, measured_raw)
                if high-low > drift_raw:
                    stable_since, low, high = stamp, measured_raw, measured_raw
                elif stamp-stable_since >= check['stable_s']:
                    self._gripper_hold_target_m = None
                    self._gripper_control_state = 'open'
                    return fb
            else:
                stable_since = None
            if stamp-progress_stamp >= check['settle_timeout_s']:
                raise TimeoutError(f"夹爪 {check['settle_timeout_s']:g} 秒未确认到位：实测 {measured*1000:.1f} mm，"
                                   f'力矩原值 {effort}，已下发 {last_target*1000:.1f} mm，'
                                   f'初态目标 {goal*1000:g} mm')
            time.sleep(period)
        raise TimeoutError(f'夹爪对齐总时限已到，目标 {goal*1000:g} mm')

    def hold(self,fb):
        """Request the measured joint position once; never reset or disable drives.

        This is a position command, not a hardware emergency stop or proof of
        standstill. The operator must validate stopping travel on the real arm.
        """
        def validate(measured):
            arm_feedback=self.arm_hold_feedback(measured)
            usable_arm(arm_feedback,now(),self.safety)
            if not arm_feedback['enabled'] or measured['device'].get('firmware_matches') is not True:
                raise ValueError('驱动或固件状态不允许请求保持')
        validate(fb)
        # A one-shot target can be ignored before the mode change takes effect.
        # Already in joint mode: avoid an unnecessary mode change and delay.
        if fb['device'].get('mode_feed')!=1:
            requested=now()
            self.arm.MotionCtrl_2(0x01,0x01,self.safety['sdk_speed_percent'],0)
            while True:
                fb=self.read()
                validate(fb)
                if (fb['device'].get('mode_feed')==1
                        and fb['device'].get('status_source_s',0.)>requested):
                    break
                if now()-requested>=parameter(self.safety,'transport')['mode_confirmation_s']:
                    raise TimeoutError('保持前关节模式确认超时')
                time.sleep(settings('transport')['mode_poll_s'])
        joints=[round(math.degrees(x)*1000) for x in fb['joint_rad']]
        self.arm.JointCtrl(*joints)
        self._cartesian_mode_configured=None
        self._last_cartesian_pose=None

        # A jaw problem must not undo an already-issued joint hold.
        d = fb['device']
        target = None
        jaw_error = None
        if self.safety['gripper_motion_enabled']:
            if not (d['gripper_valid'] and d['gripper_enabled'] and not d['gripper_fault']
                    and 0 <= now()-d['gripper_source_s'] <= self.safety['max_feedback_age_s']
                    and valid_gripper_width(fb.get('width_m'), self.safety)):
                jaw_error = '夹爪反馈异常或未使能，跳过夹爪指令'
            else:
                latched = getattr(self, '_gripper_hold_target_m', None)
                width = latched if valid_gripper_width(latched, self.safety) else fb['width_m']
                try:
                    self.arm.GripperCtrl(round(width*self.safety['gripper_sdk_units_per_m']),
                                         self.safety['gripper_effort_raw'],1,0)
                    target = width
                    self._gripper_control_state = 'contact_hold' if latched is not None else 'paused'
                except Exception as exc:
                    jaw_error = '夹爪保持发送未确认：' + str(exc)
        return dict(fb, hold_gripper_target_m=target, hold_gripper_error=jaw_error)

    def stop(self,fb,safety):
        # Manufacturer fallback: damped descent, NOT position holding.
        # Recovery/reset can remove torque and must never run automatically.
        self.arm.MotionCtrl_1(0x01,0,0)

    def close(self):
        self.raw.close()
        self.arm.DisconnectPort()
        self.owner.close()

