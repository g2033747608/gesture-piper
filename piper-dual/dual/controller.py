"""Two independent hardware writers and one revocable operator session."""
from contextlib import ExitStack
import math
import json
import secrets
import sys
import threading

from collection.cameras import Camera
from collection.robot_bridge import Bridge
from collection.settings import settings
from collection.startup import teaching_finished
from collection.timeline import now, vector
from .profile import SIDES, save_profiles
from .recording import Demonstrations

MAX_XY_HOLD_DEFERRAL_S = .070


class Pair:
    def __init__(self, mode, profiles, folder):
        self.mode = mode
        self.lock = threading.RLock()
        self.done = threading.Event()
        self.bridges, self.cameras, self.logs = {}, {}, {}
        self.states = {s: dict(phase='connecting', last=0, detail='') for s in SIDES}
        self.camera_errors = {}
        self.epoch = 0
        self.token = self.home = self.owner = self.trip = None
        self.busy = self.stopping = False
        self.pending_home = None
        self.release_held = False
        self.homed = set()
        self.has_armed = False
        self.targets = {s: ([0.]*6 if mode=='mock' else profiles[s][1]['startup']['target_joint_deg']) for s in SIDES}
        self.tolerance = {s: profiles[s][1]['startup']['ready_tolerance_deg'] for s in SIDES}
        self.jaws = {s: profiles[s][1]['gripper'] for s in SIDES}
        self.home_width = profiles['left'][1]['startup'].get('home_gripper_width_m')
        self.width_tolerance = profiles['left'][1]['diagnostics']['gripper_check']['arrival_tolerance_mm']/1000
        self.last_reason = ''
        self.since = self.last_contact = 0
        self.sequence = 0
        self.last_xy_capture = {}
        self.limits = settings()
        self.recording = Demonstrations(mode, profiles, folder)
        save_profiles(profiles, folder)
        try:
            for side in SIDES:
                base = folder / side
                station = profiles[side][0]
                self.logs[side] = (base/'events.jsonl').open('x', buffering=1)
                self.bridges[side] = Bridge(sys.executable, mode, base,
                    lambda event, side=side: self.observe(side, event), base/'device', base)
                if station['cameras']:
                    try:
                        self.cameras[side] = Camera(station['cameras'][0], station, mode=='mock',
                            lambda _name,n,t,image,side=side:self.recording.frame(side,n,t,image))
                    except Exception as exc:
                        self.camera_errors[side] = str(exc)
            scene=next((s for s in self.recording.station['cameras'] if s['name']=='policy_rgb'),None)
            if scene and self.recording.enabled:
                try:
                    self.cameras['scene']=Camera(scene,self.recording.station,mode=='mock',
                        lambda _name,n,t,image:self.recording.frame('scene',n,t,image))
                except Exception as exc:self.camera_errors['scene']=str(exc)
            threading.Thread(target=self.watch, daemon=True).start()
        except BaseException:
            self.close()
            raise

    def observe(self, side, event):
        self.recording.observe(side,event)
        kind = event['kind']
        with self.lock:
            state = self.states[side]
            if 'runtime' in event:
                state.update(event['runtime'])
            if event.get('feedback'):
                fb = event['feedback']
                device = fb.get('device',{})
                state.update(last=event['t'], arm_source=device.get('arm_source_s',fb.get('source_s',0)),
                             arm_healthy=(device.get('arm_valid',fb.get('valid')) and not device.get('arm_fault',fb.get('fault'))
                                          and device.get('firmware_matches',True)),
                             xyz_m=fb.get('xyz_m'), joint_rad=fb.get('joint_rad'),
                             width_m=fb.get('width_m'),
                             gripper_effort_raw=device.get('gripper_effort_raw'),
                             gripper_control_state=device.get('gripper_control_state'))
            if kind == 'bridge_offline':
                state.update(phase='offline', teleop_ready=False, detail=state.get('detail') or '控制进程断开')
            if kind == 'startup_complete' or (kind == 'result' and event['op']=='initialize') or kind=='bridge_offline':
                if self.home == side:
                    self.finish_home(side, event)
            if (kind in ('bridge_offline','disarmed') and (self.token or self.home)
                    and event['t'] >= self.since and event.get('reason') != 'operator_pause'):
                self.trip = side + ' ' + (event.get('reason') or '控制进程断开')
            log = kind != 'feedback' or (self.mode!='read-only' and event['t'] - state.get('last_logged', 0) >= .1)
            if kind == 'feedback' and log:
                state['last_logged'] = event['t']
        if log:
            row = {k:event[k] for k in ('kind','t','op','ok','reason','mode','measurement_id',
                    'command_sequence','source_sequence','dispatch_reason','target','regulation','stop') if k in event}
            if event.get('feedback'):
                row['feedback'] = {k:event['feedback'].get(k) for k in ('xyz_m','joint_rad','width_m','enabled','fault')}
                device=event['feedback'].get('device',{})
                for key in ('gripper_effort_raw','gripper_control_state','gripper_hold_target_m'):
                    if key in device:row['feedback'][key]=device[key]
            if event.get('runtime'):
                row['phase'] = event['runtime']['phase']
            self.logs[side].write(json.dumps(row, ensure_ascii=False)+'\n')

    def at_home(self, side):
        state = self.states[side]
        q = state.get('joint_rad') or []
        width = state.get('width_m')
        units = self.jaws[side]['gripper_sdk_units_per_m']
        jaw_ready = self.home_width is None or (width is not None and math.isfinite(width)
            and abs(round(width*units)-round(self.home_width*units)) <= round(self.width_tolerance*units))
        return (jaw_ready and self.healthy_arm(state) and len(q) == 6 and
                all(abs(math.degrees(v)-target) <= self.tolerance[side]
                    for v,target in zip(q,self.targets[side])))

    def ready_to_arm(self):
        return (self.homed == set(SIDES) and
                all(self.healthy_arm(self.states[s]) and self.states[s].get('teleop_ready') for s in SIDES)
                and (self.has_armed or all(self.at_home(s) for s in SIDES)))

    def home_input_errors(self, sides):
        issues = []
        if self.mode != 'live':
            return issues
        for side in sides:
            arm = self.states[side]
            name = '左臂' if side == 'left' else '右臂'
            width = arm.get('width_m')
            low = 0 if self.home_width is not None else self.jaws[side]['gripper_min_m']
            high = self.jaws[side]['gripper_max_m']
            if width is None or not math.isfinite(width):
                issues.append(name + '缺少夹爪开度反馈')
            elif not low <= width <= high:
                issues.append(f'{name}夹爪反馈 {width*1000:.1f} mm，回初态要求 {low*1000:g}–{high*1000:g} mm')
            mode = arm.get('ctrl_mode')
            allow_handover = self.home_width is not None and arm.get('motor_enabled') and teaching_finished(arm)
            if mode not in (0, 1) and not allow_handover:
                issues.append(f'{name}控制模式 {mode}，请先结束示教或回放，再回初态')
        return issues

    def finish_home(self, side, event):
        # Called with the coordinator lock. initialize() queues without waiting for an ACK.
        following, self.pending_home = self.pending_home, None
        if (event['kind']=='startup_complete' and event.get('ok') and self.at_home(side)
                and self.owner and not self.trip and not self.stopping and not self.done.is_set()
                and now()-self.last_contact <= 2):
            self.homed.add(side)
            if following and self.healthy_arm(self.states[following]):
                issues = self.home_input_errors([following])
                if issues:
                    self.homed.clear()
                    self.last_reason = '；'.join(issues)
                    self.home = self.owner = None
                    return
                self.home = following
                try:
                    self.bridges[following].initialize(release_held=self.release_held)
                except OSError as exc:
                    self.trip = str(exc)
                return
            if following:
                self.homed.clear()
                self.last_reason = '另一侧反馈异常，已中止回初态'
        else:
            self.homed.clear()
            self.has_armed=False
            self.last_reason = event.get('reason') or self.last_reason or '回初态未完成'
        self.home = self.owner = None

    def watch(self):
        while not self.done.wait(.025):
            with self.lock:
                if self.stopping or not (self.token or (self.home and self.owner)):
                    continue
                reason = self.trip
                if self.token and any(now()-s['last'] > self.limits['watchdog_s'] for s in self.states.values()):
                    reason = reason or '设备反馈中断'
                if self.home:
                    peer = self.states['right' if self.home == 'left' else 'left']
                    if not self.healthy_arm(peer):
                        reason = reason or '另一条臂的反馈异常'
                if self.home and now()-self.last_contact > 2:
                    reason = reason or '回初态期间操作网页断开'
                if not reason:
                    continue
                epoch = self.epoch
            self.pause(reason, expected=epoch)

    def status(self):
        with self.lock:
            arms = {s: dict(state) for s,state in self.states.items()}
            for s in SIDES:
                arms[s]['arm_healthy'] = bool(self.healthy_arm(self.states[s]))
                cam = self.cameras.get(s)
                arms[s]['camera'] = ('在线' if cam.healthy() else cam.error or '等待画面') if cam else self.camera_errors.get(s,'未配置')
            reason = self.last_reason
            if not reason and all(a['phase']=='waiting' and a['arm_healthy'] for a in arms.values()):
                reason = '；'.join(self.home_input_errors(SIDES))
            return dict(mode=self.mode, arms=arms, active=bool(self.token), home=self.home,
                        task_ready=self.ready_to_arm(), home_deg=self.targets,home_gripper_width_m=self.home_width,
                        at_home={s:bool(self.at_home(s)) for s in SIDES},
                        stopping=self.stopping, generation=self.epoch, reason=reason, server_s=now(),
                        cameras={s:dict(ready=c.healthy(),error=c.error,frame=c.count) for s,c in self.cameras.items()},
                        **self.recording.status(self.cameras))

    def queue(self, op, messages):
        # Called under self.lock. Never wait for a bridge while holding this lock.
        pending, errors = {}, []
        for side, message in messages.items():
            try:
                pending[side] = self.bridges[side].submit(op, **message)
            except Exception as exc:
                errors.append(side+' '+str(exc))
        return pending, errors

    @staticmethod
    def receive(batch):
        pending, errors = batch
        for side, wait in pending.items():
            try:
                result = wait()
                if not result['ok']:
                    errors.append(side+' '+result.get('reason','指令失败'))
            except Exception as exc:
                errors.append(side+' '+str(exc))
        return errors

    def pause(self, reason, expected=None):
        with self.lock:
            if expected is not None and expected != self.epoch:
                return
            self.epoch += 1
            epoch = self.epoch
            self.token = self.owner = self.trip = self.pending_home = None
            self.last_xy_capture.clear()
            if self.home:
                self.homed.clear()
                self.has_armed=False
            self.busy = False
            self.stopping = True
            self.last_reason = reason
            batch = self.queue('pause', {s:{} for s in SIDES})
        errors = self.receive(batch)
        with self.lock:
            if self.epoch == epoch:
                self.stopping = False
                if errors:
                    self.homed.clear()
                    self.has_armed=False
                    self.last_reason += '；保持未确认：'+' / '.join(errors)
        return errors

    def healthy_arm(self, state):
        return (state.get('arm_healthy') and state['phase'] != 'offline'
                and 0 <= now() - state.get('arm_source', 0) <= self.limits['max_feedback_age_s'])

    def require_generation(self, generation):
        if type(generation) is not int or generation != self.epoch:
            raise ValueError('控制状态已改变，请根据当前状态重新操作')

    def initialize(self, side, owner, generation, release_held=False):
        with self.lock:
            if self.recording.ep:raise ValueError('请先结束并保存示范，再回初态')
            self.require_generation(generation)
            if side not in (*SIDES, 'both') or self.mode not in ('mock','live'):
                raise ValueError('当前模式无法回初态')
            if self.done.is_set() or self.home or self.token or self.stopping or self.busy:
                raise ValueError('请先停止双臂或等待另一侧完成回初态')
            if not all(self.healthy_arm(s) for s in self.states.values()):
                raise ValueError('需要两台设备均在线')
            issues = self.home_input_errors(SIDES if side == 'both' else [side])
            if issues:
                raise ValueError('；'.join(issues))
            self.epoch += 1
            self.since = self.last_contact = now()
            self.trip = None
            self.has_armed=False
            self.release_held=release_held is True
            if side == 'both':
                self.homed.clear()
                first, following = SIDES
            else:
                self.homed.discard(side)
                first, following = side, None
            self.last_reason = ''
            self.bridges[first].initialize(release_held=self.release_held)
            self.home, self.pending_home, self.owner = first, following, owner

    def heartbeat(self, owner):
        with self.lock:
            if owner == self.owner:
                self.last_contact = now()

    def execute(self, op, body, owner):
        deferred = []
        with self.lock:
            if self.recording.ep:
                if self.recording.ep.end is not None:raise ValueError('请先保存已截止的示范')
                if owner!=self.recording.owner:raise ValueError('请使用当前录制示范的页面')
            if self.done.is_set() or self.home or self.stopping or self.busy or self.trip:
                raise ValueError('控制器正在回初态、停止或处理上一帧')
            if op == 'arm':
                self.require_generation(body.get('generation'))
                if self.token or not self.ready_to_arm():
                    raise ValueError('请先回到双臂任务初态并确认到位')
                self.since = now()
                self.sequence = 0
                self.last_xy_capture.clear()
                self.token = secrets.token_urlsafe(24)
                self.owner = owner
                self.epoch += 1
                self.last_reason = ''
                messages = {s:dict(lease=self.token) for s in SIDES}
            else:
                if not self.token or body.get('token') != self.token or self.owner != owner:
                    raise ValueError('遥操凭证已失效，请重新启用')
                seq = body.get('sequence')
                captured = vector([body.get('capture_s')],1)[0]
                if type(seq) is not int or seq <= self.sequence:
                    raise ValueError('输入顺序无效')
                if not 0 <= now()-captured <= self.limits['max_command_age_s'] or captured < self.since:
                    return dict(dropped=True)
                measurement_id=body.get('measurement_id',str(self.epoch)+'-'+str(seq))
                if not isinstance(measurement_id,str) or not 1<=len(measurement_id)<=self.limits['transport']['measurement_id_max_chars']:
                    raise ValueError('无效测量编号')
                messages = {}
                for s in SIDES:
                    sample = body['arms'][s]
                    mode, delta = sample['mode'], vector(sample['delta'],3)
                    if (mode not in ('XY_HOLD','Z_CLOSE','Z_OPEN','HOLD') or
                        (mode=='HOLD' and any(delta)) or (mode=='XY_HOLD' and delta[2]) or
                        (mode.startswith('Z_') and any(delta[:2]))):
                        raise ValueError(s+' 手势与位移不一致')
                    defer = sample.get('defer_xy_hold', False)
                    if type(defer) is not bool or (defer and mode!='HOLD'):
                        raise ValueError(s+' 只能暂缓零位移保持指令')
                    prior_capture = self.last_xy_capture.get(s)
                    if defer and prior_capture is not None and captured>prior_capture:
                        remaining = prior_capture + self.limits['max_command_age_s'] - now()
                        if 0 < remaining <= MAX_XY_HOLD_DEFERRAL_S:
                            # No submission to this bridge and no renewal: its
                            # existing input expiry will request an actual HOLD.
                            deferred.append(s)
                            continue
                    messages[s] = dict(mode=mode, delta=delta, lease=self.token, sequence=seq,
                                       measurement_id=measurement_id, capture_s=captured)
                self.sequence = seq
            epoch, token = self.epoch, self.token
            self.busy = True
            batch = self.queue(op, messages)
        errors = self.receive(batch)
        with self.lock:
            if self.epoch != epoch:
                raise ValueError('本次操作已停止')
            if not errors and not self.trip:
                self.busy = False
                if op=='arm':
                    self.has_armed=True
                    return dict(token=token)
                self.last_xy_capture = {side:message['capture_s'] for side,message in messages.items()
                                        if message['mode']=='XY_HOLD'}
                return dict(accepted=True,deferred_xy_sides=deferred)
            reason = ' / '.join(errors) or self.trip
        self.pause(reason, expected=epoch)
        raise ValueError(reason)

    def close(self):
        self.done.set()
        with ExitStack() as cleanup:
            cleanup.callback(self.recording.close)
            for logfile in self.logs.values():
                cleanup.callback(logfile.close)
            for cam in self.cameras.values():
                cleanup.callback(cam.close)
            for bridge in self.bridges.values():
                cleanup.callback(bridge.close)
            if self.bridges:
                self.pause('服务退出')
