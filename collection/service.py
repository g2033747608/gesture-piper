import datetime
from collections import deque
import hashlib
import json
import math
import os
import secrets
import threading
import time
import uuid
from pathlib import Path
from .routes import application
from .timeline import ROOT,config,now,read,write
from .recording_gate import StartPose
from .motion_guard import usable,validate_limits
from .gripper_control import home_release_required
from .workspace import workspace_status
from .cameras import Camera
from .demonstration_archive import SingleDemonstrations
from .recorder import Episode,line
from .robot_bridge import Bridge
from .sdk_contract import SDK_VERSION,SDK_INTERFACE
from .settings import settings,apply_trial
from .runtime_state import RuntimeState

class Station:
    def __init__(self,mode,operator,sdk_python,teach=False,engineering=False,base=None):
        self.mode=mode
        self.station,self.safety,self.task=config(mode=='mock')
        if mode=='live':
            self.station['tool_id']=self.safety['tool_id']
            for camera in self.station['cameras']:
                if camera['name']=='policy_rgb':camera['mount']=self.safety['camera_mount']
        self.runtime=RuntimeState('connecting').snapshot()
        self.start_requested=False
        self.sid=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8]
        root=Path(base or ROOT)
        self.base=root/'.local/checks' if mode=='mock' or engineering else root
        demonstration=self.station.get('demonstration',{})
        self.engineering_recording=bool(engineering and demonstration.get('enabled'))
        destination=Path(demonstration['root'])/'single' if demonstration.get('enabled') and mode!='mock' and base is None else self.base/'datasets/single_pick'
        self.demo_archive=(SingleDemonstrations(destination,Path.home()/'.local/share/Trash')
                           if demonstration.get('enabled') and mode=='live' and base is None else None)
        self.demo_can_offset=0
        self.root=destination/self.sid
        self.logs=self.base/'logs'/self.sid
        self.logs.mkdir(parents=True)
        self.root.mkdir(parents=True)
        (self.root/'device').mkdir()
        self.diag=(self.logs/'events.jsonl').open('x',encoding='utf8')
        self.journal=(self.logs/'browser.jsonl').open('x',encoding='utf8')
        self.lock=threading.RLock()
        self.operations=threading.Lock()
        self.control_lock=threading.Lock()
        self.pause_generation=0
        self.ep=None
        self.fb=None
        self.last_result=None
        self.last_command=None
        self.command_times=deque()
        self.command_count=0
        self.command_skipped_ticks=0
        self.last_stop=None
        self.offline=False
        self.armed=False
        self.owner=None
        self.token=secrets.token_urlsafe(32)
        self.lease=None
        self.acks={}
        self.cameras={}
        self.bridge=None
        self.shutdown=None
        self.teach=teach
        self.pose=StartPose(self.task['start_tolerance'],self.safety)
        self.pose_path=(self.base/'mock_task' if mode=='mock' else root/'.local/runtime')/'start_pose.json'
        self.pose_path.parent.mkdir(exist_ok=True,parents=True)
        self.binding={k:self.station[k] for k in ('station_id','calibration_id','tool_id','can','expected_firmware','cameras')}
        if self.pose_path.is_file():
            target=read(self.pose_path)
            if target.get('binding')!=self.binding:raise ValueError("任务起点与当前设备标定不同")
            self.pose.target=target
        try:
            if mode=='live':
                from .startup import validate_startup
                validate_startup(self.safety['startup'],self.safety)
                if not self.station['tool_id']:raise ValueError('需登记末端工具')
            active=[spec for spec in self.station['cameras'] if spec['enabled']]
            if not active or self.task['policy_camera'] not in [c['name'] for c in active]:
                raise ValueError('需启用 policy_rgb')
            if len({c['name'] for c in active})!=len(active) or len({os.path.realpath(c['path']) for c in active})!=len(active):
                raise ValueError('相机名称和设备必须唯一')
            self.bridge=Bridge(sdk_python or self.station['sdk_python'],mode,self.logs,self.bridge_event,self.root/'device')
            # Finish CAN initialization before starting the USB camera stream.
            # Starting V4L2 while the SDK child initializes can lose the first frame
            # on this workstation; a later camera open works with the same format.
            deadline=time.monotonic()+self.safety['transport']['bridge_start_timeout_s']
            while self.fb is None and not self.offline and time.monotonic()<deadline:
                time.sleep(self.safety['transport']['bridge_start_poll_s'])
            for spec in active:
                if mode=='live' and (not spec['mount'] or not spec['path'].startswith('/dev/v4l/by-')):
                    raise ValueError("请先为真机相机配置安装位置和稳定设备路径")
                cam=Camera(spec,self.station,mode=='mock',self.frame)
                self.cameras[cam.name]=cam
            write(self.root/'session.json',dict(session_id=self.sid,task=self.task,station=self.station,
                  mode=mode,operator_id=operator,safety=self.safety,engineering=bool(engineering or mode=='mock'),
                  cameras={k:v.info for k,v in self.cameras.items()},sdk_expected=SDK_VERSION,sdk_interface=SDK_INTERFACE,
                  device_log='device/can.jsonl' if mode!='mock' else None,
                  clock=dict(host_epoch_s=time.time(),host_monotonic_s=now()),
                  can_format=['host_monotonic_s','arbitration_id','payload_hex','kernel_rx_overflow_total'],
                  device_diagnostics='SDK status and units in robot_state; original CAN bytes in device_log'))
        except BaseException:
            self.close()
            raise

    def start(self):
        """Called only after the HTTP server and camera have initialized."""
        if self.mode=='live' and not self.offline and self.safety['startup']['auto_initialize'] and not self.start_requested:
            self.start_requested=True
            self.bridge.initialize()

    def frame(self,name,index,t,frame):
        with self.lock:
            if self.ep:self.ep.frame(name,index,t,frame)

    def bridge_event(self,event):
        with self.lock:
            if (event['kind']=='startup_complete' and event.get('ok')) or (event['kind']=='result' and event.get('op')=='arm' and event.get('ok')):
                self.last_command=None;self.command_times.clear()
            if event['kind']=='command':
                self.last_command=event
                self.command_skipped_ticks+=event['skipped_ticks']
                if event['sent'] is True:
                    stamp=event['dispatch_started_s'];self.command_count+=1
                    self.command_times.append(stamp)
                    while self.command_times and self.command_times[0]<stamp-1.:self.command_times.popleft()
            if 'runtime' in event:self.runtime=event['runtime']
            if event['kind']=='startup_complete' and event.get('ok'):
                self.fb=event['feedback']
                self.station,self.safety=apply_trial(self.station,self.safety,dict(self.safety,reference=event['reference']))
                self.pose.safety=self.safety
                self.pose.target=dict(binding=self.binding,feedback=self.fb)
                write(self.root/'runtime_reference.json',dict(reference=event['reference'],startup=event['runtime']))
                print('[初始化完成] 已到配置初态并保持使能；等待网页绑定手势、启用遥操。',flush=True)
            elif event['kind']=='startup_complete' and not event.get('ok'):
                print('[启动未完成] '+event.get('reason','请查看启动状态')+'；没有进入遥操就绪状态。',flush=True)
            if event['kind']=='startup' and event.get('event',{}).get('event')=='startup_phase':
                state=event.get('runtime',{});progress=state.get('progress')
                label='初态到位，正在建立遥操参考' if state.get('phase')=='ready' else state.get('label','初始化')
                print('[启动] '+label+(' %s/%s'%(progress['step'],progress['total']) if progress else ''),flush=True)
            if event['kind']=='startup' and event.get('feedback') is not None:self.fb=event['feedback']
            if 'stop' in event:self.last_stop=event['stop']
            ep=self.ep
            if event['kind']=='feedback':
                self.fb=event['feedback']
                self.armed=event['armed']
                self.pose.observe(self.fb)
                if ep and ep.end is None and event['t']>=ep.start:
                    ep.row('robot_state',dict(self.fb,t=event['t'],received_s=now()))
                    if (not self.fb['valid'] or self.fb['fault'] or event['t']-self.fb['source_s']>self.safety['max_feedback_age_s']) and '无效机器人反馈' not in ep.errors:
                        ep.errors.append('无效机器人反馈')
                    if self.fb['device'].get('can_rx_drops',0)>ep.raw_drop_start and 'CAN接收溢出' not in ep.errors:
                        ep.errors.append('CAN接收溢出')
                    if any(not c.healthy() for c in self.cameras.values()) and '场景相机缺流' not in ep.errors:
                        ep.errors.append('场景相机缺流')
            else:
                if event['kind'] in ('bridge_offline','disarmed'):
                    self.armed=False
                    self.lease=None
                    if event['kind']=='bridge_offline':
                        self.fb=None
                        self.offline=True
                        self.runtime=dict(self.runtime,phase='offline',label='控制进程已断开',teleop_ready=False)
                    if ep and ep.end is None and event['kind']=='bridge_offline':ep.errors.append('控制进程中断')
                line(self.diag,event)
                if ep and ep.end is None:ep.row('events',event)
                if event['kind']=='command' and ep and ep.end is None:ep.row('commands',event)

    def status(self):
        with self.lock:
            runtime=dict(self.runtime)
            runtime['feedback_fresh']=bool(self.fb and self.fb.get('valid') and
                0<=now()-self.fb['source_s']<=self.safety['max_feedback_age_s'])
            runtime['teleop_ready']=runtime.get('teleop_ready',False) and runtime['feedback_fresh']
            tick=now();times=[t for t in self.command_times if 0<=tick-t<=1.]
            measured_hz=((len(times)-1)/(times[-1]-times[0]) if len(times)>1 and
                         tick-times[-1]<=max(.1,2./self.safety['command_send_hz']) else 0.)
            return dict(runtime=runtime,session=self.sid,mode=self.mode,teach=self.teach and not self.pose.target,
                        last_command=self.last_command,
                        command_output=dict(configured_hz=self.safety['command_send_hz'],measured_hz=measured_hz,
                            total_sent=self.command_count,skipped_ticks=self.command_skipped_ticks,
                            last_dispatch_s=times[-1] if times else None),
                        gesture_parameters=self.task['gesture_parameters'],speed_presets=self.safety['speed_presets'],
                        gripper_motion_enabled=self.safety['gripper_motion_enabled'],max_feedback_age_s=self.safety['max_feedback_age_s'],
                        gripper_release_required=(self.mode=='live' and self.safety['gripper_motion_enabled']
                            and home_release_required(self.fb,self.safety,self.safety['startup'].get('home_gripper_width_m'))),
                        max_command_age_s=self.safety['max_command_age_s'],
                        transport_parameters=self.safety['transport'],config_source='config/control.json',
                        config_revision=hashlib.sha256(json.dumps(settings(),sort_keys=True).encode()).hexdigest()[:12],
                        feedback=self.fb,bridge_offline=self.offline,server_s=now(),armed=self.armed,lease=self.lease,
                        stop=self.last_stop,
                        control_policy=self.safety.get('control_policy'),
                        trial=bool(self.safety.get('trial')),
                        trial_limits=({'speed_mm_s':self.safety['speed_m_s']*1000,
                          'max_step_mm':self.safety['max_step_m']*1000,
                          'sdk_speed_percent':self.safety['sdk_speed_percent'],
                          'joint_speed_limit_rad_s':self.safety['trial']['max_motor_speed_mrad_s']/1000,
                          **workspace_status(self.safety)}
                          if self.safety.get('trial') else None),
                        start_pose=self.pose.check(now()),result=self.last_result,
                        recording_allowed=bool(self.engineering_recording or (self.safety['commissioned'] and not self.safety.get('trial'))),
                        engineering_recording=self.engineering_recording,
                        recording_ready=(self.pose.check(now(),teaching=self.engineering_recording)
                            if all(c.healthy() for c in self.cameras.values()) else dict(ready=False,reason='相机未就绪')),
                        recording_directory=str(self.ep.folder if self.ep else (
                            self.demo_archive.daily_folder() if self.demo_archive else self.root)),
                        target_start=self.pose.target and self.pose.target['feedback'],
                        episode=self.ep.id if self.ep else None,
                        phase=('cutoff' if self.ep.end else 'recording') if self.ep else 'idle',
                        cameras={k:dict(ready=v.healthy(),error=v.error,frame=v.count) for k,v in self.cameras.items()})

    def op(self,name,d,request_received_s=None):
        if name=='home':
            with self.lock,self.control_lock:
                if self.mode!='live' or self.offline:raise ValueError('当前模式不能回初态')
                if self.ep:raise ValueError('先保存或放弃当前示范，再回初态')
                if self.armed or self.lease:raise ValueError('请先停止并保持，再回初态')
                if self.runtime.get('phase') in ('connecting','checking','enabling','position_mode','initializing','settling'):
                    raise ValueError('正在回初态，请等待完成或按 Esc 暂停')
                self.runtime=dict(self.runtime,phase='checking',label='检查当前位置',detail='',initialized=False,teleop_ready=False,progress=None)
                self.last_result=None
                self.pose.samples.clear()
                try:self.bridge.initialize(open_gripper=True,release_held=d.get('release_held') is True)
                except Exception:
                    self.runtime.update(phase='failed',label='回初态未开始',detail='无法向控制进程提交请求')
                    raise
            return dict(ok=True,accepted=True)
        if name=='exit':
            if self.ep:raise ValueError('先保存或放弃当前示范')
            stopped=self.op('pause',{})
            if not stopped['ok']:raise ValueError('停止尚未确认，请留在页面检查机械臂状态')
            self.owner=None
            if self.shutdown:threading.Thread(target=self.shutdown,daemon=True).start()
            return dict(ok=True)
        if name=='control':
            cmd={k:d.get(k) for k in ('lease','capture_s','sequence','measurement_id','mode','delta')}
            received=now()
            transport=d.get('transport')
            if transport is not None:
                if not isinstance(transport,dict) or transport.get('version')!=1:
                    raise ValueError('控制传输日志格式错误')
                ids=transport.get('measurement_ids',[]);frames=transport.get('source_frames',[])
                if (not isinstance(ids,list) or not isinstance(frames,list) or not 1<=len(ids)<=self.safety['transport']['pending_frames']
                    or len(ids)!=len(frames) or any(not isinstance(x,str) or len(x)>self.safety['transport']['measurement_id_max_chars'] for x in ids)
                    or len(json.dumps(transport,allow_nan=False))>self.safety['transport']['transport_max_bytes']):
                    raise ValueError('控制传输日志长度或数据错误')
            local_reason=None
            if not self.lease or d.get('lease')!=self.lease:
                local_reason='遥操未启用'
            elif self.safety.get('control_policy',{}).get('scene_camera_required_for_control',True) and not all(c.healthy() for c in self.cameras.values()):
                local_reason='场景相机失联，遥操暂停'
            try:
                if local_reason:
                    if self.lease and cmd['lease']==self.lease:self.op('pause',{})
                    raise ValueError(local_reason)
                result=self.bridge.request('control',**cmd)
            except (OSError,ValueError) as exc:
                result=dict(id=uuid.uuid4().hex,t=now(),sent=False if local_reason else None,
                            ok=False,reason=str(exc),measurement_id=cmd['measurement_id'])
            with self.lock:
                # Browser timings are diagnostic only; capture_s remains the safety input.
                capture=cmd['capture_s']
                result['timing']=dict(http_received_s=received if request_received_s is None else request_received_s,
                    service_received_s=received,bridge_handling_s=result.get('handling_s'),
                    dispatch_started_s=result.get('dispatch_started_s'),dispatch_returned_s=result.get('dispatch_returned_s'),
                    bridge_result_s=result['t'],service_response_s=now(),
                    input_age_at_service_ms=(received-capture)*1000
                        if isinstance(capture,(int,float)) and math.isfinite(capture) else None)
                self.last_result=result
                entry=dict(event='control',received_s=received,t=result['t'],request=cmd,
                           target=result.get('target'),sdk_sent=result.get('sent'),ok=result['ok'],
                           accepted=result.get('accepted',False),scheduled=result.get('scheduled',False),
                           reason=result.get('reason'),measurement_id=cmd['measurement_id'],event_id=result['id'],
                           feedback_before=result.get('feedback_before'),dispatch_reason=result.get('dispatch_reason'),
                           regulation=result.get('regulation',[]),dropped=result.get('dropped',False),
                           feedback_source_s=(self.fb or {}).get('source_s'),transport=transport,timing=result['timing'])
                target=result.get('target') or {}
                entry.update(mode=cmd['mode'],requested_delta_m=cmd['delta'],target_xyz_m=target.get('xyz_m'),
                             target_rpy_rad=target.get('rpy_rad'),target_width_m=target.get('width_m'))
                line(self.diag,entry)
                if self.ep and self.ep.end is None:self.ep.row('actions',entry)
                if not result['ok'] and cmd['lease']==self.lease:self.lease=None
            if local_reason:raise ValueError(local_reason)
            return result
        if name=='pause':
            with self.control_lock:
                self.pause_generation+=1
                self.lease=None
            return self.bridge.request('pause')
        if name=='arm':
            if hasattr(self,'runtime') and not self.runtime.get('teleop_ready'):raise ValueError('尚未就绪：'+self.runtime.get('detail',self.runtime.get('label','等待初始化')))
            if (self.safety.get('control_policy',{}).get('scene_camera_required_for_control',True) and not all(c.healthy() for c in self.cameras.values())) or self.ep and self.ep.end is not None:
                raise ValueError('检查场景相机及采集状态')
            if d.get('bound') is not True:raise ValueError('请先绑定控制手')
            with self.control_lock:generation=self.pause_generation
            lease=uuid.uuid4().hex
            result=self.bridge.request('arm',lease=lease)
            with self.control_lock:
                cancelled=generation!=self.pause_generation
                if result['ok'] and not cancelled:self.lease=lease
            if cancelled:
                self.bridge.request('pause')
                return dict(result,ok=False,lease=None,reason='启用请求已被停止操作撤销')
            return dict(result,lease=self.lease)
        if name in ('start','teach'):
            if not self.safety['commissioned'] and not (name=='start' and self.engineering_recording):
                raise ValueError('当前为工程练习，正式录制尚未验收开启')
            if self.lease or self.armed:
                paused=self.op('pause',{})
                if not paused['ok']:raise ValueError('暂停未确认，请检查反馈后重试')
            with self.lock:
                if self.ep:raise ValueError('上一条尚未保存')
                ready=self.pose.check(now(),teaching=name=='teach' or self.engineering_recording)
                if not ready['ready']:raise ValueError(ready['reason'])
                if not all(c.healthy() for c in self.cameras.values()):raise ValueError('相机未就绪')
                if name=='teach':
                    if not self.teach or self.pose_path.exists():raise ValueError('普通采集不可覆盖任务起点')
                    if self.mode!='mock' and not all(self.station[k] for k in ('calibration_id','tool_id')):
                        raise ValueError('请先填写工作站标定和工具')
                    reference=self.pose_path.with_suffix('.jpg')
                    reference.write_bytes(self.cameras['policy_rgb'].jpeg)
                    target=dict(binding=self.binding,feedback=self.fb,reference_rgb=reference.name,tolerances=self.pose.tol)
                    write(self.pose_path,target)
                    self.pose.target=target
                else:
                    if not d.get('bound') or not d.get('hand_camera'):raise ValueError('请开启人手摄像头并完成绑定')
                    initial=dict(actual=self.fb,target=self.pose.target,check=ready,
                                 object_placement=d.get('placement',''),hand_camera=d['hand_camera'],
                                 clock_sync=d.get('clock_sync'),hand_parameters=d.get('hand_parameters'),
                                 frame_at_start={n:c.count for n,c in self.cameras.items()})
                    if self.demo_archive:
                        self.demo_can_offset=(self.root/'device/can.jsonl').stat().st_size
                    self.ep=Episode(self.root,self.station,initial,list(self.cameras),
                        metadata=dict(engineering=self.engineering_recording or self.mode=='mock',training_approved=False,
                                      start_pose_verified=self.pose.check(now())['ready']))
                    self.ep.row('robot_state',dict(self.fb,t=self.ep.start))
                    (self.ep.folder/'initial_rgb.jpg').write_bytes(self.cameras['policy_rgb'].jpeg)
                    self.ep.row('events',dict(event='start',t=self.ep.start))
                return self.status()
        ep=self.ep
        if not ep or d.get('episode')!=ep.id:raise ValueError('本条编号已失效')
        if name=='mark':
            if d.get('outcome') not in ('success','failure','abandoned'):raise ValueError('无效结果')
            self.lease=None
            with self.lock:
                ep.stop(d['outcome'],str(d.get('reason','')),self.fb)
                if not self.fb or not self.pose.samples or not all(c.healthy() for c in self.cameras.values()):
                    ep.errors.append('截止时机器人或相机反馈缺失')
            try:
                result=self.bridge.request('pause')
                if not result['ok']:raise ValueError(result.get('reason','未收到暂停确认'))
            except (ValueError,OSError) as exc:
                ep.errors.append('截止后暂停未确认：'+str(exc))
            return self.status()
        if name=='save':
            with self.lock:
                if ep.end is None:raise ValueError('先标记本条结束')
                b=d.get('boundary') or {}
                if not ep.summary_written:
                    ep.row('events',dict(event='dispatch_summary',t=now(),skipped_while_busy=d.get('skipped_control_requests')))
                    ep.summary_written=True
                measured=ep.counts.get('hand_measurements',0)
                if (b.get('client_id')!=ep.id or self.acks.get(ep.id,0)!=b.get('last_sequence')
                        or b.get('completed')!=measured or b.get('written')!=measured):
                    if not d.get('allow_incomplete'):raise ValueError('请等待本条人手日志全部写入')
                    ep.errors.append('人手日志边界未确认')
                ep.saving=True
            try:
                result=ep.finish(b,d.get('hand_video'),d.get('allow_incomplete') is True)
                if self.demo_archive:
                    try:result=self.demo_archive.save(ep.folder,result,self.demo_can_offset)
                    except OSError as exc:
                        raise ValueError('示范归档失败，可重试保存：'+str(exc)) from exc
                with self.lock:self.ep=None
                return result
            finally:
                with self.lock:ep.saving=False
        raise ValueError('未知操作')

    def measurements(self,d):
        key=d['client_id']
        with self.lock:
            last=self.acks.get(key,0)
            rows=d['rows']
            if not rows or len(rows)>self.safety['transport']['journal_batch_max']:raise ValueError('批次长度错误')
            for row in rows:
                seq=row['sequence']
                if seq<=last:continue
                if self.ep and self.ep.id==key and self.ep.saving:raise ValueError('本条正在保存')
                if seq!=last+1:raise ValueError('人手日志序号不连续')
                entry=dict(row,received_s=now(),client_id=key)
                line(self.journal,entry)
                if self.ep and key==self.ep.id:
                    self.ep.row('hand_measurements' if row['kind']=='measurement' else 'events',entry)
                last=seq
                self.acks[key]=seq
            return dict(ok=True,last_sequence=rows[-1]['sequence'])

    def close(self):
        if self.bridge:self.bridge.close()
        for cam in self.cameras.values():cam.close()
        if self.ep:
            if not self.ep.end:self.ep.stop('abandoned','service_shutdown',self.fb)
            for f in self.ep.files.values():f.close()
            if self.demo_archive and self.ep.outcome in ('failure','abandoned'):
                try:self.demo_archive.discard(self.ep.folder)
                except (OSError,ValueError) as exc:
                    line(self.diag,dict(event='demo_archive_error',t=now(),reason=str(exc)))
        self.diag.close()
        self.journal.close()
