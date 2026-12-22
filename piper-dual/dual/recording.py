"""Engineering demonstrations using the original single-arm Episode writer."""
import logging
import threading
import time
from pathlib import Path

from collection.recorder import Episode
from collection.timeline import ROOT, now, read, write
from collection.recording_gate import StartPose
from collection.settings import normalize
from .demonstration_archive import DualDemonstrations


class Demonstrations:
    def __init__(self, mode, profiles, run):
        self.lock=threading.RLock()
        self.operations=threading.Lock()
        self.mode=mode
        self.station=read(ROOT/'config/station.json')
        cfg=self.station.get('demonstration',{})
        self.enabled=bool(cfg.get('enabled')) or mode=='mock'
        base=Path(cfg.get('root',str(ROOT/'demonstration'))) if mode!='mock' else run/'demonstration'
        self.root=base/'dual'/run.name
        self.archive=(DualDemonstrations(base/'dual',Path.home()/'.local/share/Trash')
                      if self.enabled and mode=='live' else None)
        self.can_offsets={}
        self.ep=None
        self.owner=None
        self.ack=0
        self.feedback={}
        self.start_poses={}
        for side,profile in profiles.items():
            safety=normalize(profile[1])
            if mode=='mock':safety.update(safety['mock'])
            self.start_poses[side]=StartPose(safety['start_tolerance'],safety)
        self.run=run
        self.profiles=profiles
        self.batch_max=profiles['left'][1]['transport']['journal_batch_max']

    def frame(self, name, index, stamp, image):
        with self.lock:
            if self.ep:
                try:
                    self.ep.frame(name,index,stamp,image)
                except Exception as exc:
                    reason=name+' 录像写入失败: '+str(exc)
                    if reason not in self.ep.errors:self.ep.errors.append(reason)

    def observe(self, side, event):
        with self.lock:
            if event['kind']=='feedback' and event.get('feedback'):
                feedback=event['feedback']
                self.feedback[side]=feedback
                pose=self.start_poses[side]
                if all(feedback.get(key) is not None for key in ('source_s','joint_rad','xyz_m','rpy_rad','width_m')):
                    pose.observe(feedback)
                else:
                    pose.samples.clear()
            if not self.ep or self.ep.end is not None or event['t']<self.ep.start:return
            row=dict(event,side=side,received_s=now())
            name='robot_state' if event['kind']=='feedback' else 'commands' if event['kind']=='command' else 'events'
            self.ep.row(name,row)
            if event['kind']=='feedback':
                fb=event['feedback']
                if not fb.get('valid') or fb.get('fault') or not 0<=event['t']-fb['source_s']<=self.start_poses[side].safety['max_feedback_age_s']:
                    reason=side+' 无效机器人反馈'
                    if reason not in self.ep.errors:self.ep.errors.append(reason)
                initial=self.ep.metadata.get('raw_drop_start',{}).get(side,0)
                if fb.get('device',{}).get('can_rx_drops',0)>initial:
                    reason=side+' CAN接收溢出'
                    if reason not in self.ep.errors:self.ep.errors.append(reason)
            if event['kind']=='bridge_offline':self.ep.errors.append(side+' 控制进程中断')

    def action(self, request, owner, result=None, error=None):
        with self.lock:
            if self.ep and self.ep.end is None:
                clean={k:v for k,v in request.items() if k!='token'}
                self.ep.row('actions',dict(t=now(),request=clean,client_id=owner,
                    measurement_id=request.get('measurement_id'),result=result,error=error))

    def status(self, cameras):
        with self.lock:
            checks={s:p.check(now(),teaching=True) for s,p in self.start_poses.items()}
            ready=self.enabled and all(c.healthy() for c in cameras.values()) and len(cameras)==3 and all(c['ready'] for c in checks.values())
            if self.ep and self.ep.end is None:
                for name,camera in cameras.items():
                    reason=name+' 场景相机缺流'
                    if not camera.healthy() and reason not in self.ep.errors:self.ep.errors.append(reason)
            return dict(recording_allowed=self.enabled,engineering_recording=True,
                recording_ready=dict(ready=ready,checks=checks),
                episode=self.ep.id if self.ep else None,
                phase=('cutoff' if self.ep.end is not None else 'recording') if self.ep else 'idle',
                recording_directory=str(self.ep.folder if self.ep else (
                    self.archive.daily_folder() if self.archive else self.root)),
                recording_counts=dict(self.ep.counts) if self.ep else {})

    def require_owner(self, owner, episode):
        if not self.ep or owner!=self.owner or episode!=self.ep.id:
            raise ValueError('示范编号或录制页面不匹配')

    def start(self, owner, body, cameras):
        with self.lock:
            if self.ep:raise ValueError('上一条示范尚未保存')
            if not self.status(cameras)['recording_ready']['ready']:
                raise ValueError('需要三路相机在线、两臂反馈有效且停稳')
            if body.get('bound') is not True or not body.get('hand_camera'):
                raise ValueError('请先开启人手摄像头并完成双手绑定')
            self.root.mkdir(parents=True,exist_ok=True)
            if not (self.root/'session.json').exists():
                write(self.root/'session.json',dict(session_id=self.run.name,mode=self.mode,engineering=True,task_id='dual_pick',
                    station=self.station,profiles={s:str(self.run/s) for s in self.profiles},
                    device_log={s:str(self.run/s/'device/can.jsonl') for s in self.profiles},
                    clock=dict(host_epoch_s=time.time(),host_monotonic_s=now()),arm_order=list(self.profiles)))
            if self.archive:
                self.can_offsets={s:(self.run/s/'device/can.jsonl').stat().st_size for s in self.profiles}
            initial=dict(actual=dict(arms=self.feedback),hand_camera=body['hand_camera'],
                hand_parameters=body.get('hand_parameters'),clock_sync=body.get('clock_sync'),
                object_placement=body.get('placement',''),engineering=True)
            self.ep=Episode(self.root,self.station,initial,list(cameras),metadata=dict(
                task_id='dual_pick',arm_order=list(self.profiles),engineering=True,training_approved=False,
                raw_drop_start={s:f.get('device',{}).get('can_rx_drops',0) for s,f in self.feedback.items()}))
            self.owner,self.ack=owner,0
            for side,fb in self.feedback.items():self.ep.row('robot_state',dict(side=side,feedback=fb,t=self.ep.start))
            self.ep.row('events',dict(event='start',t=self.ep.start))
            return dict(ok=True,episode=self.ep.id)

    def measurements(self, owner, body):
        with self.lock:
            self.require_owner(owner,body.get('client_id'))
            if self.ep.saving:raise ValueError('示范正在保存')
            rows=body['rows']
            if not isinstance(rows,list) or not 1<=len(rows)<=self.batch_max:raise ValueError('无效日志批次')
            for row in rows:
                seq=row['sequence']
                if seq<=self.ack:continue
                if seq!=self.ack+1:raise ValueError('人手日志序号不连续')
                self.ep.row('hand_measurements' if row['kind']=='measurement' else 'events',
                            dict(row,received_s=now(),client_id=body['client_id']))
                self.ack=seq
            return dict(ok=True,last_sequence=rows[-1]['sequence'])

    def hand_chunk(self,owner,episode,index,ext,body):
        with self.lock:
            self.require_owner(owner,episode)
            if self.ep.saving:raise ValueError('示范正在保存')
            self.ep.hand_chunk(index,ext,body)
            return dict(ok=True)

    def mark(self,owner,body):
        with self.lock:
            self.require_owner(owner,body.get('episode'))
            self.ep.stop(body['outcome'],str(body.get('reason','')),dict(arms=self.feedback))
            return dict(ok=True)

    def save(self,owner,body):
        with self.lock:
            self.require_owner(owner,body.get('episode'))
            ep=self.ep
            if ep.end is None:raise ValueError('先标记本条结束')
            boundary=body.get('boundary') or {}
            measured=ep.counts.get('hand_measurements',0)
            if boundary.get('client_id')!=ep.id or boundary.get('last_sequence')!=self.ack or boundary.get('completed')!=measured or boundary.get('written')!=measured:
                if not body.get('allow_incomplete'):raise ValueError('人手日志边界未确认')
                if '人手日志边界未确认' not in ep.errors:ep.errors.append('人手日志边界未确认')
            ep.saving=True
        try:
            result=ep.finish(boundary,body.get('hand_video'),body.get('allow_incomplete') is True)
            if self.archive:
                try:
                    result=self.archive.save(ep.folder,result,self.can_offsets)
                except OSError as exc:
                    raise ValueError('示范归档失败，可重试保存：'+str(exc)) from exc
            with self.lock:self.ep=None;self.owner=None
            return result
        finally:ep.saving=False

    def close(self):
        with self.lock:
            if self.ep:
                if self.ep.end is None:self.ep.stop('abandoned','service_shutdown',dict(arms=self.feedback))
                for f in self.ep.files.values():f.close()
                if self.archive and self.ep.outcome in ('failure','abandoned'):
                    try:
                        self.archive.discard(self.ep.folder)
                    except (OSError,ValueError):
                        logging.exception('示范未移入回收站，保留在 %s',self.ep.folder)
