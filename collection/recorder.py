"""Append-only episode spools. Publish the manifest after verifying each media stream."""
from .settings import settings
import json
from pathlib import Path
import uuid
import cv2
import pyarrow as pa
import pyarrow.parquet as pq
from .timeline import now,read,write

def line(f, row):
    f.write(json.dumps(row,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n')
    f.flush()

class Episode:
    def __init__(self,root,station,initial,streams,metadata=None):
        self.metadata=dict(metadata or {})
        self.id=uuid.uuid4().hex
        self.folder=root/('partial_'+self.id)
        self.folder.mkdir()
        (self.folder/'videos').mkdir()
        (self.folder/'device').mkdir()
        self.start=now()
        self.end=None
        self.outcome=None
        self.reason=''
        self.errors=[]
        self.last_frames={}
        self.counts={}
        self.hand_chunks=0
        self.hand_bytes=0
        self.hand_ext=None
        self.station=station
        self.streams=streams
        self.writers={}
        self.files={}
        self.raw_drop_start=initial.get('actual',{}).get('device',{}).get('can_rx_drops',0)
        self.summary_written=False
        self.saving=False
        write(self.folder/'initial_state.json',dict(initial,record_start_s=self.start))

    def row(self,name,row):
        if name not in self.files:
            self.files[name]=(self.folder/(name+'.jsonl')).open('a',encoding='utf8')
        line(self.files[name],row)
        self.counts[name]=self.counts.get(name,0)+1

    def frame(self,name,n,t,im):
        if self.end is not None or t<self.start:return
        if name not in self.writers:
            path=self.folder/'videos'/(name+'.mp4')
            w=cv2.VideoWriter(str(path),cv2.VideoWriter_fourcc(*'mp4v'),self.station['camera_fps'],(im.shape[1],im.shape[0]))
            if not w.isOpened():raise IOError('无法录制 '+name)
            self.writers[name]=w
        prev=self.last_frames.get(name)
        if prev and t-prev[1]>settings('data_quality')['recording_frame_gap_s'] and name+' 图像中断' not in self.errors:
            self.errors.append(name+' 图像中断')
        self.writers[name].write(im)
        i=prev[2]+1 if prev else 0
        self.row('frame_index',dict(camera=name,frame=i,source_frame=n,receipt_s=t,
                 gap_s=t-prev[1] if prev else None,missing_capture_ids=n-prev[0]-1 if prev else 0))
        self.last_frames[name]=(n,t,i)

    def stop(self,outcome,reason,fb):
        if self.end is not None:raise ValueError('本条已截止')
        if outcome not in ('success','failure','abandoned'):raise ValueError('无效结果')
        self.end=now()
        self.outcome=outcome
        self.reason=reason
        self.row('events',dict(event='operator_mark',t=self.end,outcome=outcome,reason=reason))
        write(self.folder/'final_state.json',dict(cutoff_s=self.end,feedback=fb,outcome=outcome,reason=reason))
        for w in self.writers.values():w.release()

    def hand_chunk(self,index,ext,body):
        if ext not in ('webm','mp4') or self.hand_ext not in (None,ext) or not body:
            raise ValueError('无效人手视频块')
        if index!=self.hand_chunks:raise ValueError('人手视频块序号错误')
        with (self.folder/'videos'/('hand.'+ext)).open('ab') as f:f.write(body)
        self.hand_ext=ext
        self.hand_chunks+=1
        self.hand_bytes+=len(body)

    def finish(self,boundary,hand,allow_incomplete=False):
        if self.folder.name==self.id:
            return read(self.folder/'episode.json')
        if self.end is None:raise ValueError('先标记本条结束')
        problems=list(self.errors)
        for cam in self.streams:
            if cam not in self.last_frames:problems.append('缺少相机 '+cam)
        if not self.counts.get('robot_state'):problems.append('无机器人反馈')
        if not self.counts.get('actions'):problems.append('无控制请求')
        if not self.counts.get('hand_measurements'):problems.append('无人手测量')
        if not boundary or boundary.get('dropped') or boundary.get('error'):
            problems.append('人手日志不完整')
        if not self.hand_bytes or not hand or hand.get('error') or self.hand_chunks!=hand.get('chunks'):
            problems.append('人手录像不完整')
        if self.hand_bytes and hand:
            # Browser video uses variable frame rate; retain original frame PTS.
            import av
            try:
                with av.open(str(self.folder/'videos'/('hand.'+self.hand_ext))) as clip:
                    rows=[{'frame':i,'pts_s':float(fr.time) if fr.time is not None else None}
                          for i,fr in enumerate(clip.decode(video=0))]
                    if not rows:raise ValueError('no decodable frames')
                    pq.write_table(pa.Table.from_pylist(rows),self.folder/'hand_frame_index.parquet')
            except Exception as exc:problems.append('人手视频解码失败 '+str(exc))
        for cam,(_,_,i) in self.last_frames.items():
            cap=cv2.VideoCapture(str(self.folder/'videos'/(cam+'.mp4')))
            try:
                if not cap.isOpened() or not cap.read()[0] or round(cap.get(cv2.CAP_PROP_FRAME_COUNT))!=i+1:
                    problems.append('录像帧数不匹配 '+cam)
            finally:cap.release()
        if problems and not allow_incomplete:raise ValueError('；'.join(problems))
        for f in self.files.values():f.close()
        for name in ('robot_state','frame_index','actions','commands'):
            path=self.folder/(name+'.jsonl')
            if path.exists():
                with path.open(encoding='utf8') as f:
                    rows=[json.loads(s) for s in f]
                # Keep common metric fields typed and variable device/request payloads lossless.
                for row in rows:
                    for k,v in list(row.items()):
                        if isinstance(v,dict):
                            row[k]=json.dumps(v,ensure_ascii=False,allow_nan=False)
                keys=sorted(set().union(*(r.keys() for r in rows)))
                pq.write_table(pa.Table.from_pydict({k:[r.get(k) for r in rows] for k in keys}),self.folder/(name+'.parquet'))
        write(self.folder/'device/streams.json',dict(
            session_manifest='../../session.json',robot_snapshots='../robot_state.parquet',
            input_goals='../actions.parquet',motion_commands='../commands.parquet',
            raw_can_interval_monotonic_s=[self.start,self.end],raw_can_source='session_manifest.device_log'))
        doc=dict(episode_id=self.id,session_id=self.folder.parent.name,task_id='single_pick',
                 outcome=self.outcome,reason=self.reason,record_start_s=self.start,cutoff_s=self.end,
                 saved_s=now(),counts=self.counts,hand_video=hand,hand_boundary=boundary,
                 streams=self.streams,issues=problems,complete=not problems,
                 session_manifest='../session.json',raw_can='../session.json#device_log')
        doc.update(self.metadata)
        write(self.folder/'episode.json',doc)
        dest=self.folder.with_name(self.id)
        self.folder.rename(dest)
        self.folder=dest
        return doc
