"""Publish completed single-arm demonstrations in numbered, daily folders."""
import datetime as dt
import os
from pathlib import Path
import shutil
import tempfile
from urllib.parse import quote

from .timeline import read,write


TZ = dt.timezone(dt.timedelta(hours=8), 'Asia/Shanghai')
RECORD_BYTES = 512  # Longer than a complete raw CAN JSONL record.


class SingleDemonstrations:
    task_id='single_pick'
    archive_mode='single'

    def __init__(self, root, trash):
        self.root=root
        self.trash=trash

    def daily_folder(self, recorded=None):
        recorded=recorded if recorded is not None else dt.datetime.now(TZ)
        return self.root/(recorded.strftime('%Y%m%d')+'_success')

    @staticmethod
    def recorded_at(session, manifest):
        clock=session['clock']
        seconds=clock['host_epoch_s']+manifest['record_start_s']-clock['host_monotonic_s']
        return dt.datetime.fromtimestamp(seconds,TZ)

    def save(self, source, manifest, can_offset=0):
        if manifest['outcome']=='success' and manifest['complete']:
            return self.publish(source,manifest,can_offset)
        destination=self.discard(source)
        return dict(manifest,archive_status='discarded',recording_directory=str(destination))

    def discard(self, source):
        """Use the desktop Trash format so the original path can be restored."""
        files=self.trash/'files'
        info=self.trash/'info'
        files.mkdir(mode=0o700,parents=True,exist_ok=True)
        info.mkdir(mode=0o700,parents=True,exist_ok=True)
        name='piper-'+self.archive_mode+'-'+source.parent.name+'-'+source.name
        target=files/name
        entry=info/(name+'.trashinfo')
        if target.exists():
            if not source.exists() and entry.is_file():
                return target
            raise ValueError('回收站已有同名示范，原始数据仍在 '+str(source))
        restore='Path='+quote(str(source.resolve()),safe='/')
        try:
            with entry.open('x',encoding='utf8') as stamp:
                stamp.write('[Trash Info]\n'+restore
                            +'\nDeletionDate='+dt.datetime.now(TZ).strftime('%Y-%m-%dT%H:%M:%S')+'\n')
        except FileExistsError:
            if restore not in entry.read_text(encoding='utf8').splitlines():
                raise
        try:
            source.rename(target)
        except OSError:
            entry.unlink()
            raise
        return target

    def publish(self, source, manifest, can_offset=0):
        import fcntl
        if (manifest['task_id']!=self.task_id or manifest['outcome']!='success'
                or not manifest['complete'] or manifest['session_id']!=source.parent.name):
            raise ValueError('只有当前任务完整的成功示范可以编号')
        session_source=source.parent/'session.json'
        session=read(session_source)
        recorded=self.recorded_at(session,manifest)
        daily=self.daily_folder(recorded)
        daily.mkdir(parents=True,exist_ok=True)
        with (self.root/'.success.lock').open('a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            index=self._index(daily)
            for entry in index:
                if entry['episode_id']==manifest['episode_id']:
                    self._write_index(daily,index,recorded)
                    return self._published(daily/entry['directory'],source)
            if index and recorded.isoformat()<index[-1]['recorded_at']:
                raise ValueError('本条录制时间早于已编号示范，原始数据仍在 '+str(source))
            number=len(index)
            destination=daily/str(number)
            relative='../sessions/'+session_source.parent.name+'/session.json'
            with tempfile.TemporaryDirectory(prefix='.saving-',dir=str(daily)) as staging:
                staged=Path(staging)/'episode'
                shutil.copytree(str(source),str(staged),copy_function=os.link)
                write(staged/'episode.json',dict(manifest,session_manifest=relative,raw_can=relative+'#device_log'))
                streams=staged/'device/streams.json'
                write(streams,dict(read(streams),session_manifest='../'+relative))
                session_destination=daily/'sessions'/session_source.parent.name/'session.json'
                self._save_session(session_source,session_destination,session,manifest,can_offset)
                staged.rename(destination)
                try:
                    index.append(self._entry(number,manifest,recorded))
                    self._write_index(daily,index,recorded)
                except Exception:
                    destination.rename(staged)
                    raise
            return self._published(destination,source)

    def _save_session(self,source,destination,session,manifest,can_offset):
        destination.parent.mkdir(parents=True,exist_ok=True)
        if not destination.exists():
            write(destination,session)
        if session.get('device_log'):
            self._append_can(source.parent/session['device_log'],
                             destination.parent/session['device_log'],
                             manifest['record_start_s'],manifest['cutoff_s'],can_offset)

    @staticmethod
    def _published(destination, source):
        manifest=read(destination/'episode.json')
        # Retire the source atomically before cleaning up its redundant links.
        if source.exists():
            retired=source.with_name('.'+source.name+'.published')
            source.rename(retired)
            shutil.rmtree(retired,ignore_errors=True)
        return dict(manifest,archive_status='success',demo_number=int(destination.name),
                    recording_directory=str(destination))

    @staticmethod
    def _entry(number,manifest,recorded):
        return dict(number=number,directory=str(number),recorded_at=recorded.isoformat(),
                    source_session=manifest['session_id'],episode_id=manifest['episode_id'])

    def _index(self,daily):
        # Numbered directories are authoritative if the process exited during index publication.
        numbered=sorted((p for p in daily.iterdir() if p.name.isdecimal()),key=lambda p:int(p.name))
        index=[]
        for number,path in enumerate(numbered):
            if path.name!=str(number):
                raise ValueError('成功示范编号有缺口：'+str(daily))
            manifest=read(path/'episode.json')
            if manifest['outcome']!='success' or not manifest['complete']:
                raise ValueError('已编号示范缺少成功或完整标记：'+str(path))
            session=read(path/manifest['session_manifest'])
            index.append(self._entry(number,manifest,self.recorded_at(session,manifest)))
        return index

    def _write_index(self,daily,index,recorded):
        write(daily/'index.json',dict(date=recorded.date().isoformat(),timezone='Asia/Shanghai',mode=self.archive_mode,
                                      count=len(index),episodes=index))

    @staticmethod
    def _append_can(source,destination,start,end,offset):
        destination.parent.mkdir(parents=True,exist_ok=True)
        temporary=destination.with_suffix('.partial')
        last=-1.
        try:
            with temporary.open('wb') as output:
                if destination.exists():
                    with destination.open('rb') as previous:
                        shutil.copyfileobj(previous,output)
                        previous.seek(max(0,previous.tell()-RECORD_BYTES))
                        lines=previous.readlines()
                        if lines:
                            last=float(lines[-1].split(b',',1)[0][1:])
                observed=False
                with source.open('rb') as original:
                    if offset>RECORD_BYTES:
                        original.seek(offset-RECORD_BYTES)
                        original.readline()
                    for row in original:
                        if not row.endswith(b'\n'):
                            break
                        stamp=float(row.split(b',',1)[0][1:])
                        if stamp<start:
                            continue
                        if stamp>end:
                            break
                        observed=True
                        if stamp>last:
                            output.write(row)
                if not observed:
                    raise ValueError('本条缺少 CAN 数据，原始示范仍可重试保存')
            temporary.replace(destination)
        finally:
            if temporary.exists():
                temporary.unlink()
