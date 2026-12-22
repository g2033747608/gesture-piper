"""The same daily success archive, with independent CAN data for both arms."""
from pathlib import Path

from collection.demonstration_archive import SingleDemonstrations
from collection.timeline import read,write
from .profile import SIDES


class DualDemonstrations(SingleDemonstrations):
    task_id='dual_pick'
    archive_mode='dual'

    def _save_session(self,source,destination,session,manifest,can_offset):
        offsets=can_offset if isinstance(can_offset,dict) else {}
        destination.parent.mkdir(parents=True,exist_ok=True)
        profiles={}
        device_logs={}
        for side in SIDES:
            original=Path(session['profiles'][side])
            profile=destination.parent/side
            profile.mkdir(exist_ok=True)
            for name in ('station.json','control.json'):
                if not (profile/name).exists():
                    write(profile/name,read(original/name))
            relative=side+'/device/can.jsonl'
            self._append_can(Path(session['device_log'][side]),destination.parent/relative,
                             manifest['record_start_s'],manifest['cutoff_s'],offsets.get(side,0))
            profiles[side]=side
            device_logs[side]=relative
        if not destination.exists():
            write(destination,dict(session,profiles=profiles,device_log=device_logs))
