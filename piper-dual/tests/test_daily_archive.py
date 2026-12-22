import json
import tempfile
import unittest
from datetime import datetime
from pathlib import Path

from collection.demonstration_archive import TZ
from collection.timeline import read, write
from dual.demonstration_archive import DualDemonstrations
from dual.profile import SIDES


class DailyArchiveTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.archive = DualDemonstrations(self.base/'dual', self.base/'Trash')

    def episode(self, session_id, episode_id, start, outcome='success', complete=True):
        ep = self.archive.root/session_id/episode_id
        (ep/'device').mkdir(parents=True)
        session = dict(session_id=session_id, task_id='dual_pick', profiles={}, device_log={},
                       clock=dict(host_epoch_s=datetime(2026,12,16,23,59,50,tzinfo=TZ).timestamp(),
                                  host_monotonic_s=100.))
        for i,side in enumerate(SIDES):
            profile = self.base/'runs'/session_id/side
            (profile/'device').mkdir(parents=True,exist_ok=True)
            for name in ('control.json', 'station.json'):
                write(profile/name,dict(side=side))
            can = profile/'device/can.jsonl'
            can.write_text(''.join(json.dumps([t,673+i,'00',0])+'\n' for t in range(100,120)))
            session['profiles'][side] = str(profile)
            session['device_log'][side] = str(can)
        write(ep.parent/'session.json',session)
        write(ep/'device/streams.json',dict(session_manifest='../../session.json'))
        manifest = dict(task_id='dual_pick',session_id=session_id,episode_id=episode_id,
                        record_start_s=start,cutoff_s=start+1,complete=complete,outcome=outcome)
        write(ep/'episode.json',manifest)
        return ep,manifest

    def test_daily_numbers_and_per_arm_can_and_profiles(self):
        results = [self.archive.save(*self.episode(s,e,t)) for s,e,t in
                   [('run1','a',101),('run1','b',104),('run2','c',107),('run2','d',110)]]
        self.assertEqual([r['demo_number'] for r in results],[0,1,2,0])
        day = self.archive.root/'20261216_success'
        self.assertEqual(read(day/'index.json')['mode'],'dual')
        self.assertEqual(read(day/'index.json')['count'],3)
        self.assertEqual(Path(results[3]['recording_directory']).parent.name,'20261217_success')
        streams = day/'0/device/streams.json'
        session_file = (streams.parent/read(streams)['session_manifest']).resolve()
        session = read(session_file)
        for i,side in enumerate(SIDES):
            directory = session_file.parent/session['profiles'][side]
            self.assertEqual(read(directory/'station.json')['side'],side)
            self.assertEqual(read(directory/'control.json')['side'],side)
            log = session_file.parent/session['device_log'][side]
            self.assertIn(day.resolve(),log.resolve().parents)
            rows = [json.loads(line) for line in log.read_text().splitlines()]
            self.assertEqual([r[:2] for r in rows],[[t,673+i] for t in (101,102,104,105)])

    def test_missing_can_is_retryable_and_unsuccessful_demos_do_not_consume_numbers(self):
        for outcome in ('failure','abandoned','success'):
            source,manifest = self.episode('run1',outcome,101,outcome,outcome!='success')
            result = self.archive.save(source,manifest)
            self.assertEqual(result['archive_status'],'discarded')
            self.assertTrue(Path(result['recording_directory']).is_dir())
        source,manifest = self.episode('run1','complete',105)
        right = self.base/'runs/run1/right/device/can.jsonl'
        right.write_text('')
        with self.assertRaisesRegex(ValueError,'CAN'):
            self.archive.save(source,manifest)
        self.assertTrue((source/'episode.json').is_file())
        right.write_text('[105,674,"00",0]\n')
        result = self.archive.save(source,manifest)
        self.assertEqual(result['demo_number'],0)
        dest = Path(result['recording_directory'])
        self.assertEqual(len((dest.parent/'sessions/run1/left/device/can.jsonl').read_text().splitlines()),2)
