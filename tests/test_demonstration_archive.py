from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from collection.demonstration_archive import SingleDemonstrations,TZ
from collection.timeline import read,write


class SingleDemonstrationTests(TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root=Path(tmp.name)
        self.archive=SingleDemonstrations(root/'single',root/'Trash')
        self.epoch=datetime(2026,12,16,23,59,50,tzinfo=TZ).timestamp()

    def episode(self, session, id, start, outcome='success', complete=True):
        folder=self.archive.root/session/id
        (folder/'device').mkdir(parents=True)
        (folder.parent/'device').mkdir(exist_ok=True)
        write(folder.parent/'session.json',{'session_id':session,'clock':{
            'host_epoch_s':self.epoch,'host_monotonic_s':100.},'device_log':'device/can.jsonl'})
        (folder.parent/'device/can.jsonl').write_text(
            ''.join(f'[{tick},673,"0000000000000000",0]\n' for tick in range(100,120)))
        manifest=dict(task_id='single_pick',episode_id=id,session_id=session,
                      outcome=outcome,complete=complete,record_start_s=start,cutoff_s=start+1)
        write(folder/'episode.json',manifest)
        write(folder/'device/streams.json',{'session_manifest':'../../session.json'})
        (folder/'trajectory.jsonl').write_text('raw data\n')
        return folder,manifest

    def test_complete_successes_append_by_day_and_resolve_session_data(self):
        first=self.archive.save(*self.episode('session_a','episode_a',101))
        second=self.archive.save(*self.episode('session_b','episode_b',105))
        third=self.archive.save(*self.episode('session_b','episode_c',110))
        self.assertEqual([first['demo_number'],second['demo_number'],third['demo_number']],[0,1,0])
        first_dir=Path(first['recording_directory'])
        self.assertEqual(first_dir.parent.name,'20261216_success')
        self.assertEqual(Path(third['recording_directory']).parent.name,'20261217_success')
        self.assertEqual(read(first_dir.parent/'index.json')['count'],2)
        session=(first_dir/first['session_manifest']).resolve()
        can_log=session.parent/read(session)['device_log']
        self.assertEqual([x.split(',')[0] for x in can_log.read_text().splitlines()],['[101','[102'])
        self.assertEqual((first_dir/'trajectory.jsonl').read_text(),'raw data\n')
        self.assertFalse((self.archive.root/'session_a/episode_a').exists())

    def test_failed_abandoned_or_incomplete_does_not_consume_a_number(self):
        for id,(outcome,complete) in enumerate([('failure',True),('abandoned',False),('success',False)]):
            folder,manifest=self.episode('session_a',str(id),101,outcome,complete)
            result=self.archive.save(folder,manifest)
            target=Path(result['recording_directory'])
            self.assertEqual(result['archive_status'],'discarded')
            self.assertFalse(folder.exists())
            self.assertTrue(target.is_dir())
            entry=target.parent.parent/'info'/(target.name+'.trashinfo')
            self.assertIn(str(folder),entry.read_text())
        self.assertEqual(self.archive.save(*self.episode('session_a','good',105))['demo_number'],0)

    def test_index_write_failure_can_retry_without_duplicate_can_frames(self):
        source,manifest=self.episode('session_a','episode_a',101)
        with patch.object(self.archive,'_write_index',side_effect=OSError('disk error')):
            with self.assertRaises(OSError):
                self.archive.save(source,manifest)
        self.assertTrue(source.is_dir())
        result=self.archive.save(source,manifest)
        self.assertEqual(result['demo_number'],0)
        day=Path(result['recording_directory']).parent
        self.assertEqual(len((day/'sessions/session_a/device/can.jsonl').read_text().splitlines()),2)
