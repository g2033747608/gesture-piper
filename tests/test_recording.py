import json
import sys
import tempfile
import time
import unittest
from pathlib import Path
import av  # Load the decoder before starting the realtime mock bridge.
import cv2
import numpy as np
import pyarrow.parquet as pq
from collection.service import Station,application
from collection.timeline import ROOT,now

class CaptureTests(unittest.TestCase):
    def setUp(self):
        tmp=ROOT/'.local/checks/tests'
        tmp.mkdir(exist_ok=True,parents=True)
        self.tmp=tempfile.TemporaryDirectory(dir=tmp)
        self.st=Station('mock','scripted_test',sys.executable,teach=True,base=self.tmp.name)
        self.web=application(self.st).test_client()
        self.h={'X-Piper-Session':self.st.token,'X-Piper-Client':'test'}
        self.post('claim',{})
        until=time.monotonic()+5
        while time.monotonic()<until:
            # Match Station.status/op: the feedback thread updates this deque.
            with self.st.lock:
                if self.st.pose.check(now(),True)['ready']:break
            time.sleep(.025)
        self.post('teach',{})

    def tearDown(self):
        self.st.close()
        self.tmp.cleanup()

    def post(self,url,body,status=200):
        r=self.web.post('/api/'+url,json=body,headers=self.h)
        self.assertEqual(r.status_code,status,r.get_data(as_text=True))
        return r.get_json()

    def test_feedback_loss_and_no_automatic_resume(self):
        lease=self.post('arm',{'bound':True})['lease']
        time.sleep(.4)
        self.assertFalse(self.st.armed)
        self.post('control',{'lease':lease},409)
        self.post('teach',{},409)

    def test_engineering_demo_retains_uncommissioned_flag_and_three_camera_data(self):
        self.st.engineering_recording=True
        self.st.safety['commissioned']=False
        self.st.pose.target=None
        eid=self.post('start',{'bound':True,'hand_camera':{'width':640}})['episode']
        self.assertFalse(self.st.armed)
        self.assertFalse(self.st.safety['commissioned'])
        self.assertEqual(set(self.st.cameras),{'policy_rgb','left_wrist','right_wrist'})
        row=dict(sequence=1,kind='measurement',measurement={'measurement_id':'demo:1',
            'hands':[{'gesture':'Open_Palm','gesture_id':2}]},control={'delta':[0,0,0],'wrist_filter':'none'})
        self.post('measurements',dict(client_id=eid,rows=[row]))
        time.sleep(.2)
        self.post('mark',dict(episode=eid,outcome='abandoned',reason='scripted_test'))
        saved=self.post('save',dict(episode=eid,boundary=dict(client_id=eid,last_sequence=1,
            completed=1,written=1,dropped=0),allow_incomplete=True))
        self.assertTrue(saved['engineering']);self.assertFalse(saved['start_pose_verified'])
        self.assertFalse(saved['complete'])
        for name in self.st.cameras:self.assertTrue((self.st.root/eid/'videos'/(name+'.mp4')).is_file())
        stored=json.loads((self.st.root/eid/'hand_measurements.jsonl').read_text())
        self.assertEqual(stored['measurement']['hands'][0]['gesture_id'],2)

    def test_onsite_scene_camera_failure_blocks_recording_not_control(self):
        from test_target_following import POLICY
        self.st.safety['control_policy']=dict(POLICY)
        for camera in self.st.cameras.values():camera.healthy=lambda:False
        lease=self.post('arm',{'bound':True})['lease']
        result=self.post('control',dict(lease=lease,sequence=1,measurement_id='zero',
                         mode='XY_HOLD',delta=[0,0,0],capture_s=now()))
        self.assertTrue(result['ok'])
        self.post('pause',{})
        self.post('start',{'bound':True,'hand_camera':{'width':640}},409)

    def test_control_timing_and_merged_provenance_are_recorded_without_changing_freshness(self):
        lease=self.post('arm',{'bound':True})['lease']
        time.sleep(.02)  # Use a nonzero control interval on Windows as on camera input.
        trace={'version':1,'measurement_ids':['m1','m2'],'send_browser_ms':1050,
               'source_frames':[{'measurement_id':'m1'},{'measurement_id':'m2'}]}
        cmd=dict(lease=lease,sequence=1,measurement_id='m1',mode='XY_HOLD',
                 delta=[.0001,0,0],capture_s=now()-.01,transport=trace)
        result=self.post('control',cmd)
        self.assertTrue(result['ok'])
        timing=result['timing']
        self.assertLessEqual(timing['http_received_s'],timing['service_received_s'])
        self.assertLessEqual(timing['service_received_s'],timing['bridge_handling_s'])
        self.assertTrue(result['scheduled']);self.assertFalse(result['sent'])
        self.assertIsNone(timing['dispatch_started_s'])
        self.assertIsNone(timing['dispatch_returned_s'])
        self.assertGreaterEqual(timing['input_age_at_service_ms'],9.99)
        self.assertLessEqual(timing['bridge_result_s'],timing['service_response_s'])
        until=now()+.5
        while self.st.last_command is None and now()<until:time.sleep(.005)
        self.assertIsNotNone(self.st.last_command)
        rows=[json.loads(x) for x in (self.st.logs/'events.jsonl').read_text(encoding='utf-8').splitlines()]
        event=next(r for r in rows if r.get('event')=='control')
        self.assertEqual(event['transport']['measurement_ids'],['m1','m2'])
        self.assertEqual(event['timing'],timing)
        self.assertEqual(event['dispatch_reason'],'goal_updated')
        self.assertEqual(event['feedback_before'],result['feedback_before'])
        dispatch=next(r for r in rows if r.get('kind')=='command')
        self.assertEqual(dispatch['measurement_id'],'m1')
        self.assertEqual(dispatch['source_sequence'],1)
        self.assertTrue(dispatch['sent'])
        self.assertLessEqual(timing['bridge_handling_s'],dispatch['dispatch_started_s'])
        self.assertLessEqual(dispatch['dispatch_started_s'],dispatch['dispatch_returned_s'])
        # Client-reported timings cannot make an expired physical input fresh.
        stale=self.post('control',dict(cmd,sequence=2,capture_s=now()-1))
        self.assertFalse(stale['ok']);self.assertIn('输入过期',stale['reason'])

    def test_complete_and_incomplete_episodes(self):
        for complete in (True,False):
            eid=self.post('start',{'bound':True,'hand_camera':{'width':640}})['episode']
            self.assertFalse(self.st.armed)
            lease=self.post('arm',{'bound':True})['lease']
            time.sleep(.02)
            result=self.post('control',dict(lease=lease,sequence=1,measurement_id='m',
                    mode='Z_CLOSE',delta=[0,0,0],capture_s=now()-.01))
            self.assertTrue(result['scheduled']);self.assertFalse(result['sent'])
            batch=dict(client_id=eid,rows=[dict(sequence=1,kind='measurement',measurement={'measurement_id':'m'})])
            self.post('measurements',batch)
            self.post('measurements',batch)
            time.sleep(.1)
            self.post('mark',dict(episode=eid,outcome='success' if complete else 'failure'))
            self.assertIsNone(self.st.lease)
            if complete:
                path=Path(self.tmp.name)/'hand.mp4'
                w=cv2.VideoWriter(str(path),cv2.VideoWriter_fourcc(*'mp4v'),30,(64,48))
                for i in range(6):w.write(np.full((48,64,3),i*20,np.uint8))
                w.release()
                r=self.web.post('/api/hand?episode='+eid+'&index=0&ext=mp4',data=path.read_bytes(),headers=self.h)
                self.assertEqual(r.status_code,200)
            data=dict(episode=eid,boundary=dict(client_id=eid,last_sequence=1,completed=1,written=1,dropped=0),
                      hand_video={'chunks':1} if complete else None)
            if not complete:self.post('save',data,409)
            doc=self.post('save',dict(data,allow_incomplete=not complete))
            self.assertEqual(doc['complete'],complete)
            folder=self.st.root/eid
            self.assertEqual(len((folder/'hand_measurements.jsonl').read_text().splitlines()),1)
            actions=pq.read_table(folder/'actions.parquet').to_pylist()
            self.assertEqual(actions[0]['measurement_id'],'m')
            # Input only selects closing; the 50 Hz output owns jaw progression.
            self.assertEqual(json.loads(actions[0]['target'])['width_m'],result['feedback_before']['width_m'])
            commands=pq.read_table(folder/'commands.parquet').to_pylist()
            self.assertGreater(len(commands),2)
            self.assertTrue(all(c['measurement_id']=='m' and c['sent'] for c in commands))
            self.assertLess(json.loads(commands[0]['target'])['width_m'],.06)
            self.assertGreater(len(pq.read_table(folder/'robot_state.parquet')),2)
            self.assertGreater(len(pq.read_table(folder/'frame_index.parquet')),1)
            if complete:self.assertEqual(len(pq.read_table(folder/'hand_frame_index.parquet')),6)
            self.assertTrue((folder/'initial_rgb.jpg').is_file())
            time.sleep(.6)
