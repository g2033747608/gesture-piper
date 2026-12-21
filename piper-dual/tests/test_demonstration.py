import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import numpy as np
from collection.timeline import ROOT,now
from dual.controller import Pair
from dual.profile import build,read
from dual.web import application


class DemonstrationTests(unittest.TestCase):
    def test_three_videos_both_arms_hand_journal_and_owner_boundary(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg=read(ROOT/'config/dual.json')
            pair=Pair('mock',build(cfg,'mock'),Path(tmp))
            try:
                web=application(pair,cfg).test_client()
                nonce=web.get('/api/config').get_json()['nonce']
                headers={'Origin':'http://localhost','X-Piper-Session':nonce,'X-Piper-Client':'tester'}
                deadline=now()+5
                while now()<deadline and not pair.status()['recording_ready']['ready']:time.sleep(.03)
                self.assertTrue(pair.status()['recording_ready']['ready'],pair.status())
                def post(op,body,code=200):
                    response=web.post('/api/'+op,json=body,headers=headers)
                    self.assertEqual(response.status_code,code,response.get_data(as_text=True))
                    return response.get_json()
                with patch.object(pair,'queue',wraps=pair.queue) as queue:
                    eid=post('start',{'bound':True,'hand_camera':{'width':640}})['episode']
                    queue.assert_not_called()
                batch={'client_id':eid,'rows':[{'sequence':1,'kind':'measurement',
                    'measurement':{'measurement_id':'test:1','hands':[{'gesture':'Open_Palm','gesture_id':2}]},
                    'control':{'sides':{'left':{'delta':[0,0,0]},'right':{'delta':[0,0,0]}}}}]}
                post('measurements',batch);post('measurements',batch)
                foreign=dict(headers,**{'X-Piper-Client':'other'})
                self.assertEqual(web.post('/api/measurements',json=batch,headers=foreign).status_code,409)
                pair.recording.action({'measurement_id':'test:1','arms':{'left':{'mode':'HOLD'},'right':{'mode':'HOLD'}}},'tester',result={'accepted':True})
                time.sleep(.25)
                post('home',{'side':'both','generation':pair.epoch},409)
                post('mark',{'episode':eid,'outcome':'abandoned','reason':'scripted_test'})
                path=Path(tmp)/'hand.mp4'
                writer=cv2.VideoWriter(str(path),cv2.VideoWriter_fourcc(*'mp4v'),30,(64,48))
                for _ in range(6):writer.write(np.zeros((48,64,3),np.uint8))
                writer.release()
                response=web.post('/api/hand?episode='+eid+'&index=0&ext=mp4',data=path.read_bytes(),headers=headers)
                self.assertEqual(response.status_code,200)
                body={'episode':eid,'boundary':{'client_id':eid,'last_sequence':1,'completed':1,'written':1,'dropped':0},'hand_video':{'chunks':1}}
                post('save',dict(body,boundary={}),409)
                result=post('save',body)
                self.assertTrue(result['complete']);self.assertTrue(result['engineering'])
                self.assertFalse(result['training_approved']);self.assertEqual(result['task_id'],'dual_pick')
                folder=pair.recording.root/eid
                self.assertEqual(result['counts']['hand_measurements'],1)
                rows=[json.loads(s) for s in (folder/'robot_state.jsonl').read_text().splitlines()]
                self.assertEqual({r['side'] for r in rows},{'left','right'})
                for cam in ('scene','left','right'):
                    cap=cv2.VideoCapture(str(folder/'videos'/(cam+'.mp4')))
                    self.assertTrue(cap.read()[0]);cap.release()
            finally:pair.close()
