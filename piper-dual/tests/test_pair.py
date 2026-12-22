import copy
import json
import math
import tempfile
import time
import unittest
from pathlib import Path

from collection.settings import apply_trial, normalize
from collection.timeline import ROOT, now
from dual.controller import Pair
from dual.profile import SIDES, build, read
from dual.web import application


def manifest():
    return read(ROOT/'config/dual.json')


def example():
    config = dict(separate_work_zones_confirmed=True, arms={})
    for i, s in enumerate(SIDES):
        config['arms'][s]=dict(hand_label=s,axis_map=[1,2,3],camera_id=None,
            can='can'+str(i), adapter_serial='example'+str(i),
            home_deg=[i,55,-32,0,25,0], workspace_min_m=[.1,-.2,.11], workspace_max_m=[.5,.2,.6],
            table_z_m=0, tool_drop_below_flange_m=.08, table_clearance_m=.02)
    return config


class Profiles(unittest.TestCase):
    def test_same_single_and_dual_parameters_before_hardware_overrides(self):
        template=read(ROOT/'config/control.json')
        single=ROOT.parent/'config/control.json'
        if (ROOT.parent/'collection/service.py').exists():
            self.assertEqual(template,read(single))
        for mode in ('mock','live'):
            for _,profile in build(example(),mode).values():
                for section in ('gesture','transport','gripper','joints','stop','recording','mock'):
                    self.assertEqual(profile[section],template[section],section)
                self.assertEqual(profile['motion'],template['motion'])
                self.assertFalse(profile['startup']['auto_initialize'])


    def test_measured_closed_jaws_can_return_to_open_home(self):
        pair=object.__new__(Pair)
        pair.mode='live'
        pair.home_width=.08
        pair.jaws={s:read(ROOT/'config/control.json')['gripper'] for s in SIDES}
        pair.states={s:dict(width_m=.0023,ctrl_mode=1) for s in SIDES}
        self.assertEqual(pair.home_input_errors(SIDES),[])
        pair.states['left']['width_m']=-.001
        self.assertTrue(pair.home_input_errors(SIDES))
        pair.states['left']['width_m']=.102
        self.assertTrue(pair.home_input_errors(SIDES))
        pair.states['left']['width_m']=.003
        pair.home_width=None
        self.assertTrue(pair.home_input_errors(SIDES))

    def test_installed_manifest_and_generated_profiles(self):
        cfg = manifest()
        if not cfg['separate_work_zones_confirmed']:
            with self.assertRaises(ValueError):
                build(cfg, 'live')
            return
        profiles = build(cfg, 'live')
        for side in SIDES:
            station, doc = profiles[side]
            arm = cfg['arms'][side]
            self.assertEqual(station['can'], arm['can'])
            self.assertEqual(doc['startup']['target_joint_deg'], arm['home_deg'])
            self.assertEqual(doc['startup'].get('home_gripper_width_m'), cfg.get('home_gripper_width_m'))
            self.assertFalse(doc['startup']['auto_initialize'])
            for field,value in doc['workspace'].items():
                self.assertEqual(value, arm.get(field,'bounded') if field=='workspace_mode' else arm[field])

    def test_shared_home_opening(self):
        cfg = example()
        cfg['home_gripper_width_m'] = .08
        for _,doc in build(cfg,'live').values():
            self.assertEqual(doc['startup']['home_gripper_width_m'],.08)
            self.assertEqual(doc['gripper']['gripper_min_m'],.030)
            self.assertEqual(doc['gripper']['gripper_effort_raw'],400)
        cfg['home_gripper_width_m'] = .086
        with self.assertRaisesRegex(ValueError,'指令范围'):
            build(cfg,'live')

    def test_empty_jaw_alignment_limits_step_size_and_honors_cancellation(self):
        from unittest.mock import Mock, patch
        from collection.piper_robot import PiperRobot
        robot = object.__new__(PiperRobot)
        robot.safety = normalize(read(ROOT/'config/control.json'))
        robot.arm = Mock()
        clock = [0.]
        width = [.086]
        torque = [0]
        def sample():
            return dict(valid=True,fault=False,source_s=clock[0],width_m=width[0],enabled=True,
                        joint_rad=list(map(math.radians,robot.safety['startup']['target_joint_deg'])),rpy_rad=[0]*3,xyz_m=[0]*3,
                        device=dict(firmware_matches=True,ctrl_mode=1,mode_feed=1,gripper_enabled=True,
                                    gripper_valid=True,gripper_fault=False,gripper_source_s=clock[0],gripper_effort_raw=torque[0]))
        robot.read = sample
        def advance(period):
            clock[0] += period
        def move(raw,effort,enable,zero):
            value = raw/1e6
            self.assertLessEqual(abs(value-width[0]),.000121)
            width[0] = value
        robot.arm.GripperCtrl.side_effect = move
        with patch('collection.piper_robot.now',side_effect=lambda:clock[0]), patch('collection.piper_robot.time.sleep',side_effect=advance):
            result = robot.align_home_gripper(.08, lambda:True)
            self.assertAlmostEqual(result['width_m'],.08)
            self.assertGreater(clock[0],1.)
            robot.arm.GripperCtrl.reset_mock()
            with self.assertRaises(InterruptedError):
                robot.align_home_gripper(.08, lambda:False)
            robot.arm.GripperCtrl.assert_not_called()

    def test_home_gripper_tracks_position_and_requires_fresh_stable_feedback(self):
        from unittest.mock import Mock, patch
        from collection.piper_robot import PiperRobot
        robot = object.__new__(PiperRobot)
        robot.safety = normalize(read(ROOT/'config/control.json'))
        robot.arm = Mock()
        q = list(map(math.radians,robot.safety['startup']['target_joint_deg']))
        for case in ('tracking','nearly closed','recovers','slow','79.5','79.4','78.9','unstable',
                     'blocked opening','blocked closing','cached','latched','nonfinite'):
            with self.subTest(case=case):
                t = 0.
                width = .086 if case=='blocked closing' else .0718
                if case=='nearly closed':
                    width=.0023
                target = width
                writes = []
                def feedback():
                    effort = (float('nan') if case=='nonfinite' else 0 if case=='blocked closing' else 161)
                    return dict(valid=True,fault=False,enabled=True,source_s=t,width_m=width,
                                joint_rad=q,rpy_rad=[0]*3,xyz_m=[0]*3,
                                device=dict(firmware_matches=True,ctrl_mode=1,mode_feed=1,
                                            gripper_valid=True,gripper_enabled=True,gripper_fault=False,
                                            gripper_source_s=min(t,.08) if case=='cached' else t,
                                            gripper_effort_raw=effort,
                                            gripper_hold_target_m=.04 if case=='latched' else None))
                def sleep(dt):
                    nonlocal t, width
                    t += dt
                    if case=='tracking':
                        width = max(.0718,target-(.0002 if target==.08 else .0012))
                    elif case=='nearly closed':
                        width = target-.00006
                    elif case=='slow':
                        width = min(target, width+.000012)
                    elif case in ('79.5','79.4','78.9'):
                        width = min(target,float(case)/1000)
                    elif case=='unstable':
                        width = (target+(.00025 if int(t*10)%2 else -.00025)) if target==.08 else target
                    elif t < .08 or (case=='recovers' and t >= 2.0):
                        width = target
                def command(raw,effort,enable,zero):
                    nonlocal target
                    writes.append(t)
                    self.assertEqual(effort,300)
                    target = raw/1e6
                robot.read = feedback
                robot.arm.GripperCtrl.side_effect = command
                with patch('collection.piper_robot.now',side_effect=lambda:t), patch('collection.piper_robot.time.sleep',side_effect=sleep):
                    if case in ('tracking','nearly closed','recovers','slow','79.5','79.4'):
                        fb = robot.align_home_gripper(.08,lambda:True)
                        self.assertEqual(target,.08)
                        self.assertLessEqual(abs(round(fb['width_m']*1e6)-80000),1000)
                        if case=='recovers':
                            self.assertFalse(any(.60 < tick < 2.0 for tick in writes))
                        if case=='slow':
                            self.assertGreater(t,6.)
                    elif case=='cached':
                        with self.assertRaisesRegex(ValueError,'过期'):
                            robot.align_home_gripper(.08,lambda:True)
                        self.assertLessEqual(writes[-1],.08)
                    elif case in ('blocked opening','blocked closing','78.9','unstable'):
                        with self.assertRaisesRegex(TimeoutError,r'6 秒未确认到位.*mm.*80 mm'):
                            robot.align_home_gripper(.08,lambda:True)
                        if case.startswith('blocked'):
                            self.assertGreaterEqual(t,6.)
                            self.assertLessEqual(abs(target-width),.002)
                            self.assertGreater(abs(target-width),.0018)
                            self.assertGreater(t-writes[-1],5.)
                        else:
                            self.assertEqual(target,.08)
                            self.assertGreaterEqual(t-writes[-1],6.)
                    else:
                        msg = '保持夹持' if case=='latched' else '力矩反馈无效'
                        with self.assertRaisesRegex(ValueError,msg):
                            robot.align_home_gripper(.08,lambda:True)
                        self.assertEqual(writes,[])
                        self.assertEqual(t,0.)

    def test_incomplete_and_duplicate_bindings(self):
        incomplete = example()
        incomplete['arms']['right']['can'] = None
        with self.assertRaises(ValueError):
            build(incomplete,'live')
        for key in ('can','adapter_serial','hand_label','camera_id'):
            cfg = example()
            if key == 'camera_id':
                cfg['arms']['left'][key] = 'usb-test-video-index0'
            cfg['arms']['right'][key] = cfg['arms']['left'][key]
            with self.subTest(key=key), self.assertRaises(ValueError):
                build(cfg,'live')

    def test_single_arm_table_clearance_on_physically_separate_arms(self):
        cfg = example()
        original = read(ROOT/'config/control.json')['workspace']
        for a in cfg['arms'].values():
            a.update(original)
        cfg['separate_work_zones_confirmed'] = False
        with self.assertRaisesRegex(ValueError, '现场确认'):
            build(cfg,'live')
        cfg['separate_work_zones_confirmed'] = True
        for side,(station,doc) in build(cfg,'live').items():
            self.assertEqual(doc['workspace'],original)
            safety=normalize(doc)
            reference=dict(joint_rad=list(map(math.radians,doc['startup']['target_joint_deg'])),
                           xyz_m=[.27,0,.31],rpy_rad=[0]*3,width_m=.06)
            apply_trial(station,safety,dict(safety,reference=reference))
        cfg['arms']['left']['workspace_min_m']=[.1,-.2,.11]
        with self.assertRaises(ValueError):
            build(cfg,'live')

    def test_real_profiles_bind_after_home(self):
        cfg = example()
        cfg['arms']['right']['axis_map'] = [-1,-2,3]
        for side,(station,doc) in build(cfg,'live').items():
            safety = normalize(doc)
            self.assertEqual(doc['startup']['target_joint_deg'],cfg['arms'][side]['home_deg'])
            self.assertEqual(doc['motion']['axis_map'],cfg['arms'][side]['axis_map'])
            self.assertFalse(doc['startup']['auto_initialize'])
            reference = dict(joint_rad=list(map(math.radians,doc['startup']['target_joint_deg'])),
                             xyz_m=[.3,0,.25],rpy_rad=[0]*3,width_m=.06)
            apply_trial(station,safety,dict(safety,reference=reference))
        for key,val in [('home_deg',[0,45,-32,0,68,0]),('axis_map',[3,2,1]),('workspace_min_m',[0,0,-.5])]:
            bad = copy.deepcopy(cfg)
            bad['arms']['right'][key] = val
            with self.subTest(key=key), self.assertRaises(ValueError):
                build(bad,'live')


class IntegratedPair(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        cfg = manifest()
        self.pair = Pair('mock',build(cfg,'mock'),Path(self.tmp.name))
        self.addCleanup(self.tmp.cleanup)
        self.addCleanup(self.pair.close)
        self.client = application(self.pair,cfg).test_client()
        self.headers = {'Origin':'http://localhost','X-Piper-Client':'test-browser',
                        'X-Piper-Session':self.client.get('/api/config').get_json()['nonce']}
        self.wait(lambda:all(s.get('teleop_ready') for s in self.pair.status()['arms'].values()))
        self.seq = 0

    def wait(self, pred, timeout=3):
        start = now()
        while not pred():
            self.assertLess(now()-start,timeout,self.pair.status())
            time.sleep(.008)

    def post(self, op, data=None):
        return self.client.post('/api/'+op,json=data or {},headers=self.headers)

    def start(self):
        generation=self.pair.status()['generation']
        self.assertEqual(self.post('arm',{'generation':generation}).status_code,409)
        home=self.post('home',{'generation':generation,'side':'both'})
        self.assertEqual(home.status_code,200,home.get_json())
        self.wait(lambda:self.pair.status()['task_ready'])
        res = self.post('arm',{'generation':self.pair.status()['generation']})
        self.assertEqual(res.status_code,200,res.get_json())
        self.token = res.get_json()['token']

    def inputs(self, left, right):
        self.seq += 1
        def sample(v):
            return dict(mode='HOLD' if v is None else 'XY_HOLD',delta=[v or 0,0,0])
        return dict(token=self.token,capture_s=now(),sequence=self.seq,arms=dict(left=sample(left),right=sample(right)))

    def test_direction_hold_isolation_and_old_tokens(self):
        self.start()
        for _ in range(24):
            r=self.post('control',self.inputs(.002,-.002))
            self.assertEqual(r.status_code,200,r.get_json())
            time.sleep(.026)
        status = self.pair.status()['arms']
        self.assertGreater(status['left']['xyz_m'][0],.3004)
        self.assertLess(status['right']['xyz_m'][0],.2996)
        for _ in range(5):
            self.assertEqual(self.post('control',self.inputs(None,-.002)).status_code,200)
            time.sleep(.026)
        held = self.pair.status()['arms']['left']['xyz_m']
        for _ in range(5):
            self.assertEqual(self.post('control',self.inputs(None,-.002)).status_code,200)
            time.sleep(.026)
        self.assertEqual(held,self.pair.status()['arms']['left']['xyz_m'])
        old_generation = self.pair.status()['generation']
        self.assertEqual(self.post('pause').status_code,200)
        self.assertEqual(self.post('arm',{'generation':old_generation}).status_code,409)
        self.assertEqual(self.post('control',self.inputs(.002,-.002)).status_code,409)
        self.wait(lambda:self.pair.status()['task_ready'])
        resumed=self.post('arm',{'generation':self.pair.status()['generation']})
        self.assertEqual(resumed.status_code,200,resumed.get_json())
        self.assertNotEqual(resumed.get_json()['token'],self.token)
        self.assertEqual(self.post('control',self.inputs(.002,-.002)).status_code,409)
        rows = [json.loads(x) for x in (Path(self.tmp.name)/'right/events.jsonl').read_text().splitlines()]
        self.assertTrue(any(e['kind']=='command' and e['mode']=='XY_HOLD' for e in rows))

    def test_one_bridge_stops_both(self):
        self.start()
        self.pair.bridges['left'].proc.terminate()
        self.wait(lambda:not self.pair.status()['active'] and self.pair.status()['arms']['right']['phase']=='paused')
        self.assertEqual(self.post('control',self.inputs(0,0)).status_code,409)

    def test_xy_dropout_only_omits_one_eligible_side_and_does_not_renew_its_capture(self):
        from unittest.mock import patch
        self.start()
        good=self.inputs(.001,.001)
        self.assertEqual(self.post('control',good).status_code,200)
        time.sleep(.02)
        with patch.object(self.pair,'queue',wraps=self.pair.queue) as queue:
            early=self.inputs(None,.001)
            early['arms']['left']['defer_xy_hold']=True
            self.assertEqual(self.post('control',early).get_json()['deferred_xy_sides'],[])
            self.assertEqual(queue.call_args[0][1]['left']['mode'],'HOLD')
        good=self.inputs(.001,.001)
        self.assertEqual(self.post('control',good).status_code,200)
        time.sleep(max(0,good['capture_s']+.10-now()))
        with patch.object(self.pair,'queue',wraps=self.pair.queue) as queue:
            weak=self.inputs(None,.001)
            weak['arms']['left']['defer_xy_hold']=True
            self.assertEqual(self.post('control',weak).get_json()['deferred_xy_sides'],['left'])
            self.assertEqual(set(queue.call_args[0][1]),{'right'})
            self.assertNotIn('left',self.pair.last_xy_capture)
            time.sleep(.02)
            repeated=self.inputs(None,.001)
            repeated['arms']['left']['defer_xy_hold']=True
            self.assertEqual(self.post('control',repeated).get_json()['deferred_xy_sides'],[])
            self.assertEqual(queue.call_args[0][1]['left']['mode'],'HOLD')

    def test_timeout_and_routes(self):
        with self.client.get('/') as response:
            self.assertEqual(response.status_code,200)
        self.assertEqual(self.client.get('/api/camera/left').status_code,200)
        self.assertEqual(self.client.post('/api/arm',json={}).status_code,403)
        self.assertEqual(self.post('home',{'side':'right'}).status_code,409)
        self.start()
        msg = self.inputs(.001,0)
        msg['capture_s'] -= 1
        self.assertTrue(self.post('control',msg).get_json()['dropped'])
        bad = dict(self.headers, **{'X-Piper-Client':'other-tab'})
        self.assertEqual(self.client.post('/api/control',json=self.inputs(0,0),headers=bad).status_code,409)
        self.wait(lambda:not self.pair.status()['active'])
        self.wait(lambda:all(s['phase']=='paused' for s in self.pair.status()['arms'].values()))


class HomeCoordinator(unittest.TestCase):
    """Exercise the live gateway through a fake bridge, without opening a CAN socket."""
    def test_serial_home_cancel_and_heartbeat(self):
        from unittest.mock import patch, MagicMock
        cfg = example()
        with tempfile.TemporaryDirectory() as folder, patch('dual.controller.Bridge') as create, patch('dual.controller.Camera'):
            mocks = {s:MagicMock() for s in SIDES}
            for b in mocks.values():
                b.submit.return_value = lambda:dict(ok=True)
            create.side_effect = list(mocks.values())
            pair = Pair('live',build(cfg,'live'),Path(folder))
            try:
                for side in SIDES:
                    pair.observe(side,dict(kind='feedback',t=now(),
                        runtime=dict(phase='waiting',initialized=False,ctrl_mode=1),
                        feedback=dict(valid=True,width_m=.06,source_s=now(),device={'firmware_matches':True})))
                with pair.lock:
                    pair.states['right'].update(width_m=.1022,ctrl_mode=2)
                    self.assertIn('102.2 mm',pair.status()['reason'])
                    with self.assertRaisesRegex(ValueError,'102.2 mm.*控制模式 2'):
                        pair.initialize('both','browser',0)
                    for bridge in mocks.values():
                        bridge.initialize.assert_not_called()
                    pair.states['right'].update(width_m=.06,ctrl_mode=0)
                pair.initialize('right','browser',0)
                mocks['right'].initialize.assert_called_once_with(release_held=False)
                mocks['left'].initialize.assert_not_called()
                with self.assertRaises(ValueError):
                    pair.initialize('left','browser',pair.epoch)
                with self.assertRaises(ValueError):
                    pair.execute('arm',{'generation':pair.epoch},'browser')
                original = pair.last_contact
                pair.heartbeat('other')
                self.assertEqual(original,pair.last_contact)
                pair.heartbeat('browser')
                self.assertGreater(pair.last_contact,original)
                with pair.lock:
                    pair.last_contact = now()-3
                deadline=now()+1
                while pair.last_reason != '回初态期间操作网页断开' and now()<deadline:
                    time.sleep(.005)
                for b in mocks.values():
                    b.submit.assert_called_with('pause')
                pair.observe('right',dict(kind='startup_complete',t=now(),ok=False))
                self.assertIsNone(pair.home)
            finally:
                pair.close()

class SequentialHomeTests(unittest.TestCase):
    def test_cancel_between_arms_and_recheck_measured_pose(self):
        from unittest.mock import patch, MagicMock
        cfg=example()
        with tempfile.TemporaryDirectory() as folder, patch('dual.controller.Bridge') as create, patch('dual.controller.Camera'):
            bridges={s:MagicMock() for s in SIDES}
            for b in bridges.values():
                b.submit.return_value=lambda:dict(ok=True)
            create.side_effect=list(bridges.values())
            pair=Pair('live',build(cfg,'live'),Path(folder))
            def sample(s,kind='feedback',ok=True,offset=0):
                q=list(map(math.radians,cfg['arms'][s]['home_deg']))
                q[1]+=offset
                pair.observe(s,dict(kind=kind,ok=ok,t=now(),runtime=dict(phase='ready',teleop_ready=True,ctrl_mode=1),feedback=dict(
                    valid=True,width_m=.06,source_s=now(),joint_rad=q,device={'firmware_matches':True})))
            try:
                for s in SIDES:sample(s)
                pair.initialize('both','test',0)
                pair.pause('cancel')
                sample('left','startup_complete')
                bridges['right'].initialize.assert_not_called()
                self.assertFalse(pair.ready_to_arm())
                pair.initialize('both','test',pair.epoch)
                sample('left','startup_complete',False)
                bridges['right'].initialize.assert_not_called()
                pair.initialize('both','test',pair.epoch,release_held=True)
                bridges['left'].initialize.assert_called_with(release_held=True)
                sample('left','startup_complete')
                bridges['right'].initialize.assert_called_once_with(release_held=True)
                self.assertFalse(pair.ready_to_arm())
                sample('right','startup_complete')
                self.assertTrue(pair.ready_to_arm())
                sample('left',offset=.1)
                with self.assertRaisesRegex(ValueError,'初态'):
                    pair.execute('arm',{'generation':pair.epoch},'test')
            finally:pair.close()
