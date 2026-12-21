"""Physical-constraint properties and stop/recovery integration; no CAN I/O."""
import copy
import math
import time
import unittest

from collection.jerk_planner import JerkPlanner
from collection.command_stream import CommandStream
from collection.motion_guard import InputDropped
from collection.settings import settings,validate_settings
from collection.timeline import config,now
from collection.mock_robot import MockRobot
import test_stop_behavior as bridge_tests


class JerkProperties(unittest.TestCase):
    def setUp(self):
        _,self.s,_=config(True)
        self.s['control_policy']=settings('control_policy')
        self.s.update(speed_m_s=.075,max_step_m=.008)
        self.p=self.s['control_policy']
        self.planner=JerkPlanner(self.p,self.s)

    def sequence(self,goal_fn,steps=300,initial=None):
        x=list(initial or [.3,0,.25]);rows=[];v=[0.,0.,0.];a=[0.,0.,0.]
        for n in range(steps):
            # Variable timesteps exercise actual elapsed-time integration.
            dt=(.018,.02,.019,.02)[n%4]
            goal=goal_fn(n,x)
            before=x[:]
            x,_=self.planner.advance(x,x,goal,dt)
            new_v=self.planner.velocity[:];new_a=self.planner.acceleration[:]
            self.assertLessEqual(math.dist(before,x),self.s['speed_m_s']*dt+1e-8)
            self.assertLessEqual(math.hypot(*new_v),self.s['speed_m_s']+1e-8)
            self.assertLessEqual(math.hypot(*new_a),self.p['command_accel_m_s2']+1e-8)
            self.assertLessEqual(math.dist(v,new_v),self.p['command_accel_m_s2']*dt+1e-8)
            self.assertLessEqual(math.dist(a,new_a),self.p['command_jerk_m_s3']*dt+1e-7)
            rows.append(dict(x=x[:],v=new_v,a=new_a,dt=dt));v,a=new_v,new_a
        return rows

    def test_stationary_goal_decelerates_to_rest_without_overshoot(self):
        goal=[.303,0,.25]
        rows=self.sequence(lambda n,x:goal)
        self.assertTrue(all(.3-1e-12<=r['x'][0]<=.303+1e-12 for r in rows))
        self.assertEqual(rows[-1]['x'],goal)
        self.assertEqual(rows[-1]['v'],[0.,0.,0.])
        self.assertEqual(rows[-1]['a'],[0.,0.,0.])
        moving=[r for r in rows if r['v'][0]>1e-6]
        self.assertTrue(any(r['a'][0]>0 for r in moving))
        self.assertTrue(any(r['a'][0]<0 for r in moving))

    def test_replanning_15hz_targets_keeps_velocity_and_acceleration_continuous(self):
        target=[.3,0,.25]
        def goal(n,x):
            if n%3==0:target[0]=x[0]+.003
            return target[:]
        rows=self.sequence(goal,150)
        self.assertTrue(all(r['v'][0]>1e-4 for r in rows[20:]))

    def test_xy_curve_and_reversal_respect_vector_bounds(self):
        def goal(n,x):
            if n<80:return [x[0]+.002,x[1]+.001,.25]
            if n<160:return [x[0]-.002,x[1]+.001,.25]
            return [x[0]-.002,x[1]-.001,.25]
        rows=self.sequence(goal,240)
        self.assertTrue(any(r['v'][0]<-.001 for r in rows[100:]))

    def test_shallow_diagonal_replans_stay_on_one_line(self):
        x=[.3,0,.25];goal=x[:]
        for n in range(150):
            if n%3==0:goal=[x[0]+.003,x[1]+.001,.25]
            x,_=self.planner.advance(x,x,goal,.02,(0,1))
            self.assertAlmostEqual((x[0]-.3)/3,x[1],places=10)
            v=self.planner.velocity;a=self.planner.acceleration
            self.assertAlmostEqual(v[0]/3,v[1],places=10)
            self.assertAlmostEqual(a[0]/3,a[1],places=10)

    def test_unchanged_goal_samples_existing_trajectory_and_reset_discards_it(self):
        original=self.planner.engine;calls=[]
        class Counted:
            def calculate(self,request,trajectory):
                calls.append(1);return original.calculate(request,trajectory)
        self.planner.engine=Counted();x=[.3,0,.25];goal=[.303,.001,.25]
        for _ in range(60):x,_=self.planner.advance(x,x,goal,.02,(0,1))
        self.assertEqual(len(calls),1)
        goal=[x[0]+.001,x[1],.25];x,_=self.planner.advance(x,x,goal,.02,(0,1))
        self.assertEqual(len(calls),2)
        self.planner.reset();self.assertIsNone(self.planner.trajectory)
        self.planner.advance(x,x,goal,.02,(0,1));self.assertEqual(len(calls),3)

    def test_workspace_and_tracking_boundary_reject_without_clipping_state(self):
        x=[.3,0,.25]
        for _ in range(12):x,_=self.planner.advance(x,x,[x[0]+.003,0,.25],.02)
        before=self.planner.state()
        with self.assertRaisesRegex(ValueError,'跟随距离'):
            self.planner.advance(x,[x[0]-self.p['target_lead_m'],0,.25],[x[0]+.003,0,.25],.02)
        self.assertEqual(self.planner.state(),before)
        self.s['workspace_max_m'][0]=x[0]
        with self.assertRaisesRegex(ValueError,'工作区'):
            self.planner.advance(x,x,[x[0]+.003,0,.25],.02)
        self.assertEqual(self.planner.state(),before)

    def test_jerk_config_rejects_missing_nonfinite_boolean_and_nonpositive(self):
        for value in (None,0,-1,True,float('nan'),float('inf')):
            s=settings();s['control_policy']['command_jerk_m_s3']=value
            with self.subTest(value=value),self.assertRaises(ValueError):validate_settings(s)

    def test_fresh_zero_input_retains_acceleration_state(self):
        g=CommandStream(self.s);fb=MockRobot().read();t=fb['source_s'];g.arm(fb,t,'test')
        def receive(seq,t,delta,capture=None):
            fb['source_s']=t
            for d in fb['device']['drives']:d['high_receipt_s']=t
            return g.accept(dict(lease='test',sequence=seq,measurement_id=str(seq),
                capture_s=t if capture is None else capture,mode='XY_HOLD',delta=delta),fb,t)
        receive(1,t+.04,[.003,0,0]);g.advance(fb,t+.04)
        before=g.follower.state()
        receive(2,t+.06,[0,0,0])
        self.assertEqual(g.follower.state(),before)
        g.suspend_input(fb,t+.07)
        with self.assertRaises(InputDropped):receive(3,t+.08,[.001,0,0],t+.065)
        self.assertEqual(g.follower.velocity,[0.,0.,0.])
        receive(4,t+.09,[.001,0,0],t+.08)
        self.assertEqual(g.mode,'XY_HOLD')


class InputHoldIntegration(unittest.TestCase):
    def setUp(self):
        self.h=bridge_tests.StopBehaviorTests();self.h.setUp()
        self.h.safety['control_policy']=settings('control_policy')

    def tearDown(self):
        self.h.tearDown();self.assertEqual(self.h.errors,[])

    def test_regular_old_but_fresh_hold_frames_do_not_lose_lease(self):
        h=self.h;h.start();h.arm()
        # Captures are 80 ms old and frames arrive every 100 ms: their age
        # crosses 150 ms between frames, while the 250 ms receipt watchdog
        # remains healthy. HOLD is already a stationary request.
        for seq in range(1,7):
            r=h.command('control',lease='test',sequence=seq,measurement_id=str(seq),
                capture_s=now()-.08,mode='HOLD',delta=[0,0,0])
            self.assertTrue(r['ok'] and r['armed'])
            time.sleep(.1)
        h.assert_hold_only()

    def test_expiry_holds_once_then_fresh_input_resumes_without_rearming(self):
        h=self.h;h.start();h.arm();time.sleep(.02)
        h.control(1,[.001,0,0]);held=h.event(lambda r:r['kind']=='input_hold')
        self.assertTrue(held['armed']);self.assertEqual(held['stop']['action'],'hold_requested')
        moves=sum(c[0]=='move' for c in h.robot.calls)
        # An old but still age-valid queued request must not resume motion.
        old=held['resume_after_s']-.01
        r=h.command('control',lease='test',sequence=2,measurement_id='old',
            capture_s=old,mode='XY_HOLD',delta=[.001,0,0])
        self.assertTrue(r['dropped'] and r['armed']);self.assertFalse(r['sent'])
        self.assertEqual(sum(c[0]=='move' for c in h.robot.calls),moves)
        r=h.control(3,[.001,0,0]);self.assertTrue(r['ok'] and r['armed'])
        moved=h.event(lambda r:r['kind']=='command' and r['sent'])
        self.assertTrue(moved['armed']);self.assertEqual(moved['runtime']['phase'],'teleop')
        self.assertEqual(sum(c[0]=='hold' for c in h.robot.calls),1)

    def test_expiry_hold_failure_revokes_and_uses_existing_fallback(self):
        h=self.h;h.start();h.arm();time.sleep(.02)
        h.control(1,[.001,0,0]);h.robot.fail_hold=True
        stopped=h.event(lambda r:r['kind']=='disarmed')
        self.assertEqual(stopped['reason'],'input_hold_failed')
        self.assertEqual(stopped['stop']['action'],'damped_stop_requested')
        self.assertFalse(h.command('arm',lease='retry')['ok'])

    def test_joint_limit_is_not_masked_by_expired_input(self):
        h=self.h;angle=[0.];original=h.robot.read
        def read():
            fb=original();fb['joint_rad'][4]=angle[0];return fb
        h.robot.read=read;h.start();h.arm();time.sleep(.02)
        h.control(1,[.001,0,0]);angle[0]=math.radians(68)
        stopped=h.event(lambda r:r['kind']=='disarmed')
        self.assertTrue(stopped['stop']['joint_limit_hold'])
        self.assertEqual(stopped['stop']['action'],'hold_requested')
        self.assertFalse(h.command('arm',lease='retry')['ok'])


if __name__=='__main__':unittest.main()
