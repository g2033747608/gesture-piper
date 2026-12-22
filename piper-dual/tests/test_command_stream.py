"""Deterministic trajectory/safety tests and real-clock single-writer tests."""
import math
import threading
import time
import unittest

from collection.command_stream import CommandStream,PeriodicClock
from collection.motion_guard import InputDropped,JointLimitReached
from collection.piper_robot import MotionNotSent
from collection.settings import settings,validate_settings
from collection.timeline import config,now
from collection.robot_bridge import MockRobot
import test_stop_behavior as bridge_tests


class StreamTests(unittest.TestCase):
    def setUp(self):
        _,self.s,_=config(True)
        self.s.update(speed_m_s=.1,max_step_m=.01)
        self.s['control_policy']=settings('control_policy')
        self.s['control_policy']['command_accel_m_s2']=.1
        self.fb=MockRobot().read()
        self.g=CommandStream(self.s);self.seq=0
        self.fresh(10.);self.g.arm(self.fb,10.,'test')

    def fresh(self,t):
        self.fb['source_s']=t
        for d in self.fb['device']['drives']:d['high_receipt_s']=t

    def receive(self,t,delta,mode='XY_HOLD',capture=None):
        self.fresh(t);self.seq+=1
        return self.g.accept(dict(lease='test',sequence=self.seq,measurement_id=str(self.seq),
            capture_s=t if capture is None else capture,mode=mode,delta=delta),self.fb,t)

    def tick(self,t,follow=True):
        self.fresh(t);result=self.g.advance(self.fb,t)
        if follow:self.fb.update(xyz_m=list(result['xyz_m']),width_m=result['width_m'])
        return result

    def test_configured_frequency_and_invalid_period(self):
        self.assertEqual(settings()['command_send_hz'],50)
        for hz in (0,-1,True,50.5,float('nan'),1):
            s=settings();s['command_send_hz']=hz
            with self.subTest(hz=hz),self.assertRaises(ValueError):validate_settings(s)

    def test_input_updates_goal_without_moving_commanded_target(self):
        goal=self.receive(10.067,[.003,0,0])
        self.assertAlmostEqual(goal['xyz_m'][0],.303)
        self.assertEqual(self.g.xyz,[.3,0,.25])
        first=self.tick(10.08)
        self.assertGreater(first['xyz_m'][0],.3)
        self.assertLess(first['xyz_m'][0]-.3,.1*.02*.02)

    def test_zero_input_keeps_pending_goal_and_velocity(self):
        self.receive(10.04,[.003,0,0]);self.tick(10.04);self.tick(10.06)
        speed=self.g.follower.velocity[:];goal=self.g.goal[:]
        self.receive(10.067,[0,0,0])
        self.assertEqual(self.g.follower.velocity,speed)
        self.assertEqual(self.g.goal,goal)
        old=self.g.xyz[:];self.tick(10.08)
        self.assertGreater(self.g.xyz[0],old[0])
        self.assertGreater(self.g.follower.velocity[0],speed[0])

    def test_delta_consumed_once_and_zero_input_never_extrapolates_past_goal(self):
        self.receive(10.04,[.001,0,0]);goal=self.g.goal[:]
        for n in range(2,42):
            t=10+n*.02
            if n%3==0:self.receive(t,[0,0,0])
            target=self.tick(t)
            self.assertLessEqual(target['xyz_m'][0],goal[0]+1e-12)
        self.assertEqual(self.g.xyz,goal)
        self.assertEqual(self.g.follower.velocity,[0.,0.,0.])

    def test_duplicate_input_rejected_without_double_accumulation(self):
        self.receive(10.04,[.001,0,0]);goal=self.g.goal[:];self.seq-=1
        with self.assertRaisesRegex(ValueError,'顺序'):self.receive(10.05,[.001,0,0])
        self.assertEqual(self.g.goal,goal)

    def test_each_step_bounded_and_late_tick_does_not_catch_up(self):
        self.receive(10.04,[.004,0,0]);previous=self.g.xyz[:]
        for n in range(2,12):
            t=10+n*.02
            if n%3==0:self.receive(t,[.004,0,0])
            target=self.tick(t)
            self.assertLessEqual(math.dist(previous,target['xyz_m']),min(self.s['max_step_m'],self.s['speed_m_s']*.02)+1e-12)
            previous=target['xyz_m'][:]
        self.receive(10.29,[.004,0,0]);target=self.tick(10.31)
        self.assertLessEqual(math.dist(previous,target['xyz_m']),self.s['speed_m_s']*.02+1e-12)

    def test_pending_goal_bounded_and_clipped_travel_never_reappears(self):
        for n in range(1,12):
            self.receive(10+n*.04,[.004,0,0]);self.tick(10+n*.04,follow=False)
            self.assertLessEqual(math.dist(self.g.goal,self.fb['xyz_m']),self.s['control_policy']['target_lead_m']+1e-12)
        retained=self.g.goal[:]
        for n in range(12,82):
            self.receive(10+n*.04,[0,0,0]);self.tick(10+n*.04)
            self.assertEqual(self.g.goal,retained)
        self.assertEqual(self.g.xyz,retained)

    def test_minor_sideways_correction_keeps_forward_diagonal_goal(self):
        self.receive(10.04,[.003,.002,0]);self.tick(10.04)
        old=self.g.goal[:];speed=self.g.follower.velocity[:]
        self.receive(10.08,[.001,-.0001,0])
        self.assertAlmostEqual(self.g.goal[0],old[0]+.001)
        self.assertAlmostEqual(self.g.goal[1],old[1]-.0001)
        self.assertGreater(self.g.goal[1],self.g.xyz[1])
        self.assertEqual(self.g.follower.velocity,speed)

    def test_reversal_cancels_unfinished_travel(self):
        self.receive(10.04,[.003,0,0]);self.tick(10.04)
        current=self.g.xyz[0]
        self.receive(10.08,[-.001,0,0])
        self.assertAlmostEqual(self.g.goal[0],current-.001)
        speed=self.g.follower.velocity[:]
        self.tick(10.08)
        # Reversal brakes the old velocity before changing sign, rather than
        # pretending an instantaneous reverse can satisfy a jerk bound.
        self.assertLessEqual(abs(self.g.follower.velocity[0]-speed[0]),.1*.02+1e-9)
        for n in range(5,45):
            t=10+n*.02
            if n%3==0:self.receive(t,[0,0,0])
            self.tick(t)
        self.assertLess(self.g.xyz[0],current)

    def test_hold_and_mode_change_discard_old_axis_goal(self):
        self.receive(10.04,[.003,0,0]);self.tick(10.04)
        current=self.g.xyz[0]
        self.receive(10.08,[0,0,.001],'Z_OPEN')
        self.assertEqual(self.g.goal[0],current)
        self.fb['rpy_rad']=[.01,0,0]
        self.receive(10.10,[0,0,0],'HOLD')
        self.assertEqual(self.g.goal,self.fb['xyz_m'])
        self.assertEqual(self.g.rpy,self.fb['rpy_rad'])
        self.assertEqual(self.g.follower.velocity,[0.,0.,0.])
        with self.assertRaises(ValueError):self.tick(10.12)

    def test_grip_lift_transfer_lower_and_release(self):
        self.grip_lift_transfer_lower_and_release(.0463,130)

    def test_same_sequence_needs_no_extra_confirmation_at_50_9_mm(self):
        self.grip_lift_transfer_lower_and_release(.0509,310)

    def grip_lift_transfer_lower_and_release(self,width,effort):
        self.fb['width_m'] = width
        self.fb['device']['gripper_effort_raw'] = effort
        self.g.arm(self.fb,10.,'test')
        z = self.g.xyz[2]
        t = 10.
        def frame(mode, delta):
            nonlocal t
            t += .02
            self.receive(t,delta,mode)
            out=self.tick(t,follow=False)
            self.fb['xyz_m']=list(out['xyz_m'])
            return out

        for _ in range(40):
            out=frame('Z_CLOSE',[0,0,.003])
            self.assertEqual(out['xyz_m'][2],z)
            if out['gripper_hold']:
                break
        self.assertTrue(out['gripper_hold'])
        jaw=out['width_m']
        # Crossing the boundary with an old or straddling sample cannot lift.
        self.receive(t+.001,[0,0,.003],'Z_CLOSE',capture=t)
        self.assertEqual(self.g.goal[2],z)
        self.assertEqual(frame('Z_CLOSE',[0,0,.003])['xyz_m'][2],z)
        for _ in range(10):out=frame('Z_CLOSE',[0,0,.003])
        self.assertGreater(out['xyz_m'][2],z)
        for mode,delta in [('HOLD',[0,0,0]),('XY_HOLD',[.002,0,0]),('Z_CLOSE',[0,0,-.002])]:
            if mode=='HOLD':
                t+=.02;self.receive(t,delta,mode);continue
            before=self.g.xyz[:]
            for _ in range(10):
                out=frame(mode,delta)
                self.assertEqual(out['width_m'],jaw)
            if mode=='XY_HOLD':self.assertGreater(out['xyz_m'][0],before[0])
            else:self.assertLess(out['xyz_m'][2],before[2])
        landed_z=self.g.xyz[2]
        for _ in range(20):
            out=frame('Z_OPEN',[0,0,.003])
            self.assertEqual(out['width_m'],jaw)
            self.assertEqual(out['xyz_m'][2],landed_z)
        for _ in range(10):
            out=frame('Z_OPEN',[0,0,.003])
            self.assertEqual(out['xyz_m'][2],landed_z)
        self.assertGreater(out['width_m'],width)

    def test_periodic_output_does_not_renew_input_deadline(self):
        self.receive(10.04,[.003,0,0],capture=10.)
        for n in range(2,8):self.tick(10+n*.02)
        self.assertEqual(self.g.last,10.04)
        with self.assertRaisesRegex(ValueError,'input_expired'):self.tick(10.16)

    def test_stale_input_does_not_renew_goal_or_source(self):
        self.receive(10.04,[.003,0,0]);goal=self.g.goal[:];latest=dict(self.g.latest)
        with self.assertRaises(InputDropped):self.receive(10.18,[.004,0,0],capture=10.)
        self.assertEqual(self.g.goal,goal);self.assertEqual(self.g.latest,latest)
        with self.assertRaisesRegex(ValueError,'input_expired'):self.tick(10.20)

    def test_reordered_capture_timestamp_rejected(self):
        self.receive(10.04,[.001,0,0])
        with self.assertRaisesRegex(ValueError,'时间倒退'):self.receive(10.05,[.001,0,0],capture=10.03)

    def test_joint_limit_checked_again_at_tick(self):
        self.receive(10.04,[.001,0,0]);self.fb['joint_rad'][4]=math.radians(68)
        with self.assertRaises(JointLimitReached):self.tick(10.06)

    def test_workspace_edge_and_table_remain_bounded(self):
        self.fb['xyz_m']=[self.s['workspace_max_m'][0]-.0001,0,.08]
        self.g.arm(self.fb,10.,'test')
        self.receive(10.04,[.004,0,0])
        self.assertEqual(self.g.goal[0],self.s['workspace_max_m'][0])
        self.receive(10.08,[0,0,-.004],'Z_OPEN')
        self.assertGreaterEqual(self.g.goal[2],.08)

    def test_late_write_does_not_compress_next_interval(self):
        timer=PeriodicClock(50,10.)
        timer.take(10.02)
        timer.after_send(10.023)
        self.assertAlmostEqual(timer.next,10.04)
        timer.take(10.056)
        timer.after_send(10.057)
        self.assertIsNone(timer.take(10.061))
        self.assertAlmostEqual(timer.next,10.077)

    def test_delayed_scheduler_skips_ticks_without_burst(self):
        timer=PeriodicClock(50,10.)
        self.assertIsNone(timer.take(10.019))
        slot=timer.take(10.105)
        self.assertEqual(slot['skipped_ticks'],4)
        self.assertAlmostEqual(slot['scheduled_s'],10.10)
        self.assertIsNone(timer.take(10.105))
        self.assertAlmostEqual(timer.next,10.12)


class BridgeStreamTests(unittest.TestCase):
    def setUp(self):
        self.h=bridge_tests.StopBehaviorTests();self.h.setUp()
        self.h.safety['control_policy']=settings('control_policy')

    def tearDown(self):
        self.h.tearDown();self.assertEqual(self.h.errors,[])

    def test_15hz_inputs_produce_50hz_outputs(self):
        h=self.h;times=[];original=h.robot.send
        def send(target,may_send=lambda:True):
            times.append(now());return original(target,may_send)
        h.robot.send=send;h.start();h.arm();start=now()
        for seq in range(1,19):
            due=start+seq/15.
            time.sleep(max(0,due-now()))
            result=h.control(seq,[.0015,0,0])
            self.assertTrue(result['ok'] and result['scheduled']);self.assertFalse(result['sent'])
        h.command('pause')
        self.assertGreater(len(times),45);self.assertLess(len(times),65)
        gaps=[b-a for a,b in zip(times,times[1:])]
        self.assertAlmostEqual(sum(gaps)/len(gaps),.02,delta=.003)
        self.assertGreater(min(gaps),.005)

    def test_expiry_stops_stream_without_any_new_input(self):
        h=self.h;h.start();h.arm();time.sleep(.02)
        h.control(1,[.003,0,0]);held=h.event(lambda e:e['kind']=='input_hold')
        self.assertTrue(held['armed'])
        moves=sum(c[0]=='move' for c in h.robot.calls)
        stopped=h.event(lambda e:e['kind']=='disarmed')
        self.assertEqual(stopped['reason'],'input_timeout')
        self.assertEqual(sum(c[0]=='move' for c in h.robot.calls),moves)
        self.assertEqual(h.robot.calls[-1][0],'hold')

    def test_hold_overtakes_pending_mode_wait_without_losing_lease(self):
        h=self.h;entered=threading.Event()
        def delayed(target,may_send=lambda:True):
            entered.set();deadline=now()+1
            while may_send() and now()<deadline:time.sleep(.001)
            if not may_send():raise MotionNotSent('request revoked before send')
            self.fail('HOLD did not cancel pending motion')
        h.robot.send=delayed;h.start();h.arm();time.sleep(.02)
        h.control(1,[.001,0,0]);self.assertTrue(entered.wait(1))
        result=h.control(2,[0,0,0],'HOLD')
        self.assertTrue(result['ok'] and result['armed'])
        h.assert_hold_only()
        time.sleep(.04);h.assert_hold_only()

    def test_pause_discards_pending_interpolation(self):
        h=self.h;h.start();h.arm();time.sleep(.02)
        h.control(1,[.003,0,0]);h.event(lambda e:e['kind']=='command')
        result=h.command('pause');self.assertTrue(result['ok'])
        calls=len(h.robot.calls);time.sleep(.06)
        self.assertEqual(len(h.robot.calls),calls)
        self.assertFalse(h.control(2,[.003,0,0])['ok'])

    def test_hold_discards_backlog_without_disarming_the_held_lease(self):
        h=self.h;entered=threading.Event()
        def delayed(target,may_send=lambda:True):
            entered.set();deadline=now()+1
            while may_send() and now()<deadline:time.sleep(.001)
            raise MotionNotSent('revoked before target')
        h.robot.send=delayed;h.start();h.arm();time.sleep(.02)
        h.control(1,[.001,0,0]);self.assertTrue(entered.wait(1))
        h.src.rows.put(dict(op='control',id='old-goal',lease='test',sequence=2,
            measurement_id='old-goal',capture_s=now(),mode='XY_HOLD',delta=[.001,0,0]))
        result=h.control(3,[0,0,0],'HOLD')
        self.assertTrue(result['ok'] and result['armed'])
        discarded=h.event(lambda e:e.get('id')=='old-goal')
        self.assertTrue(discarded['dropped'] and discarded['armed'])
        self.assertFalse(discarded['sent']);h.assert_hold_only()


if __name__=='__main__':unittest.main()
