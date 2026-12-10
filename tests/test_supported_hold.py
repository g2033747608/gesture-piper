import copy
import math
import unittest
from types import SimpleNamespace
from tools.supported_hold import execute
from test_commissioning import Clock, Robot


PLAN = dict(can='can1', firmware='S-V1.9-0', baseline_deg=[3,-2,1,15,28,-16],
            target_deg=[3,.5,-.5,15,28,-16],
            limits_deg=[[-150,150],[0,180],[-170,0],[-100,100],[-70,70],[-180,180]])


class HoldRobot(Robot):
    def __init__(self, clock):
        super().__init__(clock)
        self.enabled = True
        self.position = list(PLAN['baseline_deg'])
        self.mode = 0
        self.fail_read = False
        self.stall = False
        self.arm = SimpleNamespace(MotionCtrl_2=self.mode_command, JointCtrl=self.joint_command)

    def mode_command(self, *args):
        self.calls.append(('mode', args))
        self.mode = 1

    def joint_command(self, *args):
        self.calls.append(('joints', args))
        if not self.stall: self.position = [q*.001 for q in args]

    def read(self):
        fb = super().read()
        fb['joint_rad'] = [math.radians(q) for q in self.position]
        fb['device']['ctrl_mode'] = self.mode
        fb['device']['mode_feed'] = 1 if self.mode else 0
        fb['device']['status_source_s'] = self.clock()
        if self.fail_read and self.mode: fb['fault'] = True
        return fb


class SupportedHoldTests(unittest.TestCase):
    def run_case(self, plan=None, setup=lambda r: None, record=lambda e: None):
        clock = Clock()
        robot = HoldRobot(clock)
        setup(robot)
        result = execute(robot, dict(can='can1', expected_firmware='S-V1.9-0'),
                         {'max_feedback_age_s':.15}, plan or copy.deepcopy(PLAN), record, clock, clock.sleep)
        return robot, result

    def test_normal_step_then_single_frozen_hold_no_gripper_or_disable(self):
        robot, result = self.run_case()
        self.assertEqual(result['result'], 'joint_hold_observed')
        self.assertEqual([c[0] for c in robot.calls], ['mode','joints','joints'])
        self.assertEqual(robot.calls[0][1], (1,1,1,0))
        self.assertEqual(result['max_hold_drift_deg'], 0)

    def test_changed_pose_blocks_all_writes(self):
        robot, result = self.run_case(setup=lambda r: r.position.__setitem__(3,20))
        self.assertEqual(robot.calls, [])
        self.assertEqual(result['result'], 'aborted')

    def test_outside_limit_target_blocks_all_writes(self):
        plan=copy.deepcopy(PLAN);plan['target_deg'][1]=-1
        robot, result = self.run_case(plan)
        self.assertEqual(robot.calls, [])

    def test_large_step_blocks_all_writes(self):
        plan=copy.deepcopy(PLAN);plan['target_deg'][1]=2
        robot, result = self.run_case(plan)
        self.assertEqual(robot.calls, [])

    def test_feedback_fault_uses_damping_without_blind_target(self):
        robot, result = self.run_case(setup=lambda r: setattr(r,'fail_read',True))
        self.assertEqual([c[0] for c in robot.calls], ['mode','damped_stop'])
        self.assertEqual(result['fallback'], 'damped_stop_requested')

    def test_timeout_at_outside_limit_never_holds_invalid_position(self):
        robot, result = self.run_case(setup=lambda r: setattr(r,'stall',True))
        self.assertEqual([c[0] for c in robot.calls], ['mode','joints','damped_stop'])

    def test_recording_failure_still_holds_valid_position(self):
        def record(e):
            if e.get('event')=='observe': raise OSError('disk full')
        robot, result = self.run_case(record=record)
        self.assertEqual(result['fallback'], 'hold_requested')
        self.assertEqual([c[0] for c in robot.calls], ['mode','joints','joints'])

    def test_other_writer_blocks_all_writes(self):
        robot, result = self.run_case(setup=lambda r:r.raw.last.update({0x151:r.clock()}))
        self.assertEqual(robot.calls, [])

    def test_waits_for_controller_mode_before_single_position_command(self):
        clock = Clock()
        class DelayedModeRobot(HoldRobot):
            def __init__(self, clock):
                super().__init__(clock)
                self.pending = None
                self.rejected = 0

            def mode_command(self, *args):
                self.calls.append(('mode',args))
                self.pending = self.clock()+.1

            def read(self):
                if self.pending is not None and self.clock() >= self.pending:
                    self.mode = 1
                fb=super().read()
                fb['device']['mode_feed']=1 if self.mode else 0
                return fb

            def joint_command(self, *args):
                if self.mode != 1:
                    self.rejected += 1
                    return
                super().joint_command(*args)
        robot=DelayedModeRobot(clock)
        result=execute(robot,dict(can='can1',expected_firmware='S-V1.9-0'),
                       {'max_feedback_age_s':.15},copy.deepcopy(PLAN),lambda e:None,clock,clock.sleep)
        self.assertEqual(result['result'],'joint_hold_observed')
        self.assertEqual(robot.rejected,0)

    def test_motion_peak_does_not_use_stationary_threshold(self):
        def setup(robot):
            original=robot.read
            def read():
                fb=original()
                if robot.position==PLAN['target_deg']:
                    fb['device']['drives']=[dict(d) for d in fb['device']['drives']]
                    fb['device']['drives'][4]['speed_mrad_s']=132
                return fb
            robot.read=read
        robot,result=self.run_case(setup=setup)
        self.assertEqual(result['result'],'joint_hold_observed')

    def test_motion_speed_above_ceiling_still_aborts(self):
        def setup(robot):
            original=robot.read
            def read():
                fb=original()
                if robot.position==PLAN['target_deg']:
                    fb['device']['drives']=[dict(d) for d in fb['device']['drives']]
                    fb['device']['drives'][4]['speed_mrad_s']=250
                return fb
            robot.read=read
        robot,result=self.run_case(setup=setup)
        self.assertEqual(result['result'],'aborted')
        self.assertEqual(result['fallback'],'hold_requested')
        self.assertNotIn('damped_stop',[c[0] for c in robot.calls])

    def holding_plan(self):
        plan=copy.deepcopy(PLAN)
        plan.update(start_mode='joint_hold',baseline_deg=[3,.2,-.3,15,28,-16],
                    target_deg=[3,1.2,-1.3,15,28,-16],max_endpoint_displacement_mm=8)
        return plan

    def test_existing_joint_hold_can_step_without_enable_reset_or_gripper(self):
        plan=self.holding_plan()
        def setup(r):r.mode=1;r.position=plan['baseline_deg'].copy()
        robot,result=self.run_case(plan,setup)
        self.assertEqual(result['result'],'joint_hold_observed')
        self.assertEqual([c[0] for c in robot.calls],['mode','joints','joints'])
        self.assertEqual(robot.calls[0][1],(1,1,1,0))

    def test_existing_hold_requires_explicit_plan_mode(self):
        robot,result=self.run_case(setup=lambda r:setattr(r,'mode',1))
        self.assertEqual(result['result'],'aborted')
        self.assertEqual(robot.calls,[])

    def test_cartesian_mode_rejected_before_any_write(self):
        plan=self.holding_plan()
        def setup(r):
            r.mode=1;r.position=plan['baseline_deg'].copy();original=r.read
            def read():
                f=original();f['device']['mode_feed']=2;return f
            r.read=read
        robot,result=self.run_case(plan,setup)
        self.assertEqual(result['result'],'aborted')
        self.assertEqual(robot.calls,[])

    def test_holding_peak_uses_active_hold_ceiling_but_201_is_rejected(self):
        for speed,expected in [(147,'joint_hold_observed'),(201,'aborted')]:
            with self.subTest(speed=speed):
                plan=self.holding_plan()
                def setup(r):
                    r.mode=1;r.position=plan['baseline_deg'].copy();original=r.read
                    def read():
                        f=original();f['device']['drives']=[dict(d,speed_mrad_s=speed) for d in f['device']['drives']];return f
                    r.read=read
                robot,result=self.run_case(plan,setup)
                self.assertEqual(result['result'],expected)
                if speed==201:self.assertEqual(robot.calls,[])

    def test_cached_mode_before_header_cannot_release_new_target(self):
        plan=self.holding_plan()
        def setup(r):
            r.mode=1;r.position=plan['baseline_deg'].copy();original=r.read
            def read():
                f=original();f['device']['status_source_s']=100.;return f
            r.read=read
        robot,result=self.run_case(plan,setup)
        self.assertEqual(result['result'],'aborted')
        self.assertIn('未收到新鲜',result['reason'])
        # Only the measured fallback hold is sent after the failed mode wait.
        self.assertEqual([c[0] for c in robot.calls],['mode','joints'])
        self.assertEqual(robot.calls[-1][1],tuple(round(v*1000) for v in plan['baseline_deg']))

    def test_tighter_endpoint_envelope_is_enforced(self):
        plan=self.holding_plan()
        def setup(r):
            r.mode=1;r.position=plan['baseline_deg'].copy();original=r.read
            def read():
                f=original()
                if r.position==plan['target_deg']:f['xyz_m'][2]+=.009
                return f
            r.read=read
        robot,result=self.run_case(plan,setup)
        self.assertEqual(result['result'],'aborted')
        self.assertIn('8.0',result['reason'])
        self.assertEqual(result['fallback'],'hold_requested')

    def test_plan_cannot_raise_original_displacement_ceiling(self):
        plan=copy.deepcopy(PLAN);plan['max_endpoint_displacement_mm']=16
        robot,result=self.run_case(plan)
        self.assertEqual(result['result'],'aborted')
        self.assertEqual(robot.calls,[])


if __name__ == '__main__': unittest.main()
