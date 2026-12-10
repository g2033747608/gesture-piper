import math
import unittest
from types import SimpleNamespace
from tools.commissioning import probe, reset_supported_stop


class Clock:
    def __init__(self): self.t = 100.
    def __call__(self): return self.t
    def sleep(self, step): self.t += step


class Robot:
    def __init__(self, clock):
        self.clock = clock
        self.calls = []
        self.enabled = False
        self.drift = False
        self.fail_send = False
        self.raw = SimpleNamespace(last={})
        self.arm = SimpleNamespace(EnableArm=self.enable)

    def enable(self, number):
        self.calls.append(('enable', number))
        if self.fail_send: raise OSError('CAN failure')
        self.enabled = True

    def read(self):
        joints = [0., math.radians(-2), math.radians(2), 0., .3, -.2]
        if self.enabled and self.drift: joints[0] = math.radians(3)
        return dict(source_s=self.clock(), valid=True, fault=False, enabled=False,
                    joint_rad=joints, xyz_m=[.05, 0., .17], width_m=-.0003,
                    device=dict(firmware_matches=True, ctrl_mode=0,
                    motor_status_codes=[64 if self.enabled else 0]*6,
                    drives=[dict(high_fresh=True, low_fresh=True,
                                 high_receipt_s=self.clock(), speed_mrad_s=0)]*6))

    def stop(self, fb, safety): self.calls.append(('damped_stop',))


class CommissioningTests(unittest.TestCase):
    def run_case(self, action='enable-only', setup=lambda r: None, record=lambda e: None):
        clock = Clock()
        robot = Robot(clock)
        setup(robot)
        result = probe(robot, {'max_feedback_age_s': .15}, action, record, clock, clock.sleep)
        return robot, result

    def test_inspect_never_writes_control(self):
        r, result = self.run_case('inspect')
        self.assertEqual(r.calls, [])
        self.assertEqual(result['result'], 'inspection_passed')

    def test_success_only_enables_once_without_clamping_or_targets(self):
        r, result = self.run_case()
        self.assertEqual(r.calls, [('enable', 7)])
        self.assertEqual(result['result'], 'enabled_observed')
        self.assertFalse(result['physical_holding_verified'])
        self.assertLess(result['feedback']['joint_rad'][1], 0)

    def test_other_writer_blocks_enable(self):
        r, result = self.run_case(setup=lambda r: r.raw.last.update({0x151: r.clock()}))
        self.assertEqual(r.calls, [])
        self.assertEqual(result['result'], 'aborted')

    def test_captured_motor4_peak_does_not_abort_stationary_enable(self):
        # 20261123-152330: motor 4 reports 136 mrad/s; all joint angles unchanged.
        # The source trace ends at stop, so duration is deliberately tested both ways below.
        def setup(robot):
            original = robot.read
            seen = [False]
            def read():
                fb = original()
                if robot.enabled and not seen[0]:
                    seen[0] = True
                    fb['device']['drives'] = [dict(d) for d in fb['device']['drives']]
                    fb['device']['drives'][3]['speed_mrad_s'] = 136
                return fb
            robot.read = read
        robot, result = self.run_case(setup=setup)
        self.assertEqual(result['result'], 'enabled_observed')
        self.assertEqual(robot.calls, [('enable', 7)])

    def test_sustained_enable_speed_stops_and_keeps_rejected_feedback(self):
        def setup(robot):
            original = robot.read
            def read():
                fb = original()
                if robot.enabled:
                    fb['device']['drives'] = [dict(d) for d in fb['device']['drives']]
                    fb['device']['drives'][3]['speed_mrad_s'] = 136
                return fb
            robot.read = read
        robot, result = self.run_case(setup=setup)
        self.assertEqual(result['result'], 'aborted')
        self.assertIn('持续超速', result['reason'])
        self.assertEqual(result['feedback']['device']['drives'][3]['speed_mrad_s'], 136)

    def test_drift_requests_damping_without_reset(self):
        r, result = self.run_case(setup=lambda r: setattr(r, 'drift', True))
        self.assertEqual(r.calls, [('enable', 7), ('damped_stop',)])
        self.assertEqual(result['fallback'], 'damped_stop_requested')

    def test_uncertain_enable_send_requests_fallback(self):
        r, result = self.run_case(setup=lambda r: setattr(r, 'fail_send', True))
        self.assertEqual(r.calls, [('enable', 7), ('damped_stop',)])

    def test_log_failure_before_enable_never_sends(self):
        def fail(event): raise OSError('disk full')
        r, result = self.run_case(record=fail)
        self.assertEqual(r.calls, [])
        self.assertEqual(result['result'], 'aborted')

    def test_log_failure_after_enable_does_not_block_fallback(self):
        def fail(event):
            if event.get('event') == 'observe': raise OSError('disk full')
        r, result = self.run_case(record=fail)
        self.assertEqual(r.calls, [('enable', 7), ('damped_stop',)])


class SupportedResetTests(unittest.TestCase):
    def run_case(self, status=1):
        clock=Clock();robot=Robot(clock);robot.enabled=True
        current_status=[status]
        original=robot.read
        def read():
            fb=original();fb['fault']=bool(current_status[0])
            fb['device'].update(arm_status=current_status[0],err_code=0,gripper_status_code=0)
            return fb
        def reset(*args):
            robot.calls.append(('reset',args));current_status[0]=0;robot.enabled=False
        robot.read=read;robot.arm.MotionCtrl_1=reset
        result=reset_supported_stop(robot,{'max_feedback_age_s':.15},lambda e:None,clock,clock.sleep)
        return robot,result

    def test_explicit_supported_reset_never_enables_or_moves(self):
        robot,result=self.run_case()
        self.assertEqual(robot.calls,[('reset',(2,0,0))])
        self.assertEqual(result['result'],'stop_reset_observed')

    def test_normal_or_other_fault_state_cannot_be_reset(self):
        for status in (0,2,4):
            robot,result=self.run_case(status)
            self.assertEqual(robot.calls,[])
            self.assertEqual(result['result'],'aborted')


if __name__ == '__main__': unittest.main()
