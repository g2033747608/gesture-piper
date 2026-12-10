"""Verify software-limit holding without connecting to robot hardware."""
import math
import threading
import time
import unittest

from collection.motion_guard import JointLimitReached, check_joint5_upper_limit
from collection.piper_robot import MotionNotSent
from collection.robot_bridge import run
from collection.settings import settings
from collection.timeline import config, now
import test_robot_bridge as sdk_tests
import test_stop_behavior as bridge_tests
from test_startup import StartupRobot


class Joint5LimitTests(unittest.TestCase):
    def test_limit_is_68_degrees_and_includes_boundary(self):
        safety = settings()
        self.assertAlmostEqual(math.degrees(safety['joint_limits_rad'][4][1]), 68)
        self.assertAlmostEqual(math.degrees(safety['joint_limits_rad'][4][0]), -70)
        for angle in (67.999, 68, 68.001):
            feedback = {'joint_rad': [0, 0, 0, 0, math.radians(angle), 0]}
            if angle < 68:
                check_joint5_upper_limit(feedback, safety)
            else:
                with self.assertRaises(JointLimitReached):
                    check_joint5_upper_limit(feedback, safety)

    def test_sdk_send_rejects_limit_before_cartesian_command(self):
        fixture = sdk_tests.SdkContractTests()
        fixture.setUp()
        robot = fixture.r
        robot.arm.GetArmJointMsgs.return_value.joint_state.joint_5 = 68000
        with self.assertRaises(MotionNotSent) as raised:
            robot.send(robot.read())
        self.assertIsInstance(raised.exception.__cause__, JointLimitReached)
        robot.arm.EndPoseCtrl.assert_not_called()
        robot.arm.MotionCtrl_1.assert_not_called()
        robot.arm.DisableArm.assert_not_called()

    def test_measured_joint_hold_is_allowed_at_software_limit(self):
        fixture = sdk_tests.SdkContractTests()
        fixture.setUp()
        robot = fixture.r
        robot.arm.GetArmJointMsgs.return_value.joint_state.joint_5 = 68000
        robot.hold(robot.read())
        robot.arm.JointCtrl.assert_called_once_with(1000, 2000, 3000, 4000, 68000, 6000)
        robot.arm.MotionCtrl_1.assert_not_called()
        robot.arm.DisableArm.assert_not_called()


class Joint5BridgeTests(unittest.TestCase):
    def setUp(self):
        self.harness = bridge_tests.StopBehaviorTests()
        self.harness.setUp()
        self.harness.safety['control_policy'] = settings('control_policy')
        self.angle = 67.5
        original_read = self.harness.robot.read

        def read():
            feedback = original_read()
            feedback['joint_rad'][4] = math.radians(self.angle)
            return feedback

        self.harness.robot.read = read

    def tearDown(self):
        self.harness.tearDown()
        self.assertEqual(self.harness.errors, [])

    def test_feedback_limit_holds_and_latches_even_after_angle_falls(self):
        h = self.harness
        h.start()
        h.arm()
        self.angle = 68
        event = h.event(lambda row: row['kind'] == 'disarmed')
        self.assertEqual(event['stop']['action'], 'hold_requested')
        self.assertTrue(event['stop']['joint_limit_hold'])
        self.assertEqual(event['runtime']['phase'], 'limit_hold')
        self.assertTrue(event['runtime']['motor_enabled'])
        self.assertFalse(event['runtime']['teleop_ready'])
        h.assert_hold_only()
        self.angle = 67.5
        self.assertFalse(h.command('arm', lease='retry')['ok'])
        self.assertFalse(h.control(1, [.001, 0, 0])['ok'])
        h.assert_hold_only()

    def test_limit_at_sdk_dispatch_uses_hold_not_damped_fallback(self):
        h = self.harness

        def reject_before_send(target, may_send=lambda: True):
            try:
                raise JointLimitReached('第5关节达到软件上限 68°')
            except JointLimitReached as exc:
                raise MotionNotSent(str(exc)) from exc

        h.robot.send = reject_before_send
        h.start()
        h.arm()
        time.sleep(.02)
        result = h.control(1, [.0001, 0, 0])
        self.assertTrue(result['ok'] and result['scheduled'])
        result = h.event(lambda row: row['kind'] == 'command')
        self.assertFalse(result['ok'])
        self.assertIs(result['sent'], False)
        self.assertEqual(result['stop']['action'], 'hold_requested')
        self.assertTrue(result['stop']['joint_limit_hold'])
        h.assert_hold_only()


class Joint5RecoveryTests(unittest.TestCase):
    def test_successful_return_to_initial_pose_clears_limit_latch(self):
        station, safety, _ = config()
        safety['startup'].update(preflight_s=.005, poll_s=.001, settle_s=.005)
        robot = StartupRobot(now)
        robot.position = list(safety['startup']['target_joint_deg'])
        robot.enabled = True
        robot.mode = 1
        source = bridge_tests.Input()
        output = bridge_tests.Output()
        errors = []

        def loop():
            try:
                run(robot, 'live', station, safety, source, output, initialize=True)
            except Exception as exc:
                errors.append(exc)

        def event(predicate):
            deadline = time.monotonic() + 3
            while True:
                row = output.rows.get(timeout=max(.001, deadline-time.monotonic()))
                if predicate(row):
                    return row

        thread = threading.Thread(target=loop, daemon=True)
        thread.start()
        try:
            event(lambda row: row['kind'] == 'feedback')
            source.rows.put(dict(op='initialize', id='initial'))
            self.assertTrue(event(lambda row: row['kind'] == 'startup_complete')['ok'])
            source.rows.put(dict(op='arm', id='arm', lease='first'))
            self.assertTrue(event(lambda row: row.get('id') == 'arm')['ok'])
            robot.position[4] = 68
            stopped = event(lambda row: row['kind'] == 'disarmed')
            self.assertEqual(stopped['stop']['action'], 'hold_requested')
            self.assertTrue(stopped['stop']['joint_limit_hold'])
            source.rows.put(dict(op='arm', id='blocked', lease='second'))
            self.assertFalse(event(lambda row: row.get('id') == 'blocked')['ok'])
            source.rows.put(dict(op='initialize', id='return'))
            returned = event(lambda row: row['kind'] == 'startup_complete')
            self.assertTrue(returned['ok'], returned)
            source.rows.put(dict(op='arm', id='after-return', lease='third'))
            self.assertTrue(event(lambda row: row.get('id') == 'after-return')['ok'])
        finally:
            source.rows.put(None)
            thread.join(3)
        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])


if __name__ == '__main__':
    unittest.main()
