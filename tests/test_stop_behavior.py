"""Exercise the real bridge loop without opening CAN or enabling hardware."""
import json
import queue
import threading
import time
import unittest

from collection.robot_bridge import CommandInbox, MockRobot, MotionNotSent, run
from collection.timeline import config, now


class Input:
    def __init__(self):
        self.rows = queue.Queue()

    def __iter__(self):
        while True:
            row = self.rows.get()
            if row is None:
                return
            yield json.dumps(row) + '\n'


class Output:
    def __init__(self):
        self.rows = queue.Queue()
        self.broken = False

    def write(self, value):
        if self.broken:
            raise BrokenPipeError('test parent disconnected')
        self.rows.put(json.loads(value))

    def flush(self):
        pass


class Robot(MockRobot):
    def __init__(self):
        super().__init__()
        self.calls = []
        self.fault = False
        self.stale = False
        self.fail_hold = False

    def read(self):
        fb = super().read()
        fb['fault'] = self.fault
        if self.stale:
            fb['source_s'] -= 10
        return fb

    def send(self, target,may_send=lambda:True):
        self.calls.append(('move', target))
        super().send(target,may_send)

    def hold(self, fb):
        if self.fail_hold:
            raise OSError('test hold send failure')
        self.calls.append(('hold', fb))

    def stop(self, fb, safety):
        self.calls.append(('damped_stop', fb))

    def close(self):
        self.calls.append(('close', None))


class StopBehaviorTests(unittest.TestCase):
    def setUp(self):
        self.robot, self.src, self.out = Robot(), Input(), Output()
        self.station, self.safety, _ = config(True)
        self.errors = []
        self.mode = 'live'

    def start(self, mode='live', initialize=False):
        self.mode = mode
        def main():
            try:
                run(self.robot, mode, self.station, self.safety, self.src, self.out, initialize=initialize)
            except Exception as exc:
                self.errors.append(exc)
        self.thread = threading.Thread(target=main, daemon=True)
        self.thread.start()
        self.event(lambda e: e['kind'] == 'feedback')

    def event(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        while True:
            row = self.out.rows.get(timeout=max(.001, deadline-time.monotonic()))
            if predicate(row):
                return row

    def command(self, op, **values):
        ident = str(time.monotonic_ns())
        self.src.rows.put(dict(values, op=op, id=ident))
        return self.event(lambda e: e.get('id') == ident)

    def arm(self):
        self.assertTrue(self.command('arm', lease='test')['ok'])

    def tearDown(self):
        if hasattr(self, 'thread'):
            self.src.rows.put(None)
            self.thread.join(2)
            self.assertFalse(self.thread.is_alive(), 'bridge did not exit')

    def assert_hold_only(self):
        self.assertEqual([name for name, _ in self.robot.calls if name != 'close'], ['hold'])

    def test_rejected_input_holds_instead_of_damped_drop(self):
        self.start(); self.arm()
        result = self.command('control', lease='test', sequence=1,
                              measurement_id='late', capture_s=now()-1,
                              mode='XY_HOLD', delta=[.001, 0, 0])
        self.assertFalse(result['ok'])
        self.assert_hold_only()

    def test_parent_eof_requests_hold_before_disconnect(self):
        self.start(); self.arm()
        self.src.rows.put(None)
        self.thread.join(2)
        self.assert_hold_only()

    def test_home_held_jaw_requires_confirmation_and_never_drops_arm_on_failed_release(self):
        self.safety['startup']['home_gripper_width_m']=.08
        self.robot.width=.0508
        self.robot.gripper_hold_target=.04887
        def release(goal,allowed,observe,*,release_at_rest,before_send):
            self.assertTrue(release_at_rest and allowed())
            self.robot.calls.append(('release',goal))
            before_send()
            self.robot.stale=True
            raise ValueError('lost feedback during release')
        self.robot.align_home_gripper=release
        self.start(initialize=True)
        result=self.command('initialize',open_gripper=True)
        self.assertFalse(result['ok'])
        self.assertIn('可能仍在夹持',result['reason'])
        self.assertEqual(self.robot.calls,[])
        result=self.command('initialize',open_gripper=True,release_held=True)
        self.assertFalse(result['ok'])
        self.assertEqual(result['stop']['action'],'stop_unconfirmed')
        self.assertEqual(self.robot.calls,[('release',.08)])

    def test_mode_preparation_failure_holds_without_damped_drop(self):
        def cancelled(target,may_send=lambda:True):
            raise MotionNotSent('mode acknowledgement timed out')
        self.robot.send=cancelled
        self.start();self.arm()
        time.sleep(.02)  # A camera frame arrives after the arm request.
        result=self.command('control',lease='test',sequence=1,
                            measurement_id='cancelled',capture_s=now(),
                            mode='XY_HOLD',delta=[.0001,0,0])
        self.assertTrue(result['ok'] and result['scheduled'])
        self.assertFalse(result['sent'])
        result=self.event(lambda e:e['kind']=='command')
        self.assertFalse(result['ok'])
        self.assertIs(result['sent'],False)
        self.assertFalse(result['armed'])
        self.assertEqual(result['stop']['action'],'hold_requested')
        self.assert_hold_only()

    def test_pause_revokes_old_controls_and_does_not_auto_resume(self):
        self.start(); self.arm()
        self.assertTrue(self.command('pause')['ok'])
        result = self.command('control', lease='test', sequence=1,
                              measurement_id='queued', capture_s=now(),
                              mode='XY_HOLD', delta=[.001, 0, 0])
        self.assertFalse(result['ok'])
        self.assert_hold_only()

    def test_input_watchdog_requests_hold(self):
        self.safety['watchdog_s'] = .05
        self.start(); self.arm()
        event = self.event(lambda e: e['kind'] == 'disarmed')
        self.assertEqual(event['reason'], 'input_timeout')
        self.assert_hold_only()

    def test_failed_hold_is_not_reported_as_success(self):
        self.start(); self.arm(); self.robot.fail_hold = True
        result = self.command('pause')
        self.assertFalse(result['ok'])
        self.assertEqual([x[0] for x in self.robot.calls], ['damped_stop'])
        self.assertEqual(result['stop']['action'], 'damped_stop_requested')
        self.assertFalse(self.command('arm',lease='retry')['ok'])

    def test_fault_keeps_manufacturer_fallback_and_revokes_control(self):
        self.start(); self.arm(); self.robot.fault = True
        event = self.event(lambda e: e['kind'] == 'disarmed')
        self.assertEqual(event['reason'], 'driver_fault')
        self.assertEqual([x[0] for x in self.robot.calls], ['damped_stop'])

    def test_readonly_pause_and_exit_send_nothing(self):
        self.start('read-only')
        self.command('pause')
        self.src.rows.put(None); self.thread.join(2)
        self.assertEqual([x[0] for x in self.robot.calls], ['close'])

    def test_parent_output_failure_uses_hold_with_healthy_feedback(self):
        self.start(); self.arm(); self.out.broken = True
        self.thread.join(2)
        self.assertFalse(self.thread.is_alive())
        self.assert_hold_only()

    def test_stale_can_uses_fallback_instead_of_replaying_stale_joint_targets(self):
        self.start(); self.arm(); self.robot.stale = True
        event = self.event(lambda e: e['kind'] == 'disarmed')
        self.assertEqual(event['stop']['action'], 'damped_stop_requested')
        self.assertEqual([x[0] for x in self.robot.calls], ['damped_stop'])

    def test_gesture_hold_freezes_once_then_preserves_explicit_recovery(self):
        self.start(); self.arm()
        for seq in (1,2):
            result=self.command('control',lease='test',sequence=seq,measurement_id=str(seq),
                                capture_s=now(),mode='HOLD',delta=[0,0,0])
            self.assertTrue(result['ok'])
            self.assertEqual(result['sent'],seq==1)
        self.assert_hold_only()
        time.sleep(.02)
        self.assertTrue(self.command('control',lease='test',sequence=3,measurement_id='3',
                                    capture_s=now(),mode='XY_HOLD',delta=[.001,0,0])['ok'])
        self.assertTrue(self.event(lambda e:e['kind']=='command')['sent'])
        self.assertEqual(self.robot.calls[-1][0], 'move')

    def control(self, seq, delta, mode='XY_HOLD'):
        return self.command('control', lease='test', sequence=seq,
                            measurement_id=str(seq), capture_s=now(), mode=mode, delta=delta)

    def test_stationary_xy_does_not_start_cartesian_motion(self):
        self.start(); self.arm()
        for seq in range(1, 5):
            result=self.control(seq, [0, 0, 0])
            self.assertTrue(result['ok'])
            self.assertFalse(result['sent'], 'zero input must not enter Cartesian mode')
            self.assertEqual(result['dispatch_reason'], 'unchanged_held_target')
            self.assertEqual(result['feedback_before']['xyz_m'], [.3, 0., .25])
        self.assertEqual(self.robot.calls, [])
        self.assertTrue(self.command('pause')['ok'])
        self.assert_hold_only()

    def test_zero_xy_after_hold_does_not_restart_or_repeat_hold(self):
        self.start(); self.arm()
        self.assertTrue(self.control(1, [0, 0, 0], 'HOLD')['ok'])
        self.assertFalse(self.control(2, [0, 0, 0])['sent'])
        self.assertFalse(self.control(3, [0, 0, 0], 'HOLD')['sent'])
        self.assert_hold_only()

    def test_zero_input_preserves_pending_cartesian_target(self):
        self.start(); self.arm()
        time.sleep(.02)
        # The robot has not reached the commanded position yet.
        self.robot.send=lambda target, may_send=lambda:True: self.robot.calls.append(('move', target))
        first=self.control(1, [.0001, 0, 0])
        sent_first=self.event(lambda e:e['kind']=='command')
        second=self.control(2, [0, 0, 0])
        sent_second=self.event(lambda e:e['kind']=='command')
        self.assertTrue(first['scheduled'] and second['scheduled'])
        self.assertFalse(first['sent'] or second['sent'])
        self.assertEqual(first['target'], second['target'])
        self.assertTrue(sent_first['sent'] and sent_second['sent'])
        self.assertLessEqual(sent_second['target']['xyz_m'][0],first['target']['xyz_m'][0]+1e-12)
        self.assertTrue(all(x[0]=='move' for x in self.robot.calls))

    def test_zero_xyz_still_allows_intended_gripper_command(self):
        self.safety['gripper_motion_enabled']=True
        self.start(); self.arm()
        time.sleep(.02)
        result=self.control(1, [0, 0, 0], 'Z_CLOSE')
        self.assertTrue(result['ok'] and result['scheduled'])
        self.assertFalse(result['sent'])
        result=self.event(lambda e:e['kind']=='command')
        self.assertTrue(result['sent'])
        self.assertLess(result['target']['width_m'], .06)

    def test_pause_log_preserves_feedback_before_hold(self):
        self.safety['watchdog_s']=.05
        def hold(fb):
            fb['xyz_m'][0]=.31
            return fb
        self.robot.hold=hold
        self.start(); self.arm()
        event=self.event(lambda e:e['kind']=='disarmed')
        self.assertEqual(event['trigger_feedback']['xyz_m'], [.3, 0., .25])
        self.assertEqual(event['planned_target']['xyz_m'], [.3, 0., .25])

    def test_following_drops_stale_input_without_motion_or_lease_loss(self):
        from test_target_following import POLICY
        self.safety['control_policy']=dict(POLICY)
        self.start();self.arm()
        result=self.command('control',lease='test',sequence=1,measurement_id='late',
                            capture_s=now()-1,mode='XY_HOLD',delta=[.001,0,0])
        self.assertTrue(result['ok'] and result['dropped'] and result['armed'])
        self.assertFalse(result['sent']);self.assertEqual(self.robot.calls,[])
        self.assertTrue(self.control(2,[0,0,0])['ok'])
        event=self.event(lambda e:e['kind']=='disarmed')
        self.assertEqual(event['reason'],'input_timeout')
        # Capture expiry first requests HOLD; receipt timeout later revokes
        # the lease and confirms HOLD again. Neither path sends motion.
        self.assertEqual([name for name,_ in self.robot.calls],['hold','hold'])


class StopPriorityTests(unittest.TestCase):
    def test_stop_invalidates_request_already_waiting_for_mode(self):
        inbox=CommandInbox();inbox.put({'op':'control'});inbox.get(0)
        self.assertTrue(inbox.active_motion_allowed())
        inbox.put({'op':'pause'})
        self.assertFalse(inbox.active_motion_allowed())

    def test_stop_overtakes_backlog_and_cancels_preexisting_arm(self):
        inbox=CommandInbox()
        inbox.put({'op':'control'})
        inbox.put({'op':'arm'})
        inbox.put({'op':'pause'})
        self.assertEqual(inbox.get(0),({'op':'pause'},False))
        self.assertEqual(inbox.get(0),({'op':'control'},True))
        self.assertEqual(inbox.get(0),({'op':'arm'},True))
        inbox.put({'op':'arm'})
        self.assertEqual(inbox.get(0),({'op':'arm'},False))
