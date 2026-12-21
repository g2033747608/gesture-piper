"""Exercise mode handover against delayed simulated status packets, without CAN."""
import math
import unittest
from types import SimpleNamespace

from collection.settings import settings
from collection.startup import run


class Bench:
    def __init__(self):
        self.safety = settings()
        self.startup = self.safety['startup']
        self.startup['home_gripper_width_m'] = .080
        self.q = list(self.startup['target_joint_deg'])
        self.t = 0.
        self.mode = 2
        self.teach = 2
        self.status = 0
        self.enabled = True
        self.firmware = self.safety['firmware']
        self.ignored_mode = None
        self.pending = None
        self.events = []
        self.raw = SimpleNamespace(last={})
        self.arm = SimpleNamespace(MotionCtrl_2=self.switch, JointCtrl=self.joints)

    def switch(self, mode, move_mode, speed, mit):
        self.events.append(('switch', mode, self.t))
        if (move_mode, speed, mit) != (1, self.startup['sdk_speed_percent'], 0):
            raise AssertionError('unexpected motion mode or speed')
        if mode != self.ignored_mode:
            self.pending = (mode, self.t + 2*self.startup['poll_s'])

    def joints(self, *millidegrees):
        self.events.append(('joints', self.mode, self.t))
        self.q = [v / 1000 for v in millidegrees]

    def hold(self, fb):
        self.events.append(('hold', self.mode, self.t))
        return fb

    def stop(self, fb, safety):
        self.events.append(('stop', self.mode, self.t))

    def read(self):
        if self.pending is not None and self.t >= self.pending[1]:
            self.mode, self.pending = self.pending[0], None
            self.events.append(('ack', self.mode, self.t))
        drives = [dict(low_fresh=True, high_fresh=True, speed_mrad_s=0, high_receipt_s=self.t)
                  for _ in self.q]
        device = dict(ctrl_mode=self.mode, mode_feed=1, arm_status=self.status, teach_status=self.teach,
                      status_source_s=self.t, firmware=self.firmware, firmware_matches=True,
                      motor_status_codes=[64 if self.enabled else 0]*6, drives=drives)
        return dict(device=device, fault=False, valid=True, source_s=self.t, enabled=self.mode==1,
                    motor_enabled=self.enabled, joint_rad=list(map(math.radians,self.q)), width_m=.072,
                    xyz_m=[.28,0,.31], rpy_rad=[0]*3)

    def sleep(self, dt):
        self.t += dt

    def home(self):
        station = dict(can=self.safety['can'],expected_firmware=self.firmware)
        self.safety['firmware'] = self.firmware
        return run(self, station, self.safety, lambda event:None, clock=lambda:self.t, sleep=self.sleep)

    def sequence(self):
        return [(event, mode) for event, mode, _ in self.events]


class HomeHandover(unittest.TestCase):
    def test_completed_teaching_observes_standby_and_can_before_joint_motion(self):
        bench = Bench()
        bench.q[0] += 1.
        result = bench.home()
        self.assertEqual(result['result'], 'initial_pose_ready', result)
        self.assertEqual(bench.sequence(), [('switch',0),('ack',0),('switch',1),('ack',1),('joints',1)])
        self.assertGreaterEqual(bench.events[0][2], bench.startup['preflight_s'])
        self.assertEqual(bench.q, bench.startup['target_joint_deg'])

    def test_joint_goal_already_met_still_acquires_can_for_gripper(self):
        for mode in (0, 2):
            with self.subTest(mode=mode):
                bench = Bench()
                bench.mode = mode
                result = bench.home()
                self.assertEqual(result['result'], 'initial_pose_ready', result)
                expected = [('switch',0),('ack',0)] if mode == 2 else []
                self.assertEqual(bench.sequence(), expected + [('switch',1),('ack',1)])

    def test_rejects_active_teaching_or_unverified_handover_before_writes(self):
        for key,value in [('teach',1), ('teach',3), ('teach',None), ('status',11),
                          ('enabled',False), ('firmware','S-V1.8-0')]:
            with self.subTest(key=key,value=value):
                bench = Bench()
                setattr(bench,key,value)
                self.assertEqual(bench.home()['result'], 'aborted')
                self.assertEqual(bench.events, [])

    def test_unacknowledged_mode_change_leaves_stationary_arm_in_previous_mode(self):
        for ignored in (0, 1):
            with self.subTest(ignored=ignored):
                bench = Bench()
                bench.q[0] += 1.
                bench.ignored_mode = ignored
                self.assertEqual(bench.home()['result'], 'aborted')
                expected = [('switch',0)] if ignored==0 else [('switch',0),('ack',0),('switch',1)]
                self.assertEqual(bench.sequence(), expected)
