"""Hardware-free tests of probable contact, release and retained preload."""
import copy
import unittest
from collection.gripper_control import GripperControl,validate_gripper_policy
from collection.settings import settings


class GripperTests(unittest.TestCase):
    def setUp(self):
        self.s=settings();self.g=GripperControl(self.s);self.t=10.
        self.fb=dict(source_s=self.t,width_m=.06,device=dict(gripper_effort_raw=0))
        self.g.arm(self.fb,self.t)

    def tick(self,width=None,torque=0,fresh=True):
        self.t+=.02
        if width is not None:self.fb['width_m']=width
        if fresh:self.fb['source_s']=self.t
        self.fb['device']['gripper_effort_raw']=torque
        return self.g.step(self.fb,self.t,.02)

    def close_against(self,width,torque=130):
        self.fb['width_m']=width;self.g.arm(self.fb,self.t)
        self.g.select('Z_CLOSE',self.fb,self.t)
        for _ in range(40):self.tick(width,torque)

    def test_rate_limit_independent_of_input_cadence(self):
        self.g.select('Z_CLOSE',self.fb,self.t)
        last=.06
        for _ in range(60):
            out=self.tick(last)
            self.assertAlmostEqual(last-out,.006*.02)
            last=out

    def test_contact_latches_bounded_preload(self):
        self.close_against(.04)
        self.assertEqual(self.g.state,'contact_hold')
        self.assertGreaterEqual(self.g.width,.038)
        self.assertLessEqual(self.g.width,.0395)
        target=self.g.width
        for _ in range(30):self.assertEqual(self.tick(.04,130),target)

    def test_low_torque_never_confirms_and_lead_is_bounded(self):
        self.close_against(.04,0)
        self.assertEqual(self.g.state,'closing')
        self.assertGreaterEqual(self.g.width,.038)

    def test_contact_requires_stable_width(self):
        self.g.select('Z_CLOSE',self.fb,self.t)
        for _ in range(40):
            # Jaw still moving: high torque alone cannot confirm.
            self.tick(self.g.width+.001,130)
        self.assertEqual(self.g.state,'closing')

    def test_cached_packet_cannot_confirm(self):
        self.fb['width_m']=.04;self.g.arm(self.fb,self.t)
        self.g.select('Z_CLOSE',self.fb,self.t)
        for _ in range(8):self.tick(.04,130)
        for _ in range(6):self.tick(.04,130,fresh=False)
        self.assertEqual(self.g.state,'closing')
        with self.assertRaisesRegex(ValueError,'过期'):
            for _ in range(10):self.tick(.04,130,fresh=False)

    def test_stable_contact_outside_old_size_window_automatically_holds(self):
        self.close_against(.0509,310)
        self.assertEqual(self.g.state,'contact_hold')
        self.assertTrue(self.g.fields()['gripper_hold'])
        self.assertGreaterEqual(self.g.width,.0509-self.s['gripper_policy']['max_target_lead_m'])
        self.assertLessEqual(self.g.width,.0509-self.s['gripper_policy']['contact_gap_m'])

    def test_open_jaw_without_resistance_does_not_latch_at_old_failure_width(self):
        self.close_against(.0509,0)
        self.assertEqual(self.g.state,'closing')
        self.assertFalse(self.g.fields()['gripper_hold'])

    def test_empty_jaw_reaches_minimum_without_false_contact(self):
        minimum = self.s['gripper_min_m']
        self.fb['width_m']=minimum+.001;self.g.arm(self.fb,self.t)
        self.g.select('Z_CLOSE',self.fb,self.t)
        for _ in range(30):self.tick(self.g.width)
        self.assertEqual(self.g.state,'empty_limit');self.assertEqual(self.g.width,minimum)

    def test_hold_rearm_and_xy_preserve_contact_until_explicit_open(self):
        self.close_against(.04);latched=self.g.width
        self.g.hold(self.fb,self.t);self.assertEqual(self.g.width,latched)
        self.fb['device']['gripper_hold_target_m']=latched
        self.g.arm(self.fb,self.t)
        for mode in ('XY_HOLD','Z_CLOSE'):
            self.g.select(mode,self.fb,self.t)
            self.assertEqual(self.tick(.04),latched)
            self.assertTrue(self.g.fields()['gripper_hold'])
        # A transient palm during a gesture switch keeps the preloaded target.
        for _ in range(8):
            self.g.select('Z_OPEN',self.fb,self.t)
            self.assertEqual(self.tick(.04),latched)
        self.g.select('XY_HOLD',self.fb,self.t)
        for _ in range(27):
            self.g.select('Z_OPEN',self.fb,self.t)
            self.tick(.04)
        self.assertGreater(self.g.width,.04)
        self.assertFalse(self.g.fields()['gripper_hold'])

    def test_neutral_mode_stops_unconfirmed_closing_once(self):
        self.g.select('Z_CLOSE',self.fb,self.t);self.tick(.06)
        self.g.select('XY_HOLD',self.fb,self.t)
        self.assertEqual(self.tick(.06),.06);self.assertTrue(self.g.write)
        self.tick(.06);self.assertFalse(self.g.write)

    def test_opening_does_not_close_jaw_already_above_command_max(self):
        self.fb['width_m']=.0986;self.g.arm(self.fb,self.t)
        self.g.select('Z_OPEN',self.fb,self.t)
        self.assertEqual(self.tick(.0986),.0986)

    def test_closing_does_not_open_jaw_already_below_minimum(self):
        below_minimum = self.s['gripper_min_m']-.005
        self.fb['width_m']=below_minimum;self.g.arm(self.fb,self.t)
        self.g.select('Z_CLOSE',self.fb,self.t)
        self.assertEqual(self.tick(below_minimum),below_minimum)

    def test_close_timeout_does_not_report_success(self):
        self.s['gripper_policy']['close_timeout_s']=.2
        self.g.select('Z_CLOSE',self.fb,self.t)
        with self.assertRaisesRegex(ValueError,'超时'):
            for _ in range(30):self.tick(.06)

    def test_disabled_gripper_does_not_write(self):
        self.s['gripper_motion_enabled']=False
        self.g.select('Z_CLOSE',self.fb,self.t)
        self.assertEqual(self.tick(),.06);self.assertFalse(self.g.fields()['gripper_write'])

    def test_invalid_contact_policy_rejected(self):
        for key,value in [('object_width_m',0),('contact_effort_raw',self.s['gripper_effort_raw']+1),
                          ('contact_confirm_s',13),('contact_gap_m',.003),('contact_still_m',True)]:
            s=copy.deepcopy(self.s);s['gripper_policy'][key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):validate_gripper_policy(s)
