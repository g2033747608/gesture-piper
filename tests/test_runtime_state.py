import unittest
from collection.runtime_state import RuntimeState
from collection.stop import feedback_rejection

class RuntimeStateTests(unittest.TestCase):
    def test_motor_enable_does_not_imply_control_or_startup_ready(self):
        state=RuntimeState('enabling')
        fb=dict(motor_enabled=True,control_mode_ready=False,enabled=False,fault=False)
        result=state.snapshot(fb)
        self.assertTrue(result['motor_enabled']);self.assertFalse(result['control_mode_ready']);self.assertFalse(result['teleop_ready'])
    def test_ready_requires_completed_startup_and_live_device(self):
        state=RuntimeState('ready');fb=dict(enabled=True,fault=False)
        self.assertFalse(state.snapshot(fb)['teleop_ready'])
        state.initialized=True;self.assertTrue(state.snapshot(fb)['teleop_ready'])
        fb['fault']=True;self.assertFalse(state.snapshot(fb)['teleop_ready'])
    def test_specific_fault_reason_is_not_lost(self):
        safety=dict(max_feedback_age_s=.15)
        fb=dict(valid=True,enabled=True,fault=False,source_s=10.)
        self.assertEqual(feedback_rejection(fb,11.,safety),('feedback_expired',False))
        self.assertEqual(feedback_rejection(dict(fb,fault=True),10.,safety),('driver_fault',True))
        self.assertEqual(feedback_rejection(dict(fb,enabled=False,motor_enabled=True),10.,safety),('control_mode_not_ready',False))
