import unittest
from collection.recording_gate import StartPose
from collection.timeline import config
from collection.robot_bridge import MockRobot

class StartTests(unittest.TestCase):
    def test_stationary_stale_shift_and_reset(self):
        _,s,k=config(True)
        p=StartPose(k['start_tolerance'],s)
        f=MockRobot().read()
        for i in range(70):p.observe(dict(f,source_s=i/100))
        self.assertTrue(p.check(.7,True)['ready'])
        self.assertFalse(p.check(.7)['ready'])
        p.target={'feedback':f}
        self.assertTrue(p.check(.7)['ready'])
        self.assertFalse(p.check(1.1)['ready'])
        p.observe(dict(f,source_s=.71,width_m=.02))
        self.assertFalse(p.check(.72)['ready'])
        for i in range(72,146):p.observe(dict(f,source_s=i/100,width_m=.02))
        self.assertFalse(p.check(1.46)['ready'])
        self.assertIn('width_m',p.check(1.46)['errors'])
        p.observe(dict(f,source_s=2.))
        self.assertFalse(p.check(2.,True)['ready'])
