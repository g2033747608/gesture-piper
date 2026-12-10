import unittest
from collection.motion_guard import Guard
from collection.robot_bridge import MockRobot
from collection.timeline import config

class MotionTests(unittest.TestCase):
    def setUp(self):
        self.s=config(True)[1]
        self.guard=Guard(self.s)
        self.fb=MockRobot().read()
        self.t=self.fb['source_s']
        self.guard.arm(self.fb,self.t,'session')

    def cmd(self,mode='XY_HOLD',delta=(.004,0,0),**values):
        d=dict(mode=mode,delta=delta,lease='session',capture_s=self.t,sequence=1,measurement_id='m')
        return dict(d,**values)

    def test_bounded_delta_and_hold(self):
        g=self.guard
        target=g.plan(self.cmd(),self.fb,self.t+.04)
        self.assertAlmostEqual(target['xyz_m'][0],.301)
        self.assertEqual(target['width_m'],.06)
        target=g.plan(self.cmd('Z_CLOSE',[0,0,0],sequence=2),self.fb,self.t+.08)
        self.assertLess(target['width_m'],.06)

    def test_rejects_mismatches_and_stale_input(self):
        for change in [dict(lease='old'),dict(capture_s=self.t-1),dict(delta=[0,float('nan'),0]),
                       dict(mode='Z_OPEN'),dict(mode='HOLD'),dict(sequence=0)]:
            with self.subTest(change=change),self.assertRaises(ValueError):
                self.guard.plan(self.cmd(**change),self.fb,self.t+.04)
        with self.assertRaises(ValueError):
            self.guard.plan(self.cmd(),dict(self.fb,fault=True),self.t)
        with self.assertRaises(ValueError):
            self.guard.plan(self.cmd(),self.fb,self.t+.3)

    def test_workspace_table_and_tracking(self):
        self.s['table_z_m']=.195
        with self.assertRaises(ValueError):self.guard.plan(self.cmd(),self.fb,self.t+.01)
        self.s['table_z_m']=0.
        with self.assertRaises(ValueError):
            self.guard.plan(self.cmd(),dict(self.fb,xyz_m=[.32,0,.25]),self.t+.01)
