from collection.settings import settings as loaded_settings
"""Offline target-generation checks, not a claim of measured robot speed."""
import copy
import math
import unittest

from collection.motion_guard import Guard, InputDropped, validate_limits
from collection.timeline import ROOT, config, read
from collection.settings import apply_trial


class Speed50Tests(unittest.TestCase):
    def setup_trial(self):
        station,base,_=config()
        self.profile=loaded_settings()
        self.profile['gripper_motion_enabled']=False
        # Explicit historical fixture: operator config may move to a faster profile.
        self.profile.update(speed_m_s=.05,max_step_m=.001,sdk_speed_percent=5,max_tracking_error_m=.008)
        self.profile['control_policy'].update(target_lead_m=.002,command_accel_m_s2=.05,
            stall_timeout_s=1.,speed_soft_mrad_s=300,speed_hard_mrad_s=600,speed_confirm_s=.05)
        # Preserve coverage for the optional bounded profile as well as the new default.
        ref=self.profile['reference']['xyz_m']
        self.profile.update(workspace_mode='bounded',
            workspace_min_m=[v-r for v,r in zip(ref,[.02,.02,.01])],
            workspace_max_m=[v+r for v,r in zip(ref,[.02,.02,.01])])
        _,self.s=apply_trial(station,base,self.profile)
        validate_limits(self.s)
        self.fb=copy.deepcopy(self.profile['reference'])
        self.fb.update(valid=True,enabled=True,fault=False,source_s=10.,device=dict(
            firmware_matches=True,ctrl_mode=1,mode_feed=1,
            drives=[dict(high_fresh=True,low_fresh=True,high_receipt_s=10.,speed_mrad_s=0) for _ in range(6)]))
        self.fb['xyz_m'][0]=self.s['workspace_min_m'][0]+.001
        self.g=Guard(self.s);self.g.arm(self.fb,10.,'test');self.seq=0

    def step(self,t,delta,follow=True,capture=None):
        self.seq+=1;self.fb['source_s']=t
        for d in self.fb['device']['drives']:d['high_receipt_s']=t
        result=self.g.plan(dict(lease='test',sequence=self.seq,measurement_id=str(self.seq),
            capture_s=t-.01 if capture is None else capture,mode='XY_HOLD',delta=delta),self.fb,t)
        if follow:self.fb['xyz_m']=list(result['xyz_m'])
        return result

    def test_requested_profile_loads_and_keeps_non_speed_protections(self):
        self.setup_trial()
        self.assertEqual(self.s['sdk_speed_percent'],5)
        self.assertEqual(self.s['control_policy']['target_lead_m'],.002)
        self.assertEqual(self.s['max_tracking_error_m'],.008)
        self.assertFalse(self.s['gripper_motion_enabled'])
        self.assertFalse(self.s['commissioned'])
        self.assertEqual(self.s['workspace_min_m'],self.profile['workspace_min_m'])

    def test_rate_and_one_mm_cap_at_different_input_cadences(self):
        for dt,count in [(.01,120),(.02,60),(.05,30)]:
            with self.subTest(dt=dt):
                self.setup_trial();last=self.fb['xyz_m'][:]
                for n in range(1,count+1):
                    target=self.step(10+n*dt,[.004,0,0])
                    distance=math.dist(last,target['xyz_m'])
                    self.assertLessEqual(distance,min(.001,.05*dt)+1e-10)
                    if n==1:self.assertLessEqual(distance,.05*dt*dt+1e-10)
                    last=target['xyz_m'][:]
                self.assertAlmostEqual(distance,min(.001,.05*dt),places=9)

    def test_profile_accepts_configured_values_without_old_program_ceiling(self):
        self.setup_trial();station,base,_=config()
        for change in (dict(speed_m_s=.06),dict(max_step_m=.002),dict(sdk_speed_percent=6)):
            _,updated=apply_trial(station,base,dict(self.profile,**change))
            validate_limits(updated)
            for k,value in change.items():self.assertEqual(updated[k],value)
        for change in (dict(speed_m_s=0),dict(max_step_m=float('nan')),dict(sdk_speed_percent=101)):
            with self.subTest(change=change),self.assertRaises(ValueError):
                apply_trial(station,base,dict(self.profile,**change))

    def test_network_gap_never_spends_missing_time_as_large_displacement(self):
        self.setup_trial()
        for n in range(1,10):self.step(10+n*.02,[.004,0,0])
        previous=self.g.xyz[:]
        target=self.step(10.38,[.004,0,0])
        self.assertLessEqual(math.dist(previous,target['xyz_m']),.001+1e-10)
        held=self.step(10.40,[0,0,0])
        self.assertEqual(held['xyz_m'],target['xyz_m'])

    def test_slow_follower_is_still_limited_to_two_mm_lead(self):
        self.setup_trial()
        for n in range(1,61):
            self.fb['xyz_m'][0]+=.00004  # Only 2 mm/s actual progression.
            target=self.step(10+n*.02,[.004,0,0],follow=False)
            self.assertLessEqual(math.dist(target['xyz_m'],self.fb['xyz_m']),.002+1e-10)

    def test_workspace_edge_retreat_and_fixed_gripper_are_preserved(self):
        self.setup_trial();self.fb['xyz_m'][0]=self.s['workspace_max_m'][0]-.00001
        self.g.arm(self.fb,10.,'test');width=self.fb['width_m']
        target=self.step(10.05,[.004,0,0]);self.assertEqual(target['xyz_m'][0],self.s['workspace_max_m'][0])
        target=self.step(10.10,[-.004,0,0]);self.assertLess(target['xyz_m'][0],self.s['workspace_max_m'][0])
        self.assertEqual(target['width_m'],width)

    def test_stale_input_and_watchdog_do_not_get_longer_at_higher_speed(self):
        self.setup_trial()
        with self.assertRaises(InputDropped):self.step(10.20,[.004,0,0],capture=10.01)
        self.assertEqual(self.g.last,10.)
        with self.assertRaisesRegex(ValueError,'输入过期'):self.step(10.26,[.004,0,0])

    def test_joint_speed_protection_is_not_increased(self):
        self.setup_trial();self.fb['device']['drives'][3]['speed_mrad_s']=601
        with self.assertRaises(ValueError):self.step(10.02,[.004,0,0])
        self.setup_trial();self.fb['device']['drives'][3]['speed_mrad_s']=410
        for n in range(1,6):self.step(10+n*.01,[0,0,0])
        with self.assertRaisesRegex(ValueError,'持续超速'):self.step(10.06,[0,0,0])


if __name__=='__main__':unittest.main()
