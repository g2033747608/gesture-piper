from collection.settings import settings as loaded_settings
"""Simulated feedback proves the old pose box is optional; no hardware motion."""
import copy
import math
import unittest
from unittest.mock import Mock

from collection.motion_guard import Guard,validate_limits,trial_feedback,within
from collection.robot_bridge import PiperRobot,MotionNotSent
from collection.timeline import ROOT,config,read,now
from collection.settings import apply_trial
from collection.workspace import minimum_z,workspace_status


class WorkspaceModeTests(unittest.TestCase):
    def setUp(self):
        self.station,self.base,_=config()
        self.p=loaded_settings()
        self.p['gripper_motion_enabled']=False
        self.p.update(workspace_mode='table_floor_only',workspace_min_m=None,workspace_max_m=None)
        _,self.s=apply_trial(self.station,self.base,self.p)
        validate_limits(self.s)
        self.fb=copy.deepcopy(self.p['reference'])
        self.fb.update(valid=True,enabled=True,fault=False,source_s=10.,device=dict(
            firmware_matches=True,ctrl_mode=1,mode_feed=0,
            drives=[dict(high_fresh=True,low_fresh=True,high_receipt_s=10.,speed_mrad_s=0) for _ in range(6)]))
        self.g=Guard(self.s);self.g.arm(self.fb,10.,'test');self.seq=0

    def step(self,t,delta,mode,follow=True):
        self.seq+=1;self.fb['source_s']=t
        for d in self.fb['device']['drives']:d['high_receipt_s']=t
        result=self.g.plan(dict(lease='test',sequence=self.seq,measurement_id=str(self.seq),
            capture_s=t-.01,mode=mode,delta=delta),self.fb,t)
        if follow:self.fb['xyz_m']=list(result['xyz_m'])
        return result

    def test_each_axis_crosses_old_box_while_per_command_limit_remains(self):
        for axis,sign in ((0,1),(0,-1),(1,1),(1,-1),(2,1)):
            with self.subTest(axis=axis,sign=sign):
                self.setUp();start=self.fb['xyz_m'][:];last=start[:]
                delta=[0.,0.,0.];delta[axis]=sign*.004
                for n in range(1,81):
                    out=self.step(10+n*.02,delta,'XY_HOLD' if axis<2 else 'Z_OPEN')
                    self.assertLessEqual(math.dist(last,out['xyz_m']),min(self.s['max_step_m'],self.s['speed_m_s']*.02)+1e-10)
                    self.assertEqual(out['width_m'],self.p['reference']['width_m'])
                    self.assertNotIn('workspace_limited',self.g.regulation)
                    last=out['xyz_m'][:]
                self.assertGreater(abs(last[axis]-start[axis]),.03)

    def test_rearm_at_observed_old_z_overshoot_is_allowed(self):
        self.fb['xyz_m']=[.164728,-.007167,.271442]
        self.g.arm(self.fb,10.,'test')
        self.assertTrue(self.g.armed)

    def test_requested_twelve_cm_is_below_observed_pose_not_an_absolute_z(self):
        # Keep the previous 150/120 mm observation as an independent regression.
        old=copy.deepcopy(self.p)
        old.update(tool_drop_below_flange_m=.101863,table_clearance_m=.03)
        old.pop('clearance_observation',None)
        _,self.s=apply_trial(self.station,self.base,old);self.g=Guard(self.s)
        self.fb['xyz_m']=[.206912,.25917,.251863]
        self.g.arm(self.fb,10.,'test');start=self.fb['xyz_m'][2]
        for n in range(1,161):
            out=self.step(10+n*.05,[0,0,-.004],'Z_CLOSE')
            self.assertGreaterEqual(out['xyz_m'][2],.131863)
        self.assertAlmostEqual(start-out['xyz_m'][2],.12,places=9)
        self.assertAlmostEqual(.15-(start-out['xyz_m'][2]),.03,places=9)
        self.assertIn('table_clearance_limited',self.g.regulation)
        self.assertTrue(self.g.armed)

    def corrected_profile(self):
        p=copy.deepcopy(self.p)
        p.update(tool_drop_below_flange_m=.082061,table_clearance_m=.02,
            clearance_observation=dict(flange_xyz_m=[.207353,.258824,.132061],
                reported_lowest_point_clearance_m=.05,requested_additional_descent_m=.03,
                retained_table_clearance_m=.02,new_minimum_flange_z_m=.102061))
        return p

    def test_corrected_observation_allows_three_cm_then_clips_and_retreats(self):
        p=self.corrected_profile();_,self.s=apply_trial(self.station,self.base,p)
        self.g=Guard(self.s);self.fb['xyz_m']=p['clearance_observation']['flange_xyz_m'][:]
        self.g.arm(self.fb,10.,'test');last=self.fb['xyz_m'][:]
        for n in range(1,81):
            out=self.step(10+n*.05,[0,0,-.004],'Z_CLOSE')
            self.assertGreaterEqual(out['xyz_m'][2],.102061-1e-12)
            self.assertLessEqual(math.dist(last,out['xyz_m']),min(self.s['max_step_m'],self.s['speed_m_s']*.05)+1e-10)
            last=out['xyz_m'][:]
        self.assertAlmostEqual(out['xyz_m'][2],.102061)
        self.assertAlmostEqual(.132061-out['xyz_m'][2],.03)
        self.assertAlmostEqual(.05-(.132061-out['xyz_m'][2]),.02)
        self.assertIn('table_clearance_limited',self.g.regulation)
        self.assertTrue(self.g.armed)
        out=self.step(14.05,[0,0,.004],'Z_OPEN')
        self.assertGreater(out['xyz_m'][2],.102061)

    def test_configured_floor_has_no_hidden_twenty_mm_minimum(self):
        p=self.corrected_profile()
        p['table_clearance_m']=.019
        _,s=apply_trial(self.station,self.base,p);validate_limits(s)
        self.assertAlmostEqual(minimum_z(s),p['tool_drop_below_flange_m']+.019)
        # Historical observation is evidence, not an additional executable cap.
        p.pop('clearance_observation')
        _,s2=apply_trial(self.station,self.base,p)
        self.assertEqual(minimum_z(s2),minimum_z(s))
        for key,value in [('table_clearance_m',-.01),('tool_drop_below_flange_m',float('nan'))]:
            with self.subTest(key=key),self.assertRaises(ValueError):
                apply_trial(self.station,self.base,dict(p,**{key:value}))

    def test_legacy_profile_also_uses_configured_clearance(self):
        from test_reference_policy import profile_and_feedback
        p,_=profile_and_feedback()
        _,s=apply_trial(self.station,self.base,dict(p,table_clearance_m=.02))
        self.assertAlmostEqual(minimum_z(s),p['tool_drop_below_flange_m']+.02)

    def test_table_floor_clips_downward_and_allows_upward_retreat(self):
        floor=minimum_z(self.s);self.fb['xyz_m'][2]=floor+.00001
        self.g.arm(self.fb,10.,'test')
        out=self.step(10.05,[0,0,-.004],'Z_CLOSE')
        self.assertEqual(out['xyz_m'][2],floor)
        self.assertIn('table_clearance_limited',self.g.regulation)
        out=self.step(10.10,[0,0,.004],'Z_OPEN')
        self.assertGreater(out['xyz_m'][2],floor)
        self.fb['xyz_m'][2]=floor-.00001
        with self.assertRaises(ValueError):self.g.arm(self.fb,10.10,'test')

    def test_unknown_hand_hold_discards_lead_without_changing_width(self):
        self.step(10.05,[.004,0,0],'XY_HOLD',follow=False)
        self.assertGreater(self.g.xyz[0],self.fb['xyz_m'][0])
        held=self.step(10.10,[0,0,0],'HOLD')
        self.assertEqual(held['xyz_m'],self.fb['xyz_m'])
        self.assertEqual(self.g.follower.velocity,[0,0,0])
        self.assertEqual(held['width_m'],self.p['reference']['width_m'])

    def test_watchdog_feedback_loss_and_physical_joints_still_stop(self):
        with self.assertRaisesRegex(ValueError,'输入过期'):self.step(10.26,[0,0,0],'HOLD')
        self.fb['valid']=False
        with self.assertRaises(ValueError):self.g.check_feedback(self.fb,10.26)
        self.fb['valid']=True
        for i,pair in enumerate(self.p['joint_limits_rad']):
            bad=copy.deepcopy(self.fb);bad['joint_rad'][i]=pair[1]+.0001
            with self.subTest(joint=i),self.assertRaises(ValueError):trial_feedback(bad,self.s)

    def test_slow_follower_still_stalls_instead_of_accumulating_targets(self):
        raised=False
        for n in range(1,80):
            try:self.step(10+n*.02,[.004,0,0],'XY_HOLD',follow=False)
            except ValueError as exc:
                self.assertIn('跟随停滞',str(exc));raised=True;break
            self.assertLessEqual(math.dist(self.g.xyz,self.fb['xyz_m']),self.s['control_policy']['target_lead_m']+1e-10)
        self.assertTrue(raised)

    def test_floor_only_is_explicit_and_rejected_for_legacy_and_production(self):
        for changes in (dict(kind='bounded_cartesian_trial_v2'),dict(workspace_mode='typo'),
                        dict(workspace_min_m=[.1,-.1,.25]),dict(workspace_mode='bounded')):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                apply_trial(self.station,self.base,dict(self.p,**changes))
        _,mock,_=config(True)
        mock.update(workspace_mode='table_floor_only',workspace_min_m=None,workspace_max_m=None)
        with self.assertRaises(ValueError):validate_limits(mock)

    def test_each_joint_obeys_the_configured_physical_range(self):
        for i in range(6):
            fb=copy.deepcopy(self.fb)
            fb['joint_rad'][i]=self.p['joint_limits_rad'][i][1]+.01
            with self.subTest(joint=i),self.assertRaises(ValueError):trial_feedback(fb,self.s)
            p=copy.deepcopy(self.p);p['joint_limits_rad'][i]=[1.,-1.]
            with self.assertRaises(ValueError):apply_trial(self.station,self.base,p)

    def test_final_sdk_boundary_accepts_old_box_crossing_but_rejects_floor(self):
        r=object.__new__(PiperRobot);r.arm=Mock();r.safety=self.s
        r._cartesian_mode_configured=0
        self.fb['xyz_m'][0]+=.06;self.fb['source_s']=now()
        r.read=Mock(return_value=self.fb)
        target={k:copy.deepcopy(self.fb[k]) for k in ('xyz_m','rpy_rad','width_m')}
        target['xyz_m'][0]+=.0001
        self.assertTrue(r.send(target));r.arm.EndPoseCtrl.assert_called_once()
        target['xyz_m'][2]=minimum_z(self.s)-.00001
        with self.assertRaises(MotionNotSent):r.send(target)
        r.arm.EndPoseCtrl.assert_called_once()
        r.arm.DisableArm.assert_not_called();r.arm.GripperCtrl.assert_not_called()

    def test_limits_display_and_nonfinite_positions_do_not_lie(self):
        info=workspace_status(self.s)
        self.assertIsNone(info['axis_half_span_mm'])
        self.assertEqual(info['minimum_flange_z_mm'],round(minimum_z(self.s)*1000,3))
        for bad in ([float('nan'),0,.3],[0,0,float('inf')]):
            with self.assertRaises(ValueError):within(bad,self.s)


if __name__=='__main__':unittest.main()
