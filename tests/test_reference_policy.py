import copy
import math
import unittest
from collection.motion_guard import Guard,validate_limits,trial_feedback
from collection.settings import apply_trial
from collection.timeline import config,now


def profile_and_feedback():
    fb={'valid':True,'enabled':True,'fault':False,'source_s':now(),
        'xyz_m':[.1675,.018,.2658],'rpy_rad':[-2.96,.91,-2.75],
        'joint_rad':[.06,.873,-.524,.228,.394,-.412],'width_m':.0986,
        'device':{'firmware_matches':True,'ctrl_mode':1,'mode_feed':1,
                  'drives':[{'high_fresh':True,'low_fresh':True,'speed_mrad_s':0} for _ in range(6)]}}
    profile={'kind':'bounded_cartesian_trial_v1','can':'can1','firmware':'S-V1.9-0',
        'onsite_confirmed':True,'reference':{k:fb[k] for k in ['xyz_m','rpy_rad','joint_rad','width_m']},
        'workspace_min_m':[v-.002 for v in fb['xyz_m']],
        'workspace_max_m':[v+.002 for v in fb['xyz_m']],
        'table_z_m':0.,'tool_drop_below_flange_m':.17,
        'joint_limits_rad':[[math.radians(a),math.radians(b)] for a,b in
                            [(-150,150),(0,180),(-170,0),(-100,100),(-70,70),(-180,180)]],
        'tool_id':'test-follower','camera_mount':'wrist (test fixture)'}
    profile.update(workspace_mode='bounded',speed_m_s=.001,max_step_m=.0001,sdk_speed_percent=1,
        max_tracking_error_m=.003,max_motor_speed_mrad_s=200,max_joint_delta_rad=math.radians(6),
        max_orientation_error_rad=math.radians(2),table_clearance_m=.03)
    return profile,fb


class TrialTests(unittest.TestCase):
    def setup_profile(self):
        station,safety,_=config();safety['gripper_motion_enabled']=False;p,fb=profile_and_feedback()
        station,safety=apply_trial(station,safety,p)
        return station,safety,p,fb

    def test_does_not_mark_production_commissioned_or_invent_calibration(self):
        station,s,p,fb=self.setup_profile()
        self.assertFalse(s['commissioned']);self.assertIsNone(station['calibration_id'])
        validate_limits(s);Guard(s).arm(fb,fb['source_s'],'lease')
        self.assertIsNone(config()[1]['workspace_min_m'])

    def test_missing_site_confirmation_wrong_can_and_large_range_rejected(self):
        station,s,_=config();p,_=profile_and_feedback()
        for key,value in [('onsite_confirmed',False),('can','can0'),('workspace_max_m',[.16,.02,.27])]:
            with self.subTest(key=key),self.assertRaises(ValueError):
                apply_trial(station,s,dict(p,**{key:value}))

    def test_configured_speed_and_joint_thresholds_replace_legacy_caps(self):
        station,s,p,fb=self.setup_profile()
        p.update(speed_m_s=.005,max_step_m=.0005,sdk_speed_percent=5,max_joint_delta_rad=1.)
        _,updated=apply_trial(station,s,p);validate_limits(updated)
        self.assertEqual(updated['trial']['max_joint_delta_rad'],1.)
        self.assertEqual(updated['speed_m_s'],.005)

    def test_open_close_intents_keep_width_unchanged(self):
        _,s,_,fb=self.setup_profile();g=Guard(s);t=fb['source_s'];g.arm(fb,t,'lease')
        for seq,mode in enumerate(['Z_OPEN','Z_CLOSE'],1):
            target=g.plan(dict(lease='lease',sequence=seq,measurement_id=str(seq),capture_s=t,
                              mode=mode,delta=[0,0,.0001]),fb,t+seq*.04)
            self.assertEqual(target['width_m'],.0986)

    def test_new_gripper_lower_and_command_upper_limits(self):
        _,s,_=config(True);s.update(gripper_min_m=.05,gripper_command_max_m=.065)
        from collection.robot_bridge import MockRobot
        fb=MockRobot().read();fb['width_m']=.0501;t=fb['source_s'];g=Guard(s);g.arm(fb,t,'x')
        target=g.plan(dict(lease='x',sequence=1,measurement_id='a',capture_s=t,mode='Z_CLOSE',delta=[0,0,0]),fb,t+.04)
        self.assertEqual(target['width_m'],.05)
        fb['width_m']=.0649;g.arm(fb,t,'y')
        target=g.plan(dict(lease='y',sequence=1,measurement_id='b',capture_s=t,mode='Z_OPEN',delta=[0,0,0]),fb,t+.04)
        self.assertEqual(target['width_m'],.065)

    def test_wrong_joint_branch_width_drift_and_stale_drive_rejected(self):
        _,s,_,original=self.setup_profile()
        for case in ('joint','width','drive','speed','orientation'):
            fb=copy.deepcopy(original)
            if case=='joint':fb['joint_rad'][3]+=.2
            if case=='width':fb['width_m']-=.001
            if case=='drive':fb['device']['drives'][0]['high_fresh']=False
            if case=='speed':fb['device']['drives'][0]['speed_mrad_s']=201
            if case=='orientation':fb['rpy_rad'][0]+=.1
            with self.subTest(case=case),self.assertRaises(ValueError):trial_feedback(fb,s)

    def test_only_configured_cartesian_mode_is_allowed(self):
        _,s,_,fb=self.setup_profile()
        fb['device']['mode_feed']=0;trial_feedback(fb,s)
        fb['device']['mode_feed']=2
        with self.assertRaises(ValueError):trial_feedback(fb,s)

    def test_reviewed_profile_speed_remains_bounded(self):
        station,s,_=config();p,fb=profile_and_feedback()
        p.update(speed_m_s=.001,max_step_m=.0001)
        _,applied=apply_trial(station,s,p);validate_limits(applied)
        self.assertEqual(applied['speed_m_s'],.001)
        p['speed_m_s']=.005
        _,updated=apply_trial(station,s,p)
        self.assertEqual(updated['speed_m_s'],.005)

    def visible_profile(self):
        station,safety,_=config();p,fb=profile_and_feedback()
        p.update(kind='bounded_cartesian_trial_v2',speed_m_s=.01,max_step_m=.0005,
                 workspace_min_m=[v-r for v,r in zip(fb['xyz_m'],[.01,.01,.005])],
                 workspace_max_m=[v+r for v,r in zip(fb['xyz_m'],[.01,.01,.005])])
        return station,safety,p,fb

    def test_visible_trial_moves_5mm_over_half_second_with_fixed_tool(self):
        station,s,p,fb=self.visible_profile();_,s=apply_trial(station,s,p)
        validate_limits(s);g=Guard(s);t=fb['source_s'];g.arm(fb,t,'visible')
        start=fb['xyz_m'][0]
        for seq in range(1,11):
            current=t+seq*.05;fb['source_s']=current
            target=g.plan(dict(lease='visible',sequence=seq,measurement_id=str(seq),
                capture_s=current-.05,mode='XY_HOLD',delta=[.004,0,0]),fb,current)
            self.assertLessEqual(target['xyz_m'][0]-fb['xyz_m'][0],.0005+1e-12)
            self.assertEqual(target['width_m'],fb['width_m'])
            self.assertEqual(target['rpy_rad'],fb['rpy_rad'])
            fb['xyz_m']=target['xyz_m']
        self.assertAlmostEqual(fb['xyz_m'][0]-start,.005)
        self.assertFalse(s['commissioned'])
        self.assertEqual(s['sdk_speed_percent'],1)

    def test_visible_trial_never_catches_up_a_long_request_gap(self):
        station,s,p,fb=self.visible_profile();_,s=apply_trial(station,s,p)
        g=Guard(s);t=fb['source_s'];g.arm(fb,t,'visible');fb['source_s']=t+.2
        target=g.plan(dict(lease='visible',sequence=1,measurement_id='a',
            capture_s=t+.18,mode='XY_HOLD',delta=[.004,0,0]),fb,t+.2)
        self.assertAlmostEqual(target['xyz_m'][0]-fb['xyz_m'][0],.0005)

    def test_visible_profile_requires_confirmation_and_valid_bounds(self):
        station,s,p,fb=self.visible_profile()
        cases=[dict(onsite_confirmed=False),dict(speed_m_s=-1),dict(max_step_m=float('inf')),
               dict(workspace_max_m=[p['workspace_min_m'][0],*p['workspace_max_m'][1:]])]
        for change in cases:
            with self.subTest(change=change),self.assertRaises(ValueError):
                apply_trial(station,s,dict(p,**change))

    def test_runtime_enforces_configured_speed_and_input_age(self):
        station,s,p,fb=self.visible_profile();_,s=apply_trial(station,s,p)
        bad=copy.deepcopy(fb);bad['device']['drives'][5]['speed_mrad_s']=201
        with self.assertRaises(ValueError):trial_feedback(bad,s)
        g=Guard(s);t=fb['source_s'];g.arm(fb,t,'visible');fb['source_s']=t+.05
        with self.assertRaisesRegex(ValueError,'输入过期'):
            g.plan(dict(lease='visible',sequence=1,measurement_id='a',capture_s=t-.11,
                        mode='XY_HOLD',delta=[.004,0,0]),fb,t+.05)

    def test_explicit_300mrad_stage_accepts_observed_peak_but_rejects_above_ceiling(self):
        station,s,p,fb=self.visible_profile();p['max_motor_speed_mrad_s']=300
        _,s=apply_trial(station,s,p);validate_limits(s)
        fb['device']['drives'][3]['speed_mrad_s']=270
        trial_feedback(fb,s)
        fb['device']['drives'][3]['speed_mrad_s']=301
        with self.assertRaisesRegex(ValueError,'0.301 rad/s'):trial_feedback(fb,s)
        p['max_motor_speed_mrad_s']=301
        _,expanded=apply_trial(station,config()[1],p)
        trial_feedback(fb,expanded)

    def test_legacy_fixture_uses_its_configured_motor_speed(self):
        station,s,_=config();p,fb=profile_and_feedback()
        p['max_motor_speed_mrad_s']=201
        _,s=apply_trial(station,s,p)
        fb['device']['drives'][0]['speed_mrad_s']=201;trial_feedback(fb,s)
        fb['device']['drives'][0]['speed_mrad_s']=202
        with self.assertRaises(ValueError):trial_feedback(fb,s)

    def test_following_profile_keeps_physical_limits_without_six_degree_cage(self):
        from test_target_following import POLICY
        station,s,p,fb=self.visible_profile()
        p.update(kind='following_trial_v3',max_joint_delta_rad=None,max_motor_speed_mrad_s=600,control_policy=dict(POLICY))
        _,s=apply_trial(station,s,p);validate_limits(s)
        self.assertIsNone(s['trial']['max_joint_delta_rad'])
        fb['joint_rad'][3]+=.2;trial_feedback(fb,s)
        fb['joint_rad'][3]=2.
        with self.assertRaises(ValueError):trial_feedback(fb,s)
        for change in (dict(speed_confirm_s=.2),dict(target_lead_m=.009),dict(speed_hard_mrad_s=200)):
            bad=copy.deepcopy(s);bad['control_policy'].update(change)
            with self.assertRaises(ValueError):validate_limits(bad)

    def test_following_speed_monitor_is_used_with_live_trial_feedback(self):
        from test_target_following import POLICY
        station,s,p,fb=self.visible_profile();p.update(kind='following_trial_v3',max_joint_delta_rad=None,
            max_motor_speed_mrad_s=600,control_policy=dict(POLICY))
        _,s=apply_trial(station,s,p);t=fb['source_s']
        for d in fb['device']['drives']:d['high_receipt_s']=t
        g=Guard(s);g.arm(fb,t,'test')
        for n in range(1,7):
            current=t+n*.01;fb['source_s']=current
            for d in fb['device']['drives']:d['high_receipt_s']=current
            fb['device']['drives'][3]['speed_mrad_s']=410
            if n<6:g.check_feedback(fb,current)
            else:
                with self.assertRaisesRegex(ValueError,'持续超速'):g.check_feedback(fb,current)

    def test_trial_cannot_record_or_teach_a_production_start_pose(self):
        from collection.service import Station
        station=object.__new__(Station)
        station.safety=self.setup_profile()[1]
        station.engineering_recording=False
        for operation in ('start','teach'):
            with self.subTest(operation=operation),self.assertRaisesRegex(ValueError,'正式录制尚未验收'):
                station.op(operation,{})

    def test_old_profile_switch_is_not_part_of_daily_entry(self):
        import inspect
        from collection.service import Station
        self.assertNotIn('trial_profile',inspect.signature(Station).parameters)


if __name__=='__main__':unittest.main()
