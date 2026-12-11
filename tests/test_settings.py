import copy
import unittest
from collection.settings import settings,validate_settings
from collection.timeline import config
from collection.settings import apply_trial
from collection.motion_guard import Guard,validate_limits


class UnifiedSettingsTests(unittest.TestCase):
    def test_missing_threshold_or_nonfinite_config_is_rejected(self):
        for section,key,value in [('transport','pending_frames',None),
                                  ('gesture_parameters','maximum_age_ms',None),
                                  ('control_policy','speed_hard_mrad_s',float('nan'))]:
            p=settings()
            if value is None:del p[section][key]
            else:p[section][key]=value
            with self.subTest(section=section),self.assertRaises(ValueError):validate_settings(p)

    def test_hand_shape_thresholds_are_required_and_keep_their_gaps(self):
        p=settings();validate_settings(p)
        for key in ('shape_thumb_spread_min','rock_confirm_ms'):
            broken=settings();del broken['gesture_parameters'][key]
            with self.subTest(missing=key),self.assertRaises(ValueError):validate_settings(broken)
        for key,value in [('shape_thumb_tucked_max',.3),('shape_flexed_straightness_max',.9),
                          ('shape_extended_straightness_min',1.2),('rock_confirm_ms',0),('rock_max_gap_ms',50)]:
            broken=settings();broken['gesture_parameters'][key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):validate_settings(broken)

    def test_task_and_base_share_one_configuration_source(self):
        _,s,task=config()
        self.assertEqual(task['gesture_parameters'],s['gesture_parameters'])
        self.assertEqual(task['start_tolerance'],s['start_tolerance'])
        self.assertNotIn('max_motor_speed_mrad_s',settings())

    def test_new_json_limits_reach_runtime_without_stage_caps(self):
        station,base,_=config();p=settings()
        p.update(speed_m_s=.08,max_step_m=.002,sdk_speed_percent=8)
        p['control_policy'].update(command_accel_m_s2=.5,speed_hard_mrad_s=700)
        _,s=apply_trial(station,base,p);validate_limits(s)
        fb=copy.deepcopy(p['reference'])
        fb.update(valid=True,enabled=True,fault=False,source_s=10.,device=dict(
            firmware_matches=True,ctrl_mode=1,mode_feed=0,
            drives=[dict(high_fresh=True,low_fresh=True,high_receipt_s=10.,speed_mrad_s=0) for _ in range(6)]))
        self.assertEqual(s['trial']['max_motor_speed_mrad_s'],700)
        g=Guard(s);g.arm(fb,10.,'test')
        for n in range(1,6):
            t=10+n*.05;fb['source_s']=t
            for d in fb['device']['drives']:d['high_receipt_s']=t
            old=fb['xyz_m'][0]
            target=g.plan(dict(lease='test',sequence=n,measurement_id=str(n),capture_s=t,
                              mode='XY_HOLD',delta=[.004,0,0]),fb,t)
            distance=target['xyz_m'][0]-old
            self.assertLessEqual(distance,.002+1e-10)
            fb['xyz_m']=target['xyz_m']
        self.assertGreater(distance,.001)


if __name__=='__main__':unittest.main()
