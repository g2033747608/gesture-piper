import copy
import json
from pathlib import Path
import unittest

from collection.motion_guard import Guard,InputDropped
from collection.following import SpeedMonitor
from collection.robot_bridge import MockRobot
from collection.timeline import config


POLICY=dict(target_lead_m=.002, command_accel_m_s2=.05,
            stall_timeout_s=1., progress_m=.0002,
            speed_soft_mrad_s=300, speed_hard_mrad_s=600,
            speed_confirm_s=.05, scene_camera_required_for_control=False)


class FollowingTests(unittest.TestCase):
    def setUp(self):
        _,self.s,_=config(True)
        self.s.update(speed_m_s=.01,max_step_m=.0005,max_tracking_error_m=.008,
                      control_policy=copy.deepcopy(POLICY))
        self.fb=MockRobot().read();self.fb['source_s']=10.
        for d in self.fb['device']['drives']:d['high_receipt_s']=10.
        self.g=Guard(self.s);self.g.arm(self.fb,10.,'x');self.seq=0

    def step(self,t,delta,mode='XY_HOLD',capture=None):
        self.seq+=1;self.fb['source_s']=t
        for d in self.fb['device']['drives']:d['high_receipt_s']=t
        return self.g.plan(dict(lease='x',sequence=self.seq,measurement_id=str(self.seq),
                               capture_s=t-.02 if capture is None else capture,
                               mode=mode,delta=delta),self.fb,t)

    def test_slow_robot_does_not_accumulate_unbounded_targets(self):
        last=self.fb['xyz_m'][:]
        for n in range(1,81):
            self.fb['xyz_m'][0]+=.0001  # 2 mm/s hardware vs 10 mm/s input.
            target=self.step(10+n*.05,[.004,0,0])
            self.assertLessEqual(target['xyz_m'][0]-self.fb['xyz_m'][0],.002+1e-10)
            self.assertLessEqual(target['xyz_m'][0]-last[0],.0005+1e-10)
            last=target['xyz_m'][:]
        self.assertTrue(self.g.armed)

    def test_workspace_edge_clips_and_allows_retreat(self):
        self.fb['xyz_m'][0]=self.s['workspace_max_m'][0]-.00005
        self.g.arm(self.fb,10.,'x')
        target=self.step(10.05,[.004,0,0])
        self.assertEqual(target['xyz_m'][0],self.s['workspace_max_m'][0])
        self.fb['xyz_m']=target['xyz_m'][:]
        target=self.step(10.10,[-.004,0,0])
        self.assertLess(target['xyz_m'][0],self.s['workspace_max_m'][0])

    def test_stationary_input_does_not_extrapolate_or_spend_rejected_motion(self):
        for n in range(1,7):target=self.step(10+n*.05,[.004,0,0])
        held=target['xyz_m'][:]
        self.fb['xyz_m']=held[:]
        for n in range(7,15):
            self.assertEqual(self.step(10+n*.05,[0,0,0])['xyz_m'],held)

    def test_stalled_robot_eventually_pauses_instead_of_waiting_forever(self):
        error=None
        for n in range(1,50):
            try:self.step(10+n*.05,[.004,0,0])
            except ValueError as exc:error=str(exc);break
        self.assertIsNotNone(error)
        self.assertIn('跟随停滞',error)

    def test_real_large_tracking_error_is_still_rejected(self):
        self.fb['xyz_m'][0]-=.01
        with self.assertRaisesRegex(ValueError,'跟踪误差'):
            self.step(10.05,[0,0,0])

    def test_missing_drive_feedback_cannot_disable_speed_checks(self):
        self.fb['device']['drives']=[]
        with self.assertRaisesRegex(ValueError,'速度反馈不完整'):self.step(10.05,[0,0,0])

    def test_starting_target_is_acceleration_limited(self):
        first=self.step(10.02,[.004,0,0])
        self.assertLessEqual(first['xyz_m'][0]-.3,.05*.02*.02+1e-10)

    def test_small_followup_input_is_not_amplified_by_smoothing(self):
        for n in range(1,8):
            target=self.step(10+n*.05,[.004,0,0]);self.fb['xyz_m']=target['xyz_m'][:]
        previous=target['xyz_m'][0]
        target=self.step(10.40,[.00001,0,0])
        self.assertLessEqual(target['xyz_m'][0]-previous,.00001+1e-12)

    def test_stale_frame_does_not_revoke_or_renew_watchdog(self):
        with self.assertRaises(InputDropped):self.step(10.20,[.004,0,0],capture=10.01)
        self.assertEqual(self.g.last,10.)
        self.assertEqual(self.g.xyz,self.fb['xyz_m'])
        self.assertTrue(self.g.armed)
        self.step(10.24,[0,0,0])
        self.assertEqual(self.g.last,10.24)

    def test_repeated_stale_frames_cannot_keep_control_alive(self):
        with self.assertRaises(InputDropped):self.step(10.20,[.004,0,0],capture=10.01)
        with self.assertRaisesRegex(ValueError,'输入过期'):
            self.step(10.26,[.004,0,0],capture=10.01)


class SpeedEvidenceTests(unittest.TestCase):
    def setUp(self):self.monitor=SpeedMonitor(POLICY)

    def sample(self,t,speed,stamp=None):
        return self.monitor.update({'device':{'drives':[dict(high_fresh=True,low_fresh=True,
            high_receipt_s=t if stamp is None else stamp,speed_mrad_s=speed if i==3 else 0) for i in range(6)]}},t)

    def test_isolated_and_two_frame_peaks_do_not_latch_stop(self):
        for n,v in enumerate([0,408,404,0,300,-410,0]):self.sample(10+n*.01,v)

    def test_persistent_and_hard_overspeed_are_rejected(self):
        for n in range(5):self.sample(10+n*.01,410)
        with self.assertRaisesRegex(ValueError,'持续超速'):self.sample(10.05,410)
        self.monitor=SpeedMonitor(POLICY)
        with self.assertRaisesRegex(ValueError,'硬上限'):self.sample(11,601)

    def test_cached_sample_is_not_counted_as_persistent_evidence(self):
        self.sample(10,410)
        self.sample(10.08,410,stamp=10)
        self.sample(10.09,0)

    def test_invalid_speed_cannot_bypass_check(self):
        for bad in (float('nan'),float('inf'),None):
            with self.assertRaises(ValueError):self.sample(10,bad)

    @unittest.skipUnless((Path(__file__).parent/'fixtures/stationary_speed_20261122.json').is_file(),
                         'requires the local CAN diagnostic trace')
    def test_recorded_stationary_can_peaks_no_longer_latch_stop(self):
        trace=json.loads((Path(__file__).parent/'fixtures/stationary_speed_20261122.json').read_text(encoding='utf8'))
        samples=trace['samples']
        self.assertEqual(sum(abs(v)>300 for _,v in samples),30)
        for t,v in samples:self.sample(10+t,v)


if __name__=='__main__':unittest.main()
