from collection.settings import settings as loaded_settings
import copy
import math
import unittest
from types import SimpleNamespace

from tools.prepare_reviewed import run
from collection.timeline import ROOT, read
from test_commissioning import Clock
from test_supported_hold import HoldRobot


class PrepareRobot(HoldRobot):
    def __init__(self,clock):
        super().__init__(clock)
        self.enabled=False
        self.position=[.672,-1.92,1.845,.593,20.573,-14.611]
        self.status=0
        self.bad_speed=None
        self.interrupt_after_step=False
        self.arm=SimpleNamespace(MotionCtrl_2=self.mode_command,JointCtrl=self.joint_command,
                                 EnableArm=self.enable,MotionCtrl_1=self.reset)

    def reset(self,*args):
        self.calls.append(('reset',args))
        self.status=0;self.enabled=False

    def read(self):
        fb=super().read()
        fb['xyz_m']=[.05+.002*self.position[1],0,.17+.002*self.position[1]]
        fb['rpy_rad']=[0,1,0]
        fb['device'].update(arm_status=self.status,err_code=0,gripper_status_code=0)
        fb['fault']=bool(self.status) or fb['fault']
        if self.enabled and self.bad_speed is not None:
            fb['device']['drives']=[dict(d) for d in fb['device']['drives']]
            fb['device']['drives'][3]['speed_mrad_s']=self.bad_speed
        return fb


class PrepareTests(unittest.TestCase):
    def case(self,setup=lambda r:None,execute=True,site_ready=True,record=lambda e:None,settings=None):
        clock=Clock();robot=PrepareRobot(clock);setup(robot)
        p=settings or loaded_settings()['initialization']
        result=run(robot,dict(can='can1',expected_firmware='S-V1.9-0'),
                   {'max_feedback_age_s':.15},p,record,execute,site_ready,clock,clock.sleep)
        return robot,result

    def test_default_check_from_stop_is_read_only_and_describes_next_action(self):
        r,s=self.case(setup=lambda r:setattr(r,'status',1),execute=False)
        self.assertEqual(s['result'],'check_passed')
        self.assertTrue(s['reset_required'])
        self.assertEqual(r.calls,[])

    def test_full_stop_recovery_enable_rise_hold_without_historical_files(self):
        r,s=self.case(setup=lambda r:setattr(r,'status',1))
        self.assertEqual(s['result'],'initial_pose_ready',s)
        self.assertEqual(r.calls[0],('reset',(2,0,0)))
        self.assertEqual([c for c in r.calls if c[0]=='enable'],[('enable',7)])
        self.assertEqual(r.position,[.672,50,-30,.593,20.573,-14.611])
        self.assertTrue(r.enabled)
        self.assertFalse(s['web_gripper_range_ready'])
        self.assertNotIn('damped_stop',[c[0] for c in r.calls])

    def test_no_reset_in_normal_state_and_no_repeat_enable(self):
        r,s=self.case(setup=lambda r:setattr(r,'enabled',True))
        self.assertEqual(s['result'],'initial_pose_ready',s)
        self.assertFalse(any(c[0] in ('enable','reset') for c in r.calls))

    def test_operator_adjusted_supported_pose_keeps_wrist_and_jaw_unchanged(self):
        def setup(r):r.position=[.775,-1.92,1.263,.396,25.226,-14.611];r.status=1
        r,s=self.case(setup)
        self.assertEqual(s['result'],'initial_pose_ready',s)
        self.assertEqual(r.position,[.775,50,-30,.396,25.226,-14.611])
        self.assertFalse(s['gripper_moved'])

    def test_initial_pose_already_held_is_noop(self):
        def setup(r):r.enabled=True;r.mode=1;r.position[1:3]=[50,-30]
        r,s=self.case(setup)
        self.assertEqual(s['result'],'initial_pose_ready',s)
        self.assertEqual(r.calls,[])

    def test_suspended_disabled_or_stopped_pose_never_recovers_or_enables(self):
        for status in (0,1):
            def setup(r):r.position[1:3]=[50,-30];r.status=status
            r,s=self.case(setup)
            self.assertEqual(s['result'],'aborted')
            self.assertEqual(r.calls,[])

    def test_unknown_midroute_position_is_not_automatically_resumed(self):
        def setup(r):r.position[1:3]=[25,-15]
        r,s=self.case(setup)
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(r.calls,[])

    def test_missing_site_confirmation_cannot_move(self):
        r,s=self.case(site_ready=False)
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(r.calls,[])

    def test_other_can_controller_blocks_writes(self):
        r,s=self.case(lambda r:r.raw.last.update({0x151:r.clock()}))
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(r.calls,[])

    def test_partial_enable_is_not_repaired_automatically(self):
        def setup(r):
            original=r.read
            def read():
                fb=original();fb['device']['motor_status_codes']=[64,0,0,0,0,0];return fb
            r.read=read
        r,s=self.case(setup)
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(r.calls,[])

    def test_reset_with_additional_fault_never_sent(self):
        def setup(r):
            r.status=1;original=r.read
            def read():
                fb=original();fb['device']['err_code']=1;return fb
            r.read=read
        r,s=self.case(setup)
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(r.calls,[])

    def test_failed_enable_does_not_start_rise(self):
        def setup(r):
            original=r.enable
            def enable(n):original(n);r.bad_speed=250
            r.arm.EnableArm=enable
        r,s=self.case(setup)
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(s['stage'],'使能观察')
        self.assertEqual([c[0] for c in r.calls],['enable','damped_stop'])

    def test_intermediate_motion_failure_does_not_start_next_step(self):
        def setup(r):r.stall=True
        r,s=self.case(setup)
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(s['step'],1)
        self.assertEqual(len([c for c in r.calls if c[0]=='mode']),1)

    def test_interruption_between_steps_holds_and_keeps_enabled(self):
        def record(e):
            if e.get('event')=='stage' and e.get('step')==2:raise KeyboardInterrupt()
        r,s=self.case(record=record)
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(s['fallback'],'hold_requested')
        self.assertTrue(r.enabled)
        self.assertNotIn('damped_stop',[c[0] for c in r.calls])

    def test_disk_failure_before_enable_writes_no_controls(self):
        def record(e):raise OSError('disk full')
        r,s=self.case(record=record)
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(r.calls,[])

    def test_config_cannot_expand_into_unreviewed_route(self):
        p=loaded_settings()['initialization'];p['waypoints_q23_deg'][-1]=[181,-50]
        r,s=self.case(settings=p)
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(r.calls,[])

    def test_log_includes_rejected_feedback(self):
        r,s=self.case(lambda r:setattr(r,'status',4))
        self.assertEqual(s['result'],'aborted')
        self.assertEqual(s['feedback']['device']['arm_status'],4)


if __name__=='__main__':unittest.main()
