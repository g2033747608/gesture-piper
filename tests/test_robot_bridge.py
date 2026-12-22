import math
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
from collection.gripper_control import home_release_required
from collection.timeline import now,config
from collection.robot_bridge import PiperRobot, MotionNotSent

class SdkContractTests(unittest.TestCase):
    def test_enabled_motors_in_standby_are_reported_separately(self):
        self.r.arm.GetArmStatus.return_value.arm_status.ctrl_mode=0
        fb=self.r.read()
        self.assertTrue(fb['motor_enabled']);self.assertFalse(fb['control_mode_ready'])
        self.assertFalse(fb['enabled']);self.assertFalse(fb['fault'])

    def setUp(self):
        self.r=object.__new__(PiperRobot)
        self.r.arm=a=Mock()
        self.r.wall_to_monotonic=now()-time.time()
        self.r.safety=config(True)[1];self.r.firmware='S-V1.9-0'
        self.r.raw=NS(healthy=True,drops=0,last={k:now() for k in [*range(0x2a1,0x2a9),*range(0x261,0x267)]})
        def msg(**fields):return NS(time_stamp=time.time(),**fields)
        a.GetArmJointMsgs.return_value=msg(joint_state=NS(**{'joint_'+str(i):i*1000 for i in range(1,7)}))
        a.GetArmEndPoseMsgs.return_value=msg(end_pose=NS(X_axis=300000,Y_axis=-10000,Z_axis=220000,
                                                   RX_axis=0,RY_axis=90000,RZ_axis=-180000))
        a.GetArmGripperMsgs.return_value=msg(gripper_state=NS(grippers_angle=40000,grippers_effort=300,status_code=64,
                                                             foc_status=NS(driver_enable_status=True)))
        a.GetArmGripperMsgs_V3.return_value=msg(gripper_state=NS(mode=0))
        a.GetArmStatus.return_value=msg(arm_status=NS(arm_status=0,ctrl_mode=1,mode_feed=1,
                                                   motion_status=0,trajectory_num=0,err_code=0))
        a.GetArmLowSpdInfoMsgs.return_value=msg(**{'motor_'+str(i):NS(foc_status_code=64,vol=240,
                         foc_temp=32,motor_temp=30,bus_current=0) for i in range(1,7)})
        a.GetArmHighSpdInfoMsgs.return_value=msg(**{'motor_'+str(i):NS(motor_speed=7,current=80,
                         pos=1200,effort=94.5) for i in range(1,7)})
        a.GetArmEnableStatus.return_value=[True]*6
        a.GetPiperFirmwareVersion.return_value=self.r.firmware

    def test_feedback_units_and_limited_sdk_command(self):
        fb=self.r.read()
        self.assertTrue(fb['valid'] and fb['enabled'] and not fb['fault'])
        self.assertAlmostEqual(fb['joint_rad'][-1],math.radians(6))
        self.assertAlmostEqual(fb['rpy_rad'][1],math.pi/2)
        self.assertAlmostEqual(fb['width_m'],.04)
        self.assertEqual(fb['device']['drives'][0]['current_mA'],80)
        self.assertFalse(fb['device']['drives'][0]['high_fresh'])
        def acknowledge(*args):
            time.sleep(.02)  # A new hardware frame arrives after the mode request.
            self.r.arm.GetArmStatus.return_value.arm_status.mode_feed=args[1]
            self.r.arm.GetArmStatus.return_value.time_stamp=time.time()
            self.r.raw.last[0x2a1]=now()
        self.r.arm.MotionCtrl_2.side_effect=acknowledge
        self.r.send(fb)
        self.r.arm.MotionCtrl_2.assert_called_once_with(1,2,self.r.safety['sdk_speed_percent'],0)
        self.r.arm.EndPoseCtrl.assert_called_once_with(300000,-10000,220000,0,90000,-180000)
        self.r.arm.GripperCtrl.assert_called_once_with(40000,500,1,0)
        self.r.arm.EnablePiper.assert_not_called()

    def test_stale_subframes_drive_fault_and_disabled_gripper(self):
        self.r.raw.last[0x2a3]-=2
        self.assertGreater(now()-self.r.read()['source_s'],1.)
        self.r.arm.GetArmStatus.return_value.arm_status.err_code=16
        self.assertTrue(self.r.read()['fault'])
        self.r.arm.GetArmGripperMsgs.return_value.gripper_state.foc_status.driver_enable_status=False
        self.assertFalse(self.r.read()['enabled'])

    def simulate_home_release(self):
        self.r.safety=config(False)[1]
        self.r._gripper_hold_target_m=.04887
        self.r._gripper_control_state='contact_hold'
        clock=[100.]
        width=[.0508]
        feedback=self.r.read()
        def read():
            drives=[dict(high_fresh=True,low_fresh=True,high_receipt_s=clock[0],speed_mrad_s=0)
                    for _ in range(6)]
            device=dict(feedback['device'],drives=drives,gripper_source_s=clock[0],
                        gripper_hold_target_m=self.r._gripper_hold_target_m,gripper_effort_raw=-314)
            return dict(feedback,device=device,source_s=clock[0],width_m=width[0])
        def open_to(raw,*_):
            width[0]=raw/1000000
            self.r.raw.last[0x159]=clock[0]
        self.r.read=read
        self.r.arm.GripperCtrl.side_effect=open_to
        def sleep(seconds):
            clock[0]+=seconds
        return patch.multiple('collection.piper_robot', now=lambda:clock[0], time=NS(sleep=sleep))

    def test_home_release_opens_in_place_and_clears_latch(self):
        with self.simulate_home_release():
            fb=self.r.read()
            self.assertTrue(home_release_required(fb,self.r.safety,.08))
            fb['device']['gripper_hold_target_m']=None
            self.assertTrue(home_release_required(fb,self.r.safety,.08))  # After a bridge restart.
            self.r.safety['startup']['target_joint_deg']=[1,2,3,4,5,6]
            with self.assertRaisesRegex(ValueError,'仍在保持'):
                self.r.align_home_gripper(.08,lambda:True)
            self.r.arm.GripperCtrl.assert_not_called()
            fb=self.r.align_home_gripper(.08,lambda:True,release_at_rest=True)
        self.assertAlmostEqual(fb['width_m'],.08)
        self.assertIsNone(self.r._gripper_hold_target_m)
        self.assertEqual(self.r._gripper_control_state,'open')
        widths=[]
        for command in self.r.arm.GripperCtrl.call_args_list:
            width,effort,enable,zero=command.args
            widths.append(width)
            self.assertEqual((effort,enable,zero),(300,1,0))
        self.assertTrue(all(0<b-a<=121 for a,b in zip([50800]+widths,widths)))
        self.r.arm.JointCtrl.assert_not_called()
        self.r.arm.MotionCtrl_2.assert_not_called()

    def test_home_release_stops_sending_when_cancelled(self):
        with self.simulate_home_release():
            with self.assertRaises(InterruptedError):
                self.r.align_home_gripper(.08,lambda:self.r.arm.GripperCtrl.call_count<1,
                                          release_at_rest=True)
        self.assertEqual(self.r.arm.GripperCtrl.call_count,1)
        self.assertIsNone(self.r._gripper_hold_target_m)

    def test_cached_sdk_packet_retains_source_time(self):
        self.r.arm.GetArmEndPoseMsgs.return_value.time_stamp-=.01
        before=self.r.read()['source_s']
        time.sleep(.003)
        self.assertEqual(before,self.r.read()['source_s'])

    def test_hold_uses_measured_joints_without_disable_reset_or_ik(self):
        self.r.hold(self.r.read())
        self.r.arm.MotionCtrl_2.assert_not_called()
        self.r.arm.JointCtrl.assert_called_once_with(1000,2000,3000,4000,5000,6000)
        self.r.arm.GripperCtrl.assert_called_once_with(40000,500,1,0)
        self.r.arm.EndPoseCtrl.assert_not_called()
        self.r.arm.MotionCtrl_1.assert_not_called()
        self.r.arm.DisableArm.assert_not_called()
        self.r.arm.EnableArm.assert_not_called()

    def test_hold_rejects_stale_disabled_or_faulty_feedback_before_sending(self):
        for change in ({'source_s':now()-10},{'enabled':False},{'fault':True}):
            with self.subTest(change=change),self.assertRaises(ValueError):
                self.r.hold(dict(self.r.read(),**change))
        self.r.arm.MotionCtrl_2.assert_not_called()
        self.r.arm.JointCtrl.assert_not_called()

    def test_v3_angle_mode_cannot_be_used_as_gripper_width(self):
        self.r.arm.GetArmGripperMsgs_V3.return_value.gripper_state.mode=1
        fb=self.r.read()
        self.assertIsNone(fb['width_m'])
        self.assertFalse(fb['valid'])
        self.assertFalse(fb['enabled'])
        self.assertTrue(fb['fault'])

    def test_fixed_jaw_does_not_require_gripper_enable_but_still_checks_arm(self):
        self.r.safety['gripper_motion_enabled']=False
        self.r.arm.GetArmGripperMsgs.return_value.gripper_state.foc_status.driver_enable_status=False
        self.assertTrue(self.r.read()['enabled'])
        self.r.arm.GetArmEnableStatus.return_value=[True]*5+[False]
        self.assertFalse(self.r.read()['enabled'])

    def test_negative_near_zero_feedback_remains_visible(self):
        self.r.arm.GetArmGripperMsgs.return_value.gripper_state.grippers_angle=-300
        self.r.arm.GetArmJointMsgs.return_value.joint_state.joint_2=-1993
        fb=self.r.read()
        self.assertAlmostEqual(fb['width_m'],-.0003)
        self.assertAlmostEqual(math.degrees(fb['joint_rad'][1]),-1.993)

    def test_hold_waits_for_joint_mode_and_freezes_new_measurement(self):
        status=self.r.arm.GetArmStatus.return_value
        status.arm_status.mode_feed=2
        initial=self.r.read()
        original=self.r.read
        switch_at=[float('inf')]
        self.r.arm.MotionCtrl_2.side_effect=lambda *args:switch_at.__setitem__(0,now()+.02)
        def read():
            if now()>=switch_at[0]:
                status.arm_status.mode_feed=1
                status.time_stamp=time.time()
                self.r.raw.last[0x2a1]=now()
                self.r.arm.GetArmJointMsgs.return_value.joint_state.joint_1=1500
            return original()
        self.r.read=read
        def command(*args):
            self.assertEqual(status.arm_status.mode_feed,1,'target sent before mode feedback')
        self.r.arm.JointCtrl.side_effect=command
        held=self.r.hold(initial)
        self.r.arm.JointCtrl.assert_called_once_with(1500,2000,3000,4000,5000,6000)
        self.assertAlmostEqual(math.degrees(held['joint_rad'][0]),1.5)

    def test_hold_mode_timeout_sends_no_blind_position(self):
        self.r.arm.GetArmStatus.return_value.arm_status.mode_feed=2
        with self.assertRaises(TimeoutError):self.r.hold(self.r.read())
        self.r.arm.JointCtrl.assert_not_called()
        self.r.arm.GripperCtrl.assert_not_called()
        self.r.arm.MotionCtrl_1.assert_not_called()

    def test_linear_mode_timeout_never_sends_pose_or_gripper(self):
        with self.assertRaises(MotionNotSent):self.r.send(self.r.read())
        self.r.arm.EndPoseCtrl.assert_not_called()
        self.r.arm.GripperCtrl.assert_not_called()

    def test_stop_during_mode_wait_cancels_pose_before_send(self):
        allowed=[True]
        self.r.arm.MotionCtrl_2.side_effect=lambda *args:allowed.__setitem__(0,False)
        with self.assertRaises(MotionNotSent):self.r.send(self.r.read(),lambda:allowed[0])
        self.r.arm.EndPoseCtrl.assert_not_called()
        self.r.arm.GripperCtrl.assert_not_called()

    def test_fixed_gripper_never_receives_command_during_move_or_hold(self):
        self.r.safety['gripper_motion_enabled']=False
        def acknowledge(*args):
            time.sleep(.02)
            self.r.arm.GetArmStatus.return_value.arm_status.mode_feed=args[1]
            self.r.arm.GetArmStatus.return_value.time_stamp=time.time()
            self.r.raw.last[0x2a1]=now()
        self.r.arm.MotionCtrl_2.side_effect=acknowledge
        self.r.send(self.r.read());self.r.hold(self.r.read())
        self.r.arm.GripperCtrl.assert_not_called()
        self.r.arm.EndPoseCtrl.assert_called_once()
        self.r.arm.JointCtrl.assert_called_once()

    def test_linear_mode_does_not_reconfigure_each_frame(self):
        def acknowledge(*args):
            time.sleep(.02)
            self.r.arm.GetArmStatus.return_value.arm_status.mode_feed=args[1]
            self.r.arm.GetArmStatus.return_value.time_stamp=time.time()
            self.r.raw.last[0x2a1]=now()
        self.r.arm.MotionCtrl_2.side_effect=acknowledge
        self.assertTrue(self.r.send(self.r.read()))
        self.r.safety['gripper_motion_enabled']=False
        self.assertFalse(self.r.send(self.r.read()))
        self.r.arm.MotionCtrl_2.assert_called_once()
        self.assertEqual(self.r.arm.EndPoseCtrl.call_count,1)

    def test_same_pose_after_hold_is_sent_again(self):
        self.r.safety['gripper_motion_enabled']=False
        def acknowledge(*args):
            time.sleep(.02)
            self.r.arm.GetArmStatus.return_value.arm_status.mode_feed=args[1]
            self.r.arm.GetArmStatus.return_value.time_stamp=time.time()
            self.r.raw.last[0x2a1]=now()
        self.r.arm.MotionCtrl_2.side_effect=acknowledge
        target=self.r.read();self.r.send(target);self.r.hold(self.r.read())
        self.assertTrue(self.r.send(target))
        self.assertEqual(self.r.arm.EndPoseCtrl.call_count,2)

    def test_position_mode_zero_is_confirmed_and_not_treated_as_false(self):
        self.r.safety.update(cartesian_move_mode=0,gripper_motion_enabled=False)
        def acknowledge(*args):
            time.sleep(.02)
            self.r.arm.GetArmStatus.return_value.arm_status.mode_feed=args[1]
            self.r.arm.GetArmStatus.return_value.time_stamp=time.time()
            self.r.raw.last[0x2a1]=now()
        self.r.arm.MotionCtrl_2.side_effect=acknowledge
        self.assertTrue(self.r.send(self.r.read()))
        self.assertTrue(self.r.send(self.r.read()))
        self.r.arm.MotionCtrl_2.assert_called_once_with(1,0,self.r.safety['sdk_speed_percent'],0)
        self.assertEqual(self.r.arm.EndPoseCtrl.call_count,2)


    def test_jaw_only_command_does_not_switch_or_move_arm(self):
        target=dict(self.r.read(),arm_motion=False,width_m=.039,gripper_hold=True,gripper_state='contact_hold')
        self.assertTrue(self.r.send(target))
        self.r.arm.MotionCtrl_2.assert_not_called();self.r.arm.EndPoseCtrl.assert_not_called()
        self.r.arm.GripperCtrl.assert_called_once_with(39000,500,1,0)
        self.r.hold(self.r.read())
        self.assertEqual(self.r.arm.GripperCtrl.call_args.args,(39000,500,1,0))
        self.assertEqual(self.r.read()['device']['gripper_hold_target_m'],.039)

    def test_enable_preserves_actual_width_without_reset_or_zero(self):
        jaw=self.r.arm.GetArmGripperMsgs.return_value
        jaw.gripper_state.foc_status.driver_enable_status=False
        def acknowledge(*args):
            time.sleep(.002)
            jaw.gripper_state.foc_status.driver_enable_status=True
            jaw.time_stamp=time.time();self.r.raw.last[0x2a8]=now()
        self.r.arm.GripperCtrl.side_effect=acknowledge
        self.assertTrue(self.r.enable_gripper()['enabled'])
        self.r.arm.GripperCtrl.assert_called_once_with(40000,500,1,0)
        self.r.arm.MotionCtrl_1.assert_not_called();self.r.arm.JointCtrl.assert_not_called()

    def test_already_enabled_jaw_is_not_retargeted(self):
        self.r.enable_gripper();self.r.arm.GripperCtrl.assert_not_called()

    def test_cancelled_enable_sends_nothing(self):
        self.r.arm.GetArmGripperMsgs.return_value.gripper_state.foc_status.driver_enable_status=False
        with self.assertRaises(InterruptedError):self.r.enable_gripper(lambda:False)
        self.r.arm.GripperCtrl.assert_not_called()

    def test_disabled_jaw_still_allows_healthy_arm_hold_without_enabling_jaw(self):
        self.r.arm.GetArmGripperMsgs.return_value.gripper_state.foc_status.driver_enable_status=False
        from collection.stop import request_stop
        result,_=request_stop(self.r,self.r.safety,'control_mode_not_ready')
        self.assertEqual(result['action'],'hold_requested')
        self.r.arm.JointCtrl.assert_called_once();self.r.arm.GripperCtrl.assert_not_called()
        self.r.arm.MotionCtrl_1.assert_not_called()

    def test_isolated_jaw_fault_holds_healthy_arm_without_jaw_command(self):
        self.r.arm.GetArmGripperMsgs.return_value.gripper_state.status_code=65
        from collection.stop import request_stop
        result,_=request_stop(self.r,self.r.safety,'driver_fault',hard=True)
        self.assertEqual(result['action'],'hold_requested')
        self.r.arm.JointCtrl.assert_called_once();self.r.arm.GripperCtrl.assert_not_called()
        self.r.arm.MotionCtrl_1.assert_not_called()

    def test_arm_fault_keeps_existing_fallback(self):
        self.r.arm.GetArmStatus.return_value.arm_status.err_code=16
        from collection.stop import request_stop
        result,_=request_stop(self.r,self.r.safety,'driver_fault',hard=True)
        self.assertEqual(result['action'],'damped_stop_requested')
        self.r.arm.JointCtrl.assert_not_called();self.r.arm.MotionCtrl_1.assert_called_once()

    def test_negative_width_or_stale_jaw_does_not_cancel_joint_hold(self):
        from collection.stop import request_stop
        for issue in ('negative','above_max','missing_width_mode','stale_jaw'):
            self.setUp()
            if issue=='negative':self.r.arm.GetArmGripperMsgs.return_value.gripper_state.grippers_angle=-1000
            if issue=='above_max':self.r.arm.GetArmGripperMsgs.return_value.gripper_state.grippers_angle=200000
            if issue=='missing_width_mode':self.r.arm.GetArmGripperMsgs_V3.return_value.gripper_state.mode=1
            if issue=='stale_jaw':self.r.raw.last[0x2a8]-=10
            out,_=request_stop(self.r,self.r.safety,'startup_aborted')
            with self.subTest(issue=issue):
                self.assertEqual(out['action'],'hold_requested',out)
                self.assertIsNone(out['target_width_m'])
                self.assertTrue(out['gripper_hold_error'])
                self.r.arm.JointCtrl.assert_called_once_with(1000,2000,3000,4000,5000,6000)
                self.r.arm.GripperCtrl.assert_not_called()
                self.r.arm.MotionCtrl_1.assert_not_called()

    def test_stale_arm_with_stale_jaw_still_rejects_joint_hold(self):
        from collection.stop import request_stop
        self.r.raw.last[0x2a5]-=10;self.r.raw.last[0x2a8]-=10
        out,_=request_stop(self.r,self.r.safety,'feedback_expired')
        self.assertEqual(out['action'],'damped_stop_requested')
        self.r.arm.JointCtrl.assert_not_called()

    def test_jaw_write_failure_after_joint_hold_does_not_cancel_it(self):
        from collection.stop import request_stop
        self.r.arm.GripperCtrl.side_effect=OSError('jaw write failed')
        out,_=request_stop(self.r,self.r.safety,'operator_pause')
        self.assertEqual(out['action'],'hold_requested')
        self.assertIn('jaw write failed',out['gripper_hold_error'])
        self.r.arm.JointCtrl.assert_called_once()
        self.r.arm.MotionCtrl_1.assert_not_called()
