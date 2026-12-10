import copy
import math
import struct
import unittest
from types import SimpleNamespace

from tools.gripper_check import execute, restrict_transmit
from test_commissioning import Clock


PLAN=dict(can='can1',firmware='S-V1.9-0',max_width_mm=100,
          joint_reference_deg=[0]*6,start_width_mm=102.2,target_width_mm=50,
          initially_enabled=False,effort_raw=300)


class Robot:
    def __init__(self,clock):
        self.clock=clock;self.width=102.2;self.enabled=False;self.calls=[]
        self.stall_after=10000;self.gripper_fault=False;self.mode=0;self.q=[0]*6;self.drive_speed=0
        self.raw=SimpleNamespace(last={})
        self.arm=SimpleNamespace(GripperCtrl=self.grip)

    def grip(self,width,effort,code,zero):
        self.calls.append((width,effort,code,zero))
        self.enabled=bool(code)
        if len(self.calls)<self.stall_after:self.width=width/1000

    def read(self):
        fault=self.gripper_fault and bool(self.calls)
        return dict(source_s=self.clock(),valid=True,fault=fault,enabled=self.enabled,
                    joint_rad=list(self.q),xyz_m=[.05,0,.18],width_m=self.width/1000,
                    device=dict(firmware_matches=True,ctrl_mode=1,mode_feed=1,
                      motor_status_codes=[64]*6,gripper_mode=self.mode,
                      gripper_status_code=(64 if self.enabled else 0)+(4 if fault else 0),
                      drives=[dict(high_fresh=True,low_fresh=True,speed_mrad_s=self.drive_speed)]*6))


class GripperTests(unittest.TestCase):
    def run_case(self,plan=None,setup=lambda r:None,parameters=None,record=lambda e:None):
        clock=Clock();r=Robot(clock);setup(r)
        result=execute(r,dict(can='can1',expected_firmware='S-V1.9-0'),
                       {'max_feedback_age_s':.15},plan or copy.deepcopy(PLAN),
                       parameters or {'max_range_config':100},record,clock,clock.sleep)
        return r,result

    def test_empty_grip_closes_to_50_and_holds_without_arm_commands(self):
        r,result=self.run_case()
        self.assertEqual(result['result'],'gripper_move_hold_observed')
        self.assertAlmostEqual(result['hold_width_mm'],50)
        self.assertEqual(r.calls[0],(99000,300,1,0))
        self.assertEqual(r.calls[-1],(50000,300,1,0))
        self.assertTrue(all(c[2:]==(1,0) for c in r.calls))
        self.assertTrue(all(abs(a[0]-b[0])<=500 for a,b in zip(r.calls,r.calls[1:])))

    def test_return_open_from_enabled_50_to_99(self):
        plan=copy.deepcopy(PLAN);plan.update(start_width_mm=50,target_width_mm=99,initially_enabled=True)
        def setup(r):r.width=50;r.enabled=True
        r,result=self.run_case(plan,setup)
        self.assertEqual(result['result'],'gripper_move_hold_observed')
        self.assertEqual(r.calls[-1],(99000,300,1,0))

    def test_parameter_limit_mismatch_blocks_all_motion(self):
        r,result=self.run_case(parameters={'max_range_config':70})
        self.assertEqual(r.calls,[])
        self.assertEqual(result['result'],'aborted')

    def test_angle_mode_blocks_all_motion(self):
        r,result=self.run_case(setup=lambda r:setattr(r,'mode',1))
        self.assertEqual(r.calls,[])

    def test_changed_arm_pose_blocks_all_motion(self):
        r,result=self.run_case(setup=lambda r:r.q.__setitem__(0,math.radians(.3)))
        self.assertEqual(r.calls,[])

    def test_unresponsive_grip_outside_valid_width_disables_only_grip(self):
        r,result=self.run_case(setup=lambda r:setattr(r,'stall_after',0))
        self.assertEqual(result['fallback'],'empty_gripper_disabled_only')
        self.assertEqual(r.calls[-1],(99000,0,0,0))
        self.assertEqual(r.read()['device']['motor_status_codes'],[64]*6)

    def test_gripper_fault_never_requests_arm_damped_stop(self):
        r,result=self.run_case(setup=lambda r:setattr(r,'gripper_fault',True))
        self.assertEqual(result['fallback'],'empty_gripper_disabled_only')
        self.assertEqual(r.calls[-1][1:],(0,0,0))

    def test_tracking_error_stops_advancing_and_holds_measured_width(self):
        r,result=self.run_case(setup=lambda r:setattr(r,'stall_after',10))
        self.assertEqual(result['result'],'aborted')
        self.assertEqual(result['fallback'],'gripper_hold_requested')
        self.assertGreater(r.width,50)
        self.assertAlmostEqual(r.calls[-1][0],r.width*1000)

    def test_disk_failure_after_enable_does_not_block_grip_hold(self):
        def record(e):
            if e.get('event')=='sample':raise OSError('disk full')
        r,result=self.run_case(record=record)
        self.assertEqual(result['fallback'],'gripper_hold_requested')

    def test_wire_guard_rejects_arm_motion_reset_and_grip_zeroing(self):
        sent=[]
        bus=SimpleNamespace(SendCanMessage=lambda ident,data:sent.append((ident,bytes(data))))
        restrict_transmit(bus,lambda e:None)
        for ident,data in [(0x150,b'\x02'+bytes(7)),(0x471,b'\x07\x02'+bytes(6)),
                           (0x159,struct.pack('>iHBB',50000,300,1,0xAE)),
                           (0x159,struct.pack('>iHBB',50000,5000,1,0)),
                           (0x477,bytes(8))]:
            with self.assertRaises(ValueError):bus.SendCanMessage(ident,data)
        self.assertEqual(sent,[])
        bus.SendCanMessage(0x159,struct.pack('>iHBB',50000,300,1,0))
        self.assertEqual(len(sent),1)

    def test_reuses_supported_hold_speed_ceiling(self):
        r,result=self.run_case(setup=lambda r:setattr(r,'drive_speed',147))
        self.assertEqual(result['result'],'gripper_move_hold_observed')

    def test_drive_speed_above_hold_ceiling_blocks_all_writes(self):
        r,result=self.run_case(setup=lambda r:setattr(r,'drive_speed',201))
        self.assertEqual(r.calls,[])
        self.assertEqual(result['result'],'aborted')


if __name__=='__main__':unittest.main()
