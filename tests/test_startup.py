import copy,math,unittest
from collection.settings import settings
from collection.startup import run
from test_commissioning import Clock
from test_reviewed_prepare import PrepareRobot

# The historical 26-step and small-wrist-residual regressions describe this
# specific pose, not whichever startup pose an operator last saved on site.
STARTUP_TEST_TARGET=[.77,50.,-30.,.487,25.357,-14.598]

class StartupRobot(PrepareRobot):
    def __init__(self,clock):
        super().__init__(clock)
        self.position=list(settings('startup')['target_joint_deg']);self.position[1:3]=[-1.92,1.263]
    def read(self):
        fb=super().read()
        fb.update(enabled=self.enabled and self.mode==1,motor_enabled=self.enabled,
                  control_mode_ready=self.mode==1,width_m=.0644)
        fb['rpy_rad']=[0.,.2+self.position[1]/100,0.]
        return fb
    def hold(self,fb):
        if not self.enabled or self.mode!=1:raise ValueError('not ready')
        self.joint_command(*[round(math.degrees(x)*1000) for x in fb['joint_rad']])
        return fb
    def close(self):pass
    def enable_gripper(self,may_continue=lambda:True):
        if not may_continue():raise InterruptedError('cancelled')
        return self.read()

class StartupTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock();self.robot=StartupRobot(self.clock);self.s=settings();self.events=[]
        self.s['startup']['target_joint_deg']=list(STARTUP_TEST_TARGET)
        self.robot.position=list(STARTUP_TEST_TARGET);self.robot.position[1:3]=[-1.92,1.263]
        self.station=dict(can='can1',expected_firmware='S-V1.9-0')
    def run_startup(self,record=None,may_continue=lambda:True):
        return run(self.robot,self.station,self.s,record or self.events.append,may_continue,self.clock,self.clock.sleep)
    def test_negative_width_blocks_before_enable_and_first_home_command(self):
        original = self.robot.read
        self.robot.read = lambda: dict(original(),width_m=-.001)
        result = self.run_startup()
        self.assertEqual(result['result'],'aborted')
        self.assertIn('-1.0 mm',result['reason'])
        self.assertEqual(self.robot.calls,[])

    def test_negative_width_during_return_aborts_and_requests_hold(self):
        original = self.robot.read
        def read():
            fb = original()
            if any(call[0]=='joints' for call in self.robot.calls):
                fb['width_m'] = -.001
            return fb
        self.robot.read = read
        result = self.run_startup()
        self.assertEqual(result['result'],'aborted')
        self.assertIn('-1.0 mm',result['reason'])
        self.assertEqual(result['stop']['action'],'hold_requested')

    def test_current_pose_enables_once_and_returns_all_six_joints(self):
        self.robot.position[4]-=.1;before=list(self.robot.position);start=self.clock()
        result=self.run_startup()
        self.assertEqual(result['result'],'initial_pose_ready',result)
        self.assertEqual(result['steps'],26)
        self.assertEqual(len([x for x in self.robot.calls if x[0]=='enable']),1)
        self.assertEqual(len([x for x in self.robot.calls if x[0]=='mode']),1)
        self.assertEqual(self.robot.position,self.s['startup']['target_joint_deg'])
        self.assertLess(self.clock()-start,5.,'fixed per-step observation waits came back')
        self.assertNotIn('reset',[x[0] for x in self.robot.calls])
    def test_already_ready_does_not_enable_or_move_again(self):
        self.robot.position=list(self.s['startup']['target_joint_deg']);self.robot.enabled=True;self.robot.mode=1
        result=self.run_startup();self.assertEqual(result['result'],'initial_pose_ready',result)
        self.assertEqual(self.robot.calls,[])
    def test_actual_changed_supported_pose_can_initialize(self):
        self.robot.position=[-5.224,-1.906,1.141,4.567,24.432,-7.727]
        result=self.run_startup()
        self.assertEqual(result['result'],'initial_pose_ready',result)
        self.assertEqual(self.robot.position,self.s['startup']['target_joint_deg'])
    def test_return_after_teleop_uses_current_angles_without_reenable(self):
        self.robot.position=[12,62,-42,10,35,-25];self.robot.enabled=True;self.robot.mode=1
        result=self.run_startup()
        self.assertEqual(result['result'],'initial_pose_ready',result)
        self.assertEqual(self.robot.position,self.s['startup']['target_joint_deg'])
        self.assertFalse(any(c[0]=='enable' for c in self.robot.calls))
    def test_invalid_current_joint_position_is_rejected_before_writes(self):
        self.robot.position[0]=170
        self.assertEqual(self.run_startup()['result'],'aborted');self.assertEqual(self.robot.calls,[])
    def test_stop_fault_is_not_automatically_reset(self):
        self.robot.status=1
        self.assertEqual(self.run_startup()['result'],'aborted');self.assertEqual(self.robot.calls,[])
    def test_supported_partial_enable_is_rejected_without_writes(self):
        original=self.robot.read
        def read():
            fb=original();fb['device']['motor_status_codes']=[64,0,0,0,0,0];return fb
        self.robot.read=read
        self.assertEqual(self.run_startup()['result'],'aborted');self.assertEqual(self.robot.calls,[])
    def test_disabled_at_target_can_enable_without_requiring_old_park_pose(self):
        self.robot.position=list(self.s['startup']['target_joint_deg'])
        result=self.run_startup()
        self.assertEqual(result['result'],'initial_pose_ready',result)
        self.assertTrue(self.robot.enabled);self.assertEqual(result['steps'],0)
    def test_external_controller_blocks_start(self):
        self.robot.raw.last[0x151]=self.clock()
        self.assertEqual(self.run_startup()['result'],'aborted');self.assertEqual(self.robot.calls,[])
    def test_previous_pause_command_does_not_block_return(self):
        self.robot.raw.last[0x151]=self.clock()-.01
        result=self.run_startup()
        self.assertEqual(result['result'],'initial_pose_ready',result)
    def test_joint_targets_stay_in_limits_without_angle_wrapping(self):
        from collection.startup import targets,inside
        base=[149,179,-169,99,69,179]
        self.s['startup']['target_joint_deg']=[-149,1,-1,-99,-69,-179]
        rows=targets(base,self.s['startup'],self.s)
        limits=[[math.degrees(x) for x in pair] for pair in self.s['joint_limits_rad']]
        previous=base
        for row in rows:
            self.assertTrue(inside(row,limits))
            self.assertLessEqual(max(abs(a-b) for a,b in zip(previous,row)),self.s['startup']['step_deg']+1e-9)
            previous=row
        self.assertEqual(rows[-1],self.s['startup']['target_joint_deg'])
    def test_observed_half_degree_first_packet_transient_does_not_abort_return(self):
        original=self.robot.read;injected=[False]
        def read():
            fb=original()
            if not injected[0] and any(c[0]=='joints' for c in self.robot.calls):
                fb['joint_rad'][4]+=math.radians(.502);injected[0]=True
            return fb
        self.robot.read=read
        result=self.run_startup()
        self.assertEqual(result['result'],'initial_pose_ready',result)
    def test_large_uncommanded_deviation_reports_joint_and_requests_hold(self):
        original=self.robot.read
        def read():
            fb=original()
            if any(c[0]=='joints' for c in self.robot.calls):fb['joint_rad'][4]+=math.radians(2.)
            return fb
        self.robot.read=read
        result=self.run_startup()
        self.assertEqual(result['result'],'aborted')
        self.assertIn('第5关节',result['reason'])
        self.assertEqual(result['stop']['action'],'hold_requested')
    def test_pause_between_steps_holds_and_never_sends_next_target(self):
        proceed=[True]
        def record(e):
            self.events.append(e)
            if e.get('phase')=='initializing' and e['progress']['step']==2:proceed[0]=False
        result=self.run_startup(record,lambda:proceed[0])
        self.assertEqual(result['result'],'aborted');self.assertEqual(result['stop']['action'],'hold_requested')
        self.assertEqual(self.robot.position[1:3],[0.,0.]);self.assertTrue(self.robot.enabled)
    def test_stalled_first_step_does_not_issue_second_step(self):
        self.robot.stall=True;result=self.run_startup()
        self.assertEqual(result['result'],'aborted')
        self.assertEqual(len([e for e in self.events if e.get('event')=='startup_target']),1)
    def test_observed_small_wrist_residual_does_not_block_other_joints(self):
        self.robot.position=[1.031,47.948,-28.721,0.,25.163,-13.913]
        original=self.robot.arm.JointCtrl
        def command(*args):
            original(*args);self.robot.position[3]=0.
        self.robot.arm.JointCtrl=command
        result=self.run_startup()
        self.assertEqual(result['result'],'initial_pose_ready',result)
        self.assertLessEqual(abs(self.robot.position[3]-self.s['startup']['target_joint_deg'][3]),
                             self.s['startup']['ready_tolerance_deg'])
    def test_arrival_timeout_identifies_the_joint_and_remaining_error(self):
        self.robot.position=list(self.s['startup']['target_joint_deg'])
        self.robot.position[3]+=1.;self.robot.enabled=True;self.robot.mode=1;self.robot.stall=True
        result=self.run_startup()
        self.assertEqual(result['result'],'aborted')
        self.assertIn('第4关节',result['reason']);self.assertIn('1.000',result['reason'])
        self.assertEqual(result['stop']['action'],'hold_requested')
    def test_preflight_disk_failure_never_enables(self):
        def record(e):raise OSError('disk full')
        self.assertEqual(self.run_startup(record)['result'],'aborted');self.assertEqual(self.robot.calls,[])
    def test_cached_feedback_cannot_count_as_arrival(self):
        original=self.robot.read;frozen=[None]
        def read():
            fb=original()
            if self.robot.mode:
                if frozen[0] is None:frozen[0]=fb['source_s']
                fb['source_s']=frozen[0];fb['device']['status_source_s']=frozen[0]
            return fb
        self.robot.read=read
        self.assertEqual(self.run_startup()['result'],'aborted')
    def test_out_of_limits_target_rejected_before_enable(self):
        self.s['startup']['target_joint_deg'][1]=181
        self.assertEqual(self.run_startup()['result'],'aborted');self.assertEqual(self.robot.calls,[])

    def test_final_target_remains_active_while_residual_settles(self):
        goal=self.s['startup']['target_joint_deg'];active=[False];settling=[False];reads=[0]
        original_command=self.robot.arm.JointCtrl;original_read=self.robot.read
        def command(*args):
            original_command(*args)
            active[0]=list(args)==[round(x*1000) for x in goal]
            if active[0]:self.robot.position[1]=goal[1]-.49
        def read():
            if settling[0]:
                residual=[.502,.35,.15,.02,0.][min(reads[0],4)] if active[0] else .502
                self.robot.position[1]=goal[1]-residual;reads[0]+=1
            return original_read()
        def record(e):
            self.events.append(e)
            if e.get('phase')=='settling':settling[0]=True
        self.robot.arm.JointCtrl=command;self.robot.read=read
        result=self.run_startup(record)
        self.assertEqual(result['result'],'initial_pose_ready',result)
        self.assertTrue(active[0],'do not replace the final goal with its measured residual')
        self.assertEqual(self.robot.position,goal)

    def test_final_error_outside_tolerance_never_reports_ready(self):
        settling=[False];original=self.robot.read
        def read():
            if settling[0]:self.robot.position[1]=self.s['startup']['target_joint_deg'][1]-.502
            return original()
        def record(e):
            if e.get('phase')=='settling':settling[0]=True
        self.robot.read=read;result=self.run_startup(record)
        self.assertEqual(result['result'],'aborted')
        self.assertIn('初态稳定超时',result['reason'])
        self.assertIn('0.502',result['reason'])
        self.assertEqual(result['stop']['action'],'hold_requested')

    def test_pause_during_final_settling_still_holds(self):
        proceed=[True]
        def record(e):
            if e.get('phase')=='settling':proceed[0]=False
        result=self.run_startup(record,lambda:proceed[0])
        self.assertEqual(result['result'],'aborted')
        self.assertEqual(result['stop']['action'],'hold_requested')

if __name__=='__main__':unittest.main()
