import copy,threading,time,unittest
from unittest.mock import patch
from collection.robot_bridge import run
from collection.startup import run as initialize
from collection.settings import settings
from collection.timeline import config,now
from test_startup import StartupRobot,STARTUP_TEST_TARGET
from test_stop_behavior import Input,Output

class StartupBridgeTests(unittest.TestCase):
    def test_one_controller_runs_startup_then_teleop_with_new_reference(self):
        station,safety,_=config();safety['startup'].update(preflight_s=.005,poll_s=.001,settle_s=.005)
        safety['startup']['target_joint_deg']=list(STARTUP_TEST_TARGET)
        robot=StartupRobot(now);src=Input();out=Output();errors=[]
        robot.position=list(STARTUP_TEST_TARGET);robot.position[1:3]=[-1.92,1.263]
        def loop():
            try:run(robot,'live',station,safety,src,out,initialize=True)
            except Exception as exc:errors.append(exc)
        thread=threading.Thread(target=loop,daemon=True);thread.start()
        def event(predicate):
            until=time.monotonic()+3
            while True:
                e=out.rows.get(timeout=max(.001,until-time.monotonic()))
                if predicate(e):return e
        try:
            event(lambda e:e['kind']=='feedback')
            src.rows.put(dict(op='arm',id='early',lease='early'))
            self.assertFalse(event(lambda e:e.get('id')=='early')['ok'])
            src.rows.put(dict(op='initialize',id='init'))
            ready=event(lambda e:e['kind']=='startup_complete')
            self.assertTrue(ready['ok'],ready);self.assertTrue(ready['runtime']['teleop_ready'])
            self.assertNotEqual(ready['reference']['rpy_rad'],settings()['reference']['rpy_rad'])
            self.assertEqual(safety['trial']['reference'],ready['reference'])
            src.rows.put(dict(op='arm',id='arm',lease='operator'))
            self.assertTrue(event(lambda e:e.get('id')=='arm')['ok'])
            src.rows.put(dict(op='pause',id='pause'))
            self.assertEqual(event(lambda e:e.get('id')=='pause')['stop']['action'],'hold_requested')
            robot.position=[12,62,-42,10,35,-25]
            src.rows.put(dict(op='initialize',id='return'))
            returned=event(lambda e:e['kind']=='startup_complete')
            self.assertTrue(returned['ok'],returned)
            self.assertIsNone(returned['stop'])
            self.assertEqual(robot.position,safety['startup']['target_joint_deg'])
            self.assertFalse(event(lambda e:e['kind']=='feedback')['armed'])
            src.rows.put(dict(op='arm',id='after-return',lease='new-operator'))
            self.assertTrue(event(lambda e:e.get('id')=='after-return')['ok'])
        finally:
            src.rows.put(None);thread.join(3)
        self.assertFalse(thread.is_alive());self.assertEqual(errors,[])
        self.assertEqual(len([c for c in robot.calls if c[0]=='enable']),1)

    def test_parent_disconnect_cancels_startup_before_a_later_waypoint(self):
        station,safety,_=config();robot=StartupRobot(now);src=Input();out=Output()
        entered=threading.Event();finished=[]
        def interrupted(robot,station,safety,record,may_continue):
            entered.set()
            until=now()+2
            while may_continue() and now()<until:time.sleep(.001)
            finished.append(not may_continue())
            return dict(result='aborted',reason='cancelled',feedback=robot.read())
        with patch('collection.robot_bridge.initialize_robot',side_effect=interrupted):
            thread=threading.Thread(target=run,args=(robot,'live',station,safety,src,out),kwargs={'initialize':True},daemon=True)
            thread.start();src.rows.put(dict(op='initialize',id='init'))
            self.assertTrue(entered.wait(2));src.rows.put(None);thread.join(3)
        self.assertFalse(thread.is_alive());self.assertEqual(finished,[True]);self.assertEqual(robot.calls,[])

    def test_return_discards_queued_motion_but_pause_cancels_return(self):
        from collection.robot_bridge import CommandInbox
        inbox=CommandInbox()
        inbox.put(dict(op='control'));inbox.put(dict(op='initialize'))
        _,cancelled=inbox.get(0);self.assertTrue(cancelled)
        _,cancelled=inbox.get(0);self.assertFalse(cancelled)
        inbox.put(dict(op='pause'));self.assertFalse(inbox.active_motion_allowed())
        msg,_=inbox.get(0);self.assertEqual(msg['op'],'pause')
