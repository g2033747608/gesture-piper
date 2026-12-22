import copy,threading,unittest
from types import SimpleNamespace
from unittest.mock import Mock
from collection.service import Station
from collection.settings import settings

class ServiceStartupTests(unittest.TestCase):
    def home_station(self):
        s=object.__new__(Station);s.mode='live';s.offline=False;s.ep=None
        s.armed=False;s.lease=None;s.lock=threading.RLock();s.control_lock=threading.Lock()
        s.runtime=dict(phase='ready',teleop_ready=True,initialized=True)
        s.bridge=Mock();s.pose=SimpleNamespace(samples=[])
        return s
    def test_home_is_async_and_locks_teleop_until_completion(self):
        s=self.home_station();result=s.op('home',{})
        self.assertTrue(result['accepted'])
        s.bridge.initialize.assert_called_once_with(open_gripper=True,release_held=False)
        self.assertFalse(s.runtime['teleop_ready']);self.assertFalse(s.runtime['initialized'])
        with self.assertRaisesRegex(ValueError,'正在回初态'):s.op('home',{})
        s.bridge.initialize.assert_called_once()
    def test_only_explicit_boolean_authorizes_release(self):
        for value,expected in [(True,True),('true',False),(1,False)]:
            s=self.home_station()
            s.op('home',{'release_held':value})
            s.bridge.initialize.assert_called_once_with(open_gripper=True,release_held=expected)
    def test_home_does_not_interrupt_recording_or_active_teleop(self):
        for key,value in [('ep',object()),('armed',True),('lease','operator'),('mode','read-only')]:
            s=self.home_station();setattr(s,key,value)
            with self.assertRaises(ValueError):s.op('home',{})
            s.bridge.initialize.assert_not_called()
    def test_failed_home_submission_does_not_leave_false_busy_status(self):
        s=self.home_station();s.bridge.initialize.side_effect=OSError('pipe closed')
        with self.assertRaises(OSError):s.op('home',{})
        self.assertEqual(s.runtime['phase'],'failed');self.assertFalse(s.runtime['teleop_ready'])
    def test_start_only_requests_initialization_once_and_live_only(self):
        for mode in ('live','mock','read-only'):
            station=object.__new__(Station);station.mode=mode;station.safety=settings()
            station.start_requested=False;station.offline=False;station.bridge=Mock()
            station.start();station.start()
            self.assertEqual(station.bridge.initialize.call_count,1 if mode=='live' else 0)
    def test_paused_auto_start_setting_does_not_enable(self):
        station=object.__new__(Station);station.mode='live';station.safety=settings()
        station.safety['startup']['auto_initialize']=False
        station.start_requested=False;station.offline=False;station.bridge=Mock();station.start()
        station.bridge.initialize.assert_not_called()
    def test_web_arm_is_rejected_before_startup_ready(self):
        station=object.__new__(Station);station.runtime={'teleop_ready':False,'detail':'第5关节不匹配'}
        station.bridge=Mock()
        with self.assertRaisesRegex(ValueError,'第5关节'):station.op('arm',{'bound':True})
        station.bridge.request.assert_not_called()
