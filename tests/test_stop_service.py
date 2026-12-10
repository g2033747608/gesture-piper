import threading
import unittest
from types import SimpleNamespace

from collection.service import Station, application
from collection.settings import settings


class StopServiceTests(unittest.TestCase):
    def test_pause_does_not_wait_for_save_operation_lock(self):
        called=[]
        station=SimpleNamespace(token='test-token',owner='test-client',safety=settings(),
                                operations=threading.Lock(),
                                op=lambda name,data: called.append(name) or {'ok':True})
        app=application(station)
        responses=[]
        def request():
            with app.test_client() as client:
                responses.append(client.post('/api/pause',json={},base_url='http://127.0.0.1',
                    headers={'X-Piper-Session':'test-token','X-Piper-Client':'test-client'}))
        station.operations.acquire()
        thread=threading.Thread(target=request)
        try:
            thread.start();thread.join(.5)
            finished=not thread.is_alive()
        finally:
            station.operations.release();thread.join(2)
        self.assertTrue(finished,'stop queued behind the recording operation')
        self.assertEqual(responses[0].status_code,200)
        self.assertEqual(called,['pause'])

    def test_racing_arm_reply_cannot_restore_a_cancelled_lease(self):
        station=object.__new__(Station)
        station.safety={}
        station.cameras={'camera':SimpleNamespace(healthy=lambda:True)}
        station.ep=None;station.lease=None
        station.control_lock=threading.Lock();station.pause_generation=0
        arm_started=threading.Event();release_arm=threading.Event();calls=[]
        def request(op,**values):
            calls.append(op)
            if op=='arm':
                arm_started.set()
                if not release_arm.wait(2):raise TimeoutError('test arm reply')
            return {'ok':True}
        station.bridge=SimpleNamespace(request=request)
        results=[]
        thread=threading.Thread(target=lambda:results.append(station.op('arm',{'bound':True})))
        thread.start()
        try:
            self.assertTrue(arm_started.wait(1))
            self.assertTrue(station.op('pause',{})['ok'])
        finally:
            release_arm.set();thread.join(2)
        self.assertFalse(results[0]['ok'])
        self.assertIsNone(station.lease)
        self.assertEqual(calls,['arm','pause','pause'])

    def test_pause_still_requires_session_and_owner(self):
        station=SimpleNamespace(token='test-token',owner='test-client',safety=settings(),
                                operations=threading.Lock(),op=lambda *args: self.fail('unauthorized stop'))
        with application(station).test_client() as client:
            self.assertEqual(client.post('/api/pause',json={},base_url='http://127.0.0.1').status_code,403)
            self.assertEqual(client.post('/api/pause',json={},base_url='http://127.0.0.1',
                headers={'X-Piper-Session':'test-token','X-Piper-Client':'other-client'}).status_code,409)
