import time
import unittest
from unittest.mock import patch

import numpy as np
from collection.cameras import Camera


class Capture:
    def __init__(self, good=False, fail_after_frame=False):
        self.good=good;self.fail_after_frame=fail_after_frame
        self.reads=0;self.released=False;self.properties={}
    def isOpened(self):return True
    def set(self,key,value):self.properties[key]=value;return True
    def get(self,key):return self.properties.get(key,0)
    def read(self):
        time.sleep(.005);self.reads+=1
        ok=self.good and (not self.fail_after_frame or self.reads==1)
        return (True,np.zeros((48,64,3),dtype=np.uint8)) if ok else (False,None)
    def release(self):self.released=True


class CameraStartupTests(unittest.TestCase):
    def camera(self):
        return Camera(dict(name='policy_rgb',path='/dev/video4',pixel_format='MJPG'),
                      dict(image_width=64,image_height=48,camera_fps=30),False,lambda *args:None)

    def policy(self,retries=2):
        return dict(camera_max_age_s=.5,scene_camera_startup_retries=retries,
                    scene_camera_retry_delay_s=.005)

    def test_first_read_failure_reopens_same_camera_and_recovers_preview(self):
        caps=[Capture(),Capture(good=True)]
        with patch('collection.cameras.settings',return_value=self.policy()), \
             patch('collection.cameras.cv2.VideoCapture',side_effect=caps) as opened:
            cam=self.camera()
            try:
                end=time.monotonic()+1
                while not cam.healthy() and time.monotonic()<end:time.sleep(.005)
                self.assertTrue(cam.healthy(),cam.error)
                self.assertEqual(opened.call_count,2)
                self.assertEqual(opened.call_args_list[0],opened.call_args_list[1])
                self.assertTrue(caps[0].released)
                self.assertEqual(caps[0].properties,caps[1].properties)
            finally:cam.close()

    def test_late_first_frame_after_three_timeouts_recovers(self):
        caps=[Capture(),Capture(),Capture(),Capture(good=True)]
        with patch('collection.cameras.settings',return_value=self.policy()), \
             patch('collection.cameras.cv2.VideoCapture',side_effect=caps) as opened:
            cam=self.camera()
            try:
                end=time.monotonic()+2
                while not cam.healthy() and time.monotonic()<end:time.sleep(.005)
                self.assertTrue(cam.healthy(),cam.error)
                self.assertEqual(opened.call_count,4)
                self.assertTrue(all(c.released for c in caps[:3]))
            finally:cam.close()

    def test_runtime_disconnect_does_not_hide_recording_failure(self):
        cap=Capture(good=True,fail_after_frame=True)
        with patch('collection.cameras.settings',return_value=self.policy()), \
             patch('collection.cameras.cv2.VideoCapture',return_value=cap) as opened:
            cam=self.camera();cam.thread.join(1)
            try:
                self.assertEqual(cam.count,1)
                self.assertEqual(opened.call_count,1)
                self.assertFalse(cam.healthy());self.assertEqual(cam.error,'相机读取中断')
            finally:cam.close()

    def test_zero_retries_preserves_fail_once_behavior(self):
        with patch('collection.cameras.settings',return_value=self.policy(0)), \
             patch('collection.cameras.cv2.VideoCapture',return_value=Capture()) as opened:
            cam=self.camera();cam.thread.join(1)
            try:self.assertEqual(opened.call_count,1);self.assertFalse(cam.healthy())
            finally:cam.close()


if __name__=='__main__':unittest.main()
