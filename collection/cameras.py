from .settings import settings
import os
import re
import threading
import time
from pathlib import Path
import cv2
import numpy as np
from .timeline import now

class Camera:
    def __init__(self, spec, station, mock, on_frame):
        self.name=spec['name']
        if not re.fullmatch(r'[a-z][a-z0-9_]*',self.name):
            raise ValueError("invalid camera name")
        self.stop=threading.Event()
        self.jpeg=None
        self.last=0.
        self.error=None
        self.count=0
        self.info=dict(spec)
        self.size=(station['image_width'],station['image_height'])
        self.fps=station['camera_fps']
        self.cap=None
        def open_capture():
            self.cap=cv2.VideoCapture(spec['path'],cv2.CAP_V4L2)
            if not self.cap.isOpened():
                self.cap.release()
                raise ValueError("无法打开相机 "+spec['path'])
            pixel_format = spec.get('pixel_format')
            if pixel_format is not None:
                if not isinstance(pixel_format, str) or not re.fullmatch(r'[A-Z0-9 ]{4}', pixel_format):
                    self.cap.release()
                    raise ValueError("相机 pixel_format 需要四字符格式，例如 MJPG")
                if not self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*pixel_format)):
                    self.cap.release()
                    raise ValueError("相机无法设置图像格式 " + pixel_format)
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,self.size[0])
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT,self.size[1])
            self.cap.set(cv2.CAP_PROP_FPS,self.fps)
            self.info.update(path_resolved=os.path.realpath(spec['path']),backend='V4L2',
                             driver_fps=self.cap.get(cv2.CAP_PROP_FPS),
                             pixel_format_actual=int(self.cap.get(cv2.CAP_PROP_FOURCC)).to_bytes(4,'little').decode('ascii',errors='replace'))
            node=Path('/sys/class/video4linux')/Path(self.info['path_resolved']).name/'device'
            self.info['usb_serial']=None
            for parent in node.resolve().parents:
                try:
                    self.info['usb_serial']=(parent/'serial').read_text().strip()
                    break
                except (FileNotFoundError,PermissionError):
                    continue
        if not mock:open_capture()
        def capture():
            quality=settings('data_quality')
            fast_retries=quality['scene_camera_startup_retries']
            attempts=0
            try:
                while not self.stop.is_set():
                    if mock:
                        if self.stop.wait(1/self.fps):break
                        frame=np.zeros((self.size[1],self.size[0],3),np.uint8)
                        cv2.putText(frame,'MOCK '+str(self.count),(40,100),0,1,(50,220,140),2)
                    else:
                        try:
                            if self.cap is None:
                                open_capture()
                            ok,frame=self.cap.read()
                            if not ok:
                                raise IOError("相机读取中断")
                        except (OSError, ValueError, cv2.error) as exc:
                            if self.count or not fast_retries:
                                raise
                            attempts += 1
                            self.error = '腕部相机等待首帧，正在重连：' + str(exc)
                            if self.cap is not None:
                                self.cap.release()
                                self.cap = None
                            backoff = 2 ** min(3, max(0, attempts - fast_retries))
                            delay = max(.01, quality['scene_camera_retry_delay_s']) * backoff
                            if self.stop.wait(delay):
                                break
                            continue
                    t=now()
                    if frame.shape!=(self.size[1],self.size[0],3):
                        raise ValueError("相机分辨率与配置不同")
                    self.count+=1
                    on_frame(self.name,self.count,t,frame)
                    ok,buf=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,75])
                    if not ok:raise IOError("预览编码失败")
                    self.jpeg=buf.tobytes()
                    self.last=t
                    self.error=None
            except Exception as exc:
                self.error=str(exc)
            finally:
                if self.cap is not None:self.cap.release()
        self.thread=threading.Thread(target=capture,daemon=True)
        self.thread.start()

    def healthy(self):
        return self.jpeg is not None and not self.error and now()-self.last<settings('data_quality')['camera_max_age_s']

    def close(self):
        self.stop.set()
        self.thread.join(2)
