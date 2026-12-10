import json
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


class Episode:
    def __init__(self, root, fps, source, hand_camera, feedback):
        self.key = uuid.uuid4().hex
        self.path = root / (self.key + ".partial")
        self.path.mkdir(parents=True)
        self.fps = fps
        self.writers = {}
        self.sizes = {}
        self.counts = {"hand": 0, "scene": 0}
        self.last_hand_time = None
        self.started = time.monotonic()
        self.last_upload = self.started
        self.metadata = {
            "schema": "piper-camera-check-v1", "task_id": "piper_single_pick",
            "episode_id": self.key, "status": "partial", "kind": "camera_check",
            "scene_source": source, "hand_source": hand_camera,
            "robot_commands_sent": False, "robot_feedback": feedback, "nominal_video_fps": fps,
            "started_utc": datetime.now(timezone.utc).isoformat(),
            "server_start_monotonic_s": self.started,
        }
        write_json(self.path / "episode.json", self.metadata)
        self.log = (self.path / "frames.jsonl").open("x", encoding="utf-8", buffering=1)

    def frame(self, stream, pixels, stamp, details=None):
        size = pixels.shape[1], pixels.shape[0]
        if stream not in self.writers:
            writer = cv2.VideoWriter(str(self.path / (stream + ".avi")),
                                     cv2.VideoWriter_fourcc(*"MJPG"), self.fps, size)
            if not writer.isOpened():
                raise OSError("无法创建视频：" + stream)
            self.writers[stream] = writer
            self.sizes[stream] = size
        if self.sizes[stream] != size:
            raise ValueError("录制期间画面尺寸发生变化")
        self.writers[stream].write(pixels)
        event = {"stream": stream, "index": self.counts[stream], "server_monotonic_s": stamp}
        event.update(details or {})
        self.log.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + "\n")
        self.counts[stream] += 1

    def finish(self, reason=None):
        for writer in self.writers.values():
            writer.release()
        self.log.close()
        if not reason:
            for stream, count in self.counts.items():
                reader = cv2.VideoCapture(str(self.path / (stream + ".avi"))) if count else None
                try:
                    if not reader or not reader.read()[0] or int(reader.get(cv2.CAP_PROP_FRAME_COUNT)) != count:
                        reason = "视频缺失或帧数不符：" + stream
                        break
                finally:
                    if reader is not None:
                        reader.release()
        self.metadata.update(status="incomplete" if reason else "saved", reason=reason,
                             frames=self.counts, sizes=self.sizes,
                             ended_server_monotonic_s=time.monotonic())
        write_json(self.path / "episode.json", self.metadata)
        if not reason:
            self.path.rename(self.path.with_name(self.key))
        return self.metadata


class Capture:
    def __init__(self, output, device, fps, demo=False, feedback=None):
        self.output = Path(output)
        self.device = device
        self.fps = fps
        self.demo = demo
        self.feedback = feedback
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.episode = None
        self.preview = None
        self.preview_time = 0
        self.error = "正在打开场景相机"
        self.last_result = {}

    def start_camera(self):
        self.camera = threading.Thread(target=self._camera, daemon=True)
        self.camera.start()
        self.guard = threading.Thread(target=self._watch, daemon=True)
        self.guard.start()

    def _camera(self):
        reader = None
        try:
            if not self.demo:
                source = int(self.device) if str(self.device).isdecimal() else self.device
                reader = cv2.VideoCapture(source)
                if not reader.isOpened():
                    raise OSError("无法打开场景相机，请核对 --scene-device 和相机访问权限")
                reader.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                reader.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                reader.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            next_sample = time.monotonic()
            while not self.stop.is_set():
                if reader is None:
                    pixels = np.full((480, 640, 3), (57, 47, 32), np.uint8)
                    cv2.putText(pixels, f"DEMO  {time.monotonic():.2f}", (40, 250),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.2, (220, 230, 240), 2)
                else:
                    ok, pixels = reader.read()
                    if not ok:
                        raise OSError("场景相机读帧失败，请重新连接后重启采集")
                stamp = time.monotonic()
                if reader is not None and stamp < next_sample:
                    continue
                ok, encoded = cv2.imencode(".jpg", pixels)
                if not ok:
                    raise OSError("场景帧编码失败")
                with self.lock:
                    self.preview, self.preview_time, self.error = encoded.tobytes(), stamp, ""
                    if self.episode and stamp >= self.episode.started:
                        state = self.feedback.snapshot(time.monotonic()) if self.feedback else None
                        self.episode.frame("scene", pixels, stamp, {"robot_feedback": state})
                next_sample = stamp + 1 / self.fps
                if reader is None:
                    self.stop.wait(max(0, next_sample - time.monotonic()))
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
                self._finish(self.error)
        finally:
            if reader is not None:
                reader.release()

    def _watch(self):
        while not self.stop.wait(0.5):
            with self.lock:
                if self.episode and time.monotonic() - self.episode.last_upload > 10:
                    self._finish("人手帧中断超过 10 秒")
                elif self.episode and not self.scene_ready():
                    self._finish("场景帧已中断")

    def scene_ready(self):
        return not self.error and time.monotonic() - self.preview_time < 2

    def begin(self, hand_camera):
        with self.lock:
            if self.episode or not self.scene_ready():
                raise ValueError("请确认场景相机就绪，且当前试录已结束")
            interface = self.feedback.interface if self.feedback else None
            self.episode = Episode(self.output, self.fps, "demo" if self.demo else self.device,
                                   hand_camera, interface)
            return self.episode.key

    def require(self, key):
        if not self.episode or self.episode.key != key:
            raise ValueError("试录已结束或编号不匹配")
        return self.episode

    def _finish(self, reason):
        if self.episode:
            episode, self.episode = self.episode, None
            self.last_result = episode.finish(reason)
        return self.last_result

    def close(self):
        self.stop.set()
        with self.lock:
            self._finish("采集服务已关闭")
        self.camera.join(timeout=2)
        self.guard.join(timeout=2)
        if self.feedback:
            self.feedback.close()
