import math
import socket
import struct
import threading
import time


class PiperFeedback:
    identifiers = (0x2A5, 0x2A6, 0x2A7, 0x2A8)

    def __init__(self, interface):
        if not hasattr(socket, "AF_CAN"):
            raise ValueError("读取 Piper CAN 反馈需要 Ubuntu SocketCAN")
        self.interface = interface
        self.latest = {}
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.channel = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            filters = b"".join(struct.pack("=II", identifier, 0xE00007FF) for identifier in self.identifiers)
            self.channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            self.channel.settimeout(0.25)
            self.channel.bind((interface,))
        except Exception:
            self.channel.close()
            raise
        self.worker = threading.Thread(target=self._read, daemon=True)
        self.worker.start()

    def _read(self):
        while not self.stop.is_set():
            try:
                frame = self.channel.recv(16)
            except socket.timeout:
                continue
            except OSError:
                return
            identifier, length, payload = struct.unpack("=IB3x8s", frame)
            if identifier not in self.identifiers or length != 8:
                continue
            with self.lock:
                self.latest[identifier] = (time.monotonic(), payload)

    def snapshot(self, now):
        with self.lock:
            latest = dict(self.latest)
        fresh = {key: payload for key, (stamp, payload) in latest.items() if 0 <= now - stamp <= 0.25}
        angles = None
        if all(key in fresh for key in self.identifiers[:3]):
            angles = [math.radians(value / 1000) for key in self.identifiers[:3]
                      for value in struct.unpack(">ii", fresh[key])]
        width = struct.unpack_from(">i", fresh[0x2A8])[0] / 1e6 if 0x2A8 in fresh else None
        return {"joint_rad": angles, "gripper_width_m": width,
                "packet_recv_monotonic_s": {hex(key): latest[key][0] for key in fresh}}

    def close(self):
        self.stop.set()
        self.worker.join(timeout=1)
        self.channel.close()
