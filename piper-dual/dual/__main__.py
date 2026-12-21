import argparse
import json
import math
import os
import signal
import sys
import tempfile
import time
from pathlib import Path

from collection.can_setup import ensure_can, idle_owner
from collection.timeline import ROOT, now
from .profile import SIDES, adapter_serial, build, device_id, read


def discover():
    for path in sorted(Path('/sys/class/net').glob('*')):
        if (path/'type').is_file() and (path/'type').read_text().strip() == '280':
            print(path.name, 'adapter_serial =', adapter_serial(path.name) or '未读到 USB 序列号')
    for path in sorted(Path('/dev/v4l/by-id').glob('usb-*-video-index0')):
        print('camera_id =', path.name, ' -> ', path.resolve())


def check_bindings(manifest):
    arms = manifest['arms']
    for field in ('can','adapter_serial'):
        values = [device_id(arms[s].get(field),s+'.'+field) for s in SIDES]
        if values[0] == values[1]:
            raise ValueError('两臂重复使用 '+field)
    for side in SIDES:
        arm = arms[side]
        if adapter_serial(arm['can']) != arm['adapter_serial']:
            raise ValueError(side+' 的 CAN 与登记的 USB 序列号不一致，请运行 discover')


def verify(manifest, profiles):
    from importlib.metadata import version
    from collection.sdk_contract import SDK_VERSION
    if version('piper-sdk') != SDK_VERSION:
        raise ValueError('需要 piper-sdk=='+SDK_VERSION)
    from piper_sdk import C_PiperInterface_V3  # verify the installed SDK interface
    import cv2, flask, ruckig
    if version('ruckig') != '0.12.2':
        raise ValueError('需要 ruckig==0.12.2')
    check_bindings(manifest)
    cameras = set()
    for side in SIDES:
        arm = manifest['arms'][side]
        can = arm['can']
        ensure_can(can, allow_activate=False)
        with idle_owner(can):
            pass
        for camera in profiles[side][0]['cameras']:
            if not os.access(camera['path'], os.R_OK | os.W_OK):
                raise ValueError(side+' 腕部相机设备不存在或无访问权限：'+camera['path'])
            node = Path(camera['path']).resolve()
            if node in cameras:
                raise ValueError('两侧腕部相机指向同一个设备')
            cameras.add(node)


def pose(can):
    from collection.piper_robot import PiperRobot
    from collection.settings import settings
    device_id(can, 'CAN')
    ensure_can(can, allow_activate=False)
    station = dict(read(ROOT/'config/station.json'),can=can)
    cfg = settings()
    with tempfile.TemporaryDirectory() as tmp:
        robot = PiperRobot(station,cfg,Path(tmp))
        try:
            deadline = now()+cfg['startup']['feedback_timeout_s']
            samples = []
            last = 0
            while now() < deadline:
                fb = robot.read()
                d = fb['device']
                stamp = d['arm_source_s']
                if not (d['arm_valid'] and not d['arm_fault'] and d['firmware_matches'] and
                        0 <= now()-stamp <= cfg['max_feedback_age_s']):
                    samples.clear()
                elif stamp > last:
                    last = stamp
                    q = [math.degrees(x) for x in fb['joint_rad']]
                    samples.append((stamp,q))
                    span = [max(v)-min(v) for v in zip(*(q for _,q in samples))]
                    if max(span) > cfg['startup']['joint_still_deg']:
                        samples = [(stamp,q)]
                    elif stamp-samples[0][0] >= cfg['startup']['settle_s']:
                        print(json.dumps(dict(can=can,adapter_serial=adapter_serial(can),
                              home_deg=[round(x,3) for x in q],xyz_m=fb['xyz_m']),indent=2))
                        return
                time.sleep(.02)
            raise ValueError('未获得连续静止且固件匹配的关节反馈')
        finally:
            robot.close()


def main():
    parser = argparse.ArgumentParser(description='PiPER 双手双臂遥操')
    parser.add_argument('command', choices=['discover','prepare-can','pose','check','mock','read-only','live'])
    parser.add_argument('--config', type=Path, default=ROOT/'config/dual.json')
    parser.add_argument('--can', help='pose 要读取的单个接口')
    parser.add_argument('--port', type=int, default=8020)
    parser.add_argument('--runs', type=Path, default=ROOT/'runs')
    args = parser.parse_args()
    if args.command == 'discover':
        discover()
        return
    if args.command == 'pose':
        pose(args.can)
        return
    manifest = read(args.config)
    if args.command == 'prepare-can':
        check_bindings(manifest)
        for side in SIDES:
            ensure_can(manifest['arms'][side]['can'], allow_activate=True)
        return
    profiles = build(manifest, args.command)
    if args.command != 'mock':
        verify(manifest, profiles)
    if args.command == 'check':
        print('双臂配置、依赖、CAN 及已登记相机路径通过。固件及实时反馈由控制进程连接后核验。')
        return
    from .controller import Pair
    from .web import application
    from werkzeug.serving import make_server, WSGIRequestHandler

    class RequestLog(WSGIRequestHandler):
        def log_request(self, code='-', size='-'):
            if str(code) == '200' and self.path.split('?')[0].startswith(('/api/control','/api/status','/api/heartbeat','/api/camera/')):
                return
            super().log_request(code, size)
    args.runs.mkdir(parents=True, exist_ok=True)
    run = Path(tempfile.mkdtemp(prefix=time.strftime('%Y%m%d-%H%M%S-')+args.command+'-',dir=str(args.runs.resolve())))
    def shutdown(*_):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM, shutdown)
    pair = Pair(args.command, profiles, run)
    try:
        with make_server('127.0.0.1', args.port, application(pair,manifest), threaded=True, request_handler=RequestLog) as server:
            print('双臂',args.command,'http://127.0.0.1:'+str(server.server_port),'日志',run,flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        pair.close()


if __name__ == '__main__':
    try:
        main()
    except (ValueError, KeyError, OSError, ImportError) as exc:
        sys.exit('启动失败：'+str(exc))
