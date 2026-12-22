"""Serve the original station frontend at one origin and one hardware backend at a time."""
import argparse
import http.client
import json
import os
import secrets
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from urllib.parse import urlsplit

from flask import Flask, Response, abort, jsonify, request, send_from_directory
from werkzeug.serving import make_server, WSGIRequestHandler
from collection.timeline import ROOT
from .profile import build, read


class StationSwitch:
    def __init__(self, single_root, mode, logs, auto_single=False):
        self.single_root, self.mode, self.logs = single_root, mode, logs
        self.auto_single = auto_single
        self.lock = threading.RLock()
        self.writes = 0
        self.switching = False
        self.selected = self.process = self.port = None
        self.error = self.calibration = ''
        self.token = secrets.token_urlsafe(24)
        self.generation = 0

    def state(self):
        with self.lock:
            error = self.error
            if self.process and self.process.poll() is not None:
                error = '设备服务已退出。切换任务模式可重新连接。'
            return dict(selected=self.selected, generation=self.generation, token=self.token,
                        error=error, calibration=self.calibration, switching=self.switching)

    def exchange(self, method, path, data=None, headers=None, timeout=8):
        connection = http.client.HTTPConnection('127.0.0.1', self.port, timeout=timeout)
        try:
            connection.request(method,path,body=data,headers=headers or {})
            reply = connection.getresponse()
            return reply.status, reply.getheader('Content-Type'), reply.read()
        finally:
            connection.close()

    def status(self):
        code, _, raw = self.exchange('GET','/api/status',timeout=2)
        if code != 200:
            raise ValueError('无法确认设备状态')
        return json.loads(raw)

    def idle(self):
        if not self.process or self.process.poll() is not None:
            return
        st = self.status()
        phases = [a['phase'] for a in st['arms'].values()] if self.selected=='dual' else [st['runtime']['phase']]
        if (any(st.get(k) for k in ('active','armed','episode','home','stopping')) or
                any(p not in ('read-only','waiting','ready','paused','fault','limit_hold','failed','offline')
                    for p in phases)):
            raise ValueError('先停止遥操，等待回初态结束，并保存正在录制的任务。')

    def stop(self):
        process = self.process
        if process and process.poll() is None:
            process.terminate()
            process.wait(timeout=12)
        self.process = None

    def launch(self, selected):
        mode = self.mode
        self.calibration = ''
        with socket.socket() as probe:
            probe.bind(('127.0.0.1',0))
            self.port = probe.getsockname()[1]
        if selected=='single':
            cwd = self.single_root
            if not (cwd/'collection/__main__.py').is_file():
                raise ValueError('找不到已安装的单臂项目 '+str(cwd))
            args=['-m','collection','--mode',mode,'--operator','operator01','--engineering',
                  '--sdk-python',sys.executable]
            if not self.auto_single: args.append('--wait-for-home')
            if mode=='live': args.append('--prepare-can')
        else:
            cwd = ROOT
            if mode=='live':
                try:
                    build(read(ROOT/'config/dual.json'), 'live')
                except (ValueError,KeyError,TypeError) as exc:
                    self.calibration = str(exc)
                    mode='read-only'
            args=['-m','dual',mode]
        self.auto_single=False
        self.logs.mkdir(parents=True,exist_ok=True)
        with (self.logs/(selected+'.log')).open('a') as log:
            self.process=subprocess.Popen([sys.executable,'-B','-u',*args,'--port',str(self.port)],cwd=cwd,
                stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=time.monotonic()+20
        while time.monotonic()<deadline and self.process.poll() is None:
            try:
                self.status()
                return
            except (OSError,ValueError,http.client.HTTPException):
                time.sleep(.12)
        raise ValueError('设备服务启动失败，详情见 '+str(self.logs/(selected+'.log')))

    def select(self, selected, generation):
        with self.lock:
            if selected not in ('single','dual') or type(generation) is not int or generation != self.generation:
                raise ValueError('任务模式已变化，请刷新网页')
            if self.switching or self.writes:
                raise ValueError('正在处理设备操作，请稍后切换')
            if self.selected==selected and self.process and self.process.poll() is None and not self.error:
                return
            self.switching=True
        try:
            self.idle()
            self.stop()
            self.selected=selected
            self.generation+=1
            self.error=''
            try:
                self.launch(selected)
            except Exception as exc:
                self.error=str(exc)
                self.stop()
                raise
        finally:
            with self.lock: self.switching=False


def application(hub):
    app=Flask(__name__, static_folder=None)
    app.config['MAX_CONTENT_LENGTH']=32*1024*1024

    @app.before_request
    def local_only():
        if urlsplit('//'+request.host).hostname not in ('127.0.0.1','localhost','::1'):
            abort(403)
        if request.method=='POST' and request.headers.get('Origin')!=request.host_url.rstrip('/'):
            abort(403)

    @app.after_request
    def fresh(response):
        response.headers['Cache-Control']='no-store'
        return response

    @app.get('/')
    def index():
        root=ROOT if hub.selected=='dual' else hub.single_root
        return send_from_directory(str(root/'web'),'single_pick.html')

    @app.get('/assets/<path:name>')
    def assets(name):
        root=ROOT if hub.selected=='dual' else hub.single_root
        return send_from_directory(str(root/'web'),name)

    @app.get('/shared/info')
    def info():
        return jsonify(hub.state())

    @app.post('/shared/select')
    def select():
        if request.headers.get('X-Station-Token')!=hub.token:abort(403)
        body=request.get_json()
        if not isinstance(body,dict):abort(400)
        try:hub.select(body.get('selected'),body.get('generation'))
        except (ValueError,OSError,subprocess.TimeoutExpired) as exc:return jsonify(error=str(exc)),409
        return jsonify(ok=True)

    @app.route('/api/<path:name>',methods=['GET','POST'])
    def backend(name):
        write=request.method=='POST'
        with hub.lock:
            if hub.switching or not hub.process or hub.process.poll() is not None:
                return jsonify(error='设备服务正在切换或已退出'),503
            if write:hub.writes+=1
            port=hub.port
        try:
            headers={k:v for k,v in request.headers if k in ('Host','Origin','Content-Type','X-Piper-Session','X-Piper-Client')}
            # Pin reads to their original backend as well, even across a concurrent switch.
            conn=http.client.HTTPConnection('127.0.0.1',port,timeout=120 if name in ('save','partial') else 15)
            try:
                conn.request(request.method,request.full_path.rstrip('?'),body=request.get_data() if write else None,headers=headers)
                r=conn.getresponse()
                return Response(r.read(),status=r.status,content_type=r.getheader('Content-Type'))
            finally:conn.close()
        except (OSError,http.client.HTTPException) as exc:
            return jsonify(error='设备连接中断：'+str(exc)),503
        finally:
            if write:
                with hub.lock:hub.writes-=1
    return app


def main():
    p=argparse.ArgumentParser()
    single=ROOT.parent if (ROOT.parent/'collection/service.py').is_file() else Path.home()/'piper'
    p.add_argument('--single-root',type=Path,default=Path(os.environ.get('PIPER_SINGLE_ROOT') or single))
    p.add_argument('--mode',choices=['mock','live','read-only'],default='live')
    p.add_argument('--first',choices=['single','dual'],default='dual')
    p.add_argument('--auto-single',action='store_true')
    p.add_argument('--auto-dual',action='store_true')
    p.add_argument('--port',type=int,default=8014)
    a=p.parse_args()
    hub=StationSwitch(a.single_root.resolve(),a.mode,ROOT/'runs/shared',a.auto_single)
    class Log(WSGIRequestHandler):
        def log_request(self,code='-',size='-'):
            if str(code)!='200':super().log_request(code,size)
    def stop(*_):raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,stop)
    try:
        with make_server('127.0.0.1',a.port,application(hub),threaded=True,request_handler=Log) as server:
            try:hub.select(a.first,0)
            except (OSError,ValueError) as exc:print(exc,flush=True)
            print('PiPER 单 / 双臂工作站 http://127.0.0.1:'+str(server.server_port),flush=True)
            if a.auto_dual:
                from .auto_home import run
                def initialize():
                    try:run('http://127.0.0.1:'+str(server.server_port))
                    except (OSError,ValueError,TimeoutError) as exc:
                        print('自动回初态未完成：'+str(exc),flush=True)
                threading.Thread(target=initialize,daemon=True).start()
            server.serve_forever()
    except KeyboardInterrupt:pass
    finally:hub.stop()


if __name__=='__main__':main()
