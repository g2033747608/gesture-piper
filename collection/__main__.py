import argparse
import sys
import signal
from .timeline import config
from .service import Station,application

def main():
    def shutdown_signal(*_):raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,shutdown_signal)
    p=argparse.ArgumentParser(description="PiPER 单臂抓放采集")
    p.add_argument('--mode',choices=('mock','read-only','live'),default='mock')
    p.add_argument('--operator',required=True)
    p.add_argument('--sdk-python',help='Ubuntu piper 环境的 Python 路径')
    p.add_argument('--teach-start',action='store_true',help='仅允许首次记录停稳的任务起点')
    p.add_argument('--engineering',action='store_true',help='将现场试录保存到 .local/checks')
    p.add_argument('--port',type=int)
    p.add_argument('--wait-for-home',action='store_true',help='启动网页和相机，等操作员点击回初态')
    p.add_argument('--prepare-can',action='store_true',help='启动前准备 CAN；未启用时在终端请求 sudo 密码')
    a=p.parse_args()
    if a.mode!='mock' and not sys.platform.startswith('linux'):p.error('真机接口需要 Ubuntu SocketCAN')
    if a.prepare_can and a.mode!='mock':
        from .can_setup import ensure_can
        try:ensure_can(config()[0]['can'])
        except (ValueError,OSError) as exc:p.exit(1,'[CAN未就绪] '+str(exc)+'\n')
    s=Station(a.mode,a.operator,a.sdk_python or (sys.executable if a.mode=='mock' else None),
              a.teach_start,a.engineering)
    try:
        from werkzeug.serving import make_server
        port=s.station['port'] if a.port is None else a.port
        with make_server('127.0.0.1',port,application(s),threaded=True) as server:
            s.shutdown=server.shutdown
            print('PiPER '+a.mode+'  http://127.0.0.1:'+str(server.server_port),flush=True)
            if not a.wait_for_home:
                s.start()
            try:server.serve_forever()
            except KeyboardInterrupt:pass
    finally:s.close()

if __name__=='__main__':main()
