"""Prepare Linux SocketCAN before the SDK starts; never send robot commands.

Only a DOWN interface may be configured. An existing UP interface is inspected
without resetting it. The same ownership lock as PiperRobot prevents changes
while another collection process owns the arm.
"""
import argparse
import json
import os
import re
import subprocess
from contextlib import contextmanager
from pathlib import Path
from .sdk_contract import CAN_BITRATE


def read_link(name,runner=subprocess.run):
    try:
        result=runner(['ip','-json','-details','link','show','dev',name],
                      capture_output=True,text=True,timeout=5)
    except FileNotFoundError:
        raise ValueError('找不到系统 ip 命令，请检查 Ubuntu 的 iproute2 安装')
    except subprocess.TimeoutExpired:
        raise ValueError('读取 CAN 接口状态超时')
    if result.returncode:
        raise ValueError('CAN 接口 %s 不存在或无法查询；检查 USB 接线和 config/station.json 的 can 字段：%s'%
                         (name,result.stderr.strip()))
    rows=json.loads(result.stdout)
    if len(rows)!=1 or rows[0].get('ifname')!=name:raise ValueError('CAN 接口查询结果不明确')
    return rows[0]


def validate_link(row,name):
    info=row.get('linkinfo',{})
    if info.get('info_kind')!='can':raise ValueError('%s 不是 CAN 接口'%name)
    if 'UP' not in row.get('flags',[]):return False
    data=info.get('info_data',{});bitrate=data.get('bittiming',{}).get('bitrate')
    if bitrate!=CAN_BITRATE:
        raise ValueError('%s 已启用，但速率为 %s，要求 %s；未自动重置正在使用的接口'%(name,bitrate,CAN_BITRATE))
    modes=json.dumps(data.get('ctrlmode',[])).upper().replace('_','-')
    if 'LISTEN-ONLY' in modes:
        raise ValueError('%s 处于只监听模式，不能发送控制；未自动重置接口'%name)
    if data.get('state') not in ('ERROR-ACTIVE','ERROR-WARNING','ERROR-PASSIVE'):
        raise ValueError('%s 总线状态为 %s；请先排查接线和设备，未自动复位'%(name,data.get('state')))
    return True


@contextmanager
def idle_owner(name):
    import fcntl
    runtime=Path(os.environ.get('XDG_RUNTIME_DIR','/tmp'))
    with (runtime/('piper-collection-'+name+'.lock')).open('a') as owner:
        fcntl.flock(owner,fcntl.LOCK_EX|fcntl.LOCK_NB)
        yield


def activate_link(name):
    import sys
    command=['ip','link','set','dev',name,'up','type','can',
             'bitrate',str(CAN_BITRATE),'listen-only','off']
    if os.geteuid()!=0:
        command=['sudo']+([] if sys.stdin.isatty() else ['-n'])+['--']+command
    result=subprocess.run(command)
    if result.returncode:
        raise ValueError('CAN 启用未成功。请在 Ubuntu 交互终端运行 bash scripts/start.sh，按提示输入 sudo 密码；尚未启动机械臂控制')


def ensure_can(name,allow_activate=True,inspect=read_link,activate=activate_link,
               owner=idle_owner,report=print):
    if not isinstance(name,str) or not re.fullmatch(r'[a-zA-Z0-9_-]+',name):raise ValueError('CAN 接口名称无效')
    row=inspect(name)
    if validate_link(row,name):
        report('[CAN就绪] %s 已启用，%d bit/s；保留现有配置'%(name,CAN_BITRATE))
        return dict(activated=False,interface=name)
    if not allow_activate:raise ValueError('%s 未启用；运行 bash scripts/start.sh 可在启动前准备 CAN'%name)
    try:
        with owner(name):
            row=inspect(name)
            if validate_link(row,name):return dict(activated=False,interface=name)
            report('[CAN准备] %s 未启用，准备设置为 %d bit/s；若提示 sudo 密码，请在此终端输入。此步骤不发送机械臂运动指令。'%(name,CAN_BITRATE))
            activate(name)
            if not validate_link(inspect(name),name):raise ValueError('%s 设置后仍未启用'%name)
    except BlockingIOError:
        raise ValueError('%s 被其他采集程序占用，请正常退出旧程序后再准备 CAN'%name)
    report('[CAN就绪] %s 已启用，%d bit/s'%(name,CAN_BITRATE))
    return dict(activated=True,interface=name)


def main():
    from .timeline import ROOT,read
    parser=argparse.ArgumentParser(description='检查/启用 CAN 通信，不使能、不运动机械臂')
    parser.add_argument('--activate',action='store_true',help='接口未启用时请求 sudo 设置；默认只检查')
    args=parser.parse_args()
    try:ensure_can(read(ROOT/'config/station.json')['can'],allow_activate=args.activate)
    except (ValueError,OSError) as exc:parser.exit(1,'[CAN未就绪] '+str(exc)+'\n')


if __name__=='__main__':main()
