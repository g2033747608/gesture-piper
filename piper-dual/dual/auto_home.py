"""Run one operator-requested return from the terminal through the normal web API."""
import argparse
import json
import secrets
import time
from urllib.error import HTTPError
from urllib.request import Request, build_opener, ProxyHandler


def run(url='http://127.0.0.1:8014', timeout=300):
    url=url.rstrip('/')
    opener=build_opener(ProxyHandler({}))
    headers={'Origin':url,'Content-Type':'application/json',
             'X-Piper-Client':'terminal-'+secrets.token_hex(12)}

    def request(path, body=None, timeout_s=1.5):
        data=None if body is None else json.dumps(body).encode()
        try:
            with opener.open(Request(url+path,data=data,headers=headers),timeout=timeout_s) as response:
                return json.load(response)
        except HTTPError as exc:
            try:
                reason=json.load(exc).get('error',str(exc))
            except ValueError:
                reason=str(exc)
            raise ValueError(reason) from exc

    info=request('/shared/info')
    if info['switching'] or info['error']:
        raise ValueError(info['error'] or '工作站正在切换任务')
    if info['selected']!='dual':
        headers['X-Station-Token']=info['token']
        request('/shared/select',{'selected':'dual','generation':info['generation']},timeout_s=40)
    print('正在读取双臂反馈……',flush=True)
    deadline=time.monotonic()+20
    while True:
        state=request('/api/status')
        if state['active'] or state['home'] or state['stopping']:
            raise ValueError('已有遥操或回初态正在运行，请等待当前操作结束')
        if state['mode'] not in ('live','mock'):
            raise ValueError('当前处于只读模式，请检查双臂配置')
        if all(a['arm_healthy'] for a in state['arms'].values()):
            break
        if time.monotonic()>=deadline:
            raise TimeoutError('双臂反馈未就绪，请检查供电和 CAN 连接')
        time.sleep(.2)
    headers['X-Piper-Session']=request('/api/config')['nonce']
    generation=state['generation']
    print('开始自动回初态：左臂 → 右臂，关节和夹爪依次到位。',flush=True)
    request('/api/home',{'side':'both','generation':generation})
    expected=generation+1
    deadline=time.monotonic()+timeout
    previous=None
    while time.monotonic()<deadline:
        request('/api/heartbeat',{})
        state=request('/api/status')
        if state['generation']!=expected:
            raise ValueError(state['reason'] or '回初态被其他操作取消')
        phase=tuple(a['phase'] for a in state['arms'].values())
        if phase!=previous:
            print(' / '.join(('左臂' if side=='left' else '右臂')+' '+arm['label']
                            for side,arm in state['arms'].items()),flush=True)
            previous=phase
        if state['home'] is None:
            if not state['task_ready']:
                raise ValueError(state['reason'] or '尚未确认双臂到位')
            print('双臂已回到初态，'+
                  '，'.join(('左爪' if side=='left' else '右爪')+f" {arm['width_m']*1000:.1f} mm"
                           for side,arm in state['arms'].items()),flush=True)
            print('控制网页 '+url,flush=True)
            return state
        time.sleep(.2)
    # The owner's heartbeat lease expires and the coordinator requests a hold.
    raise TimeoutError('回初态等待超时，已停止续发本次操作心跳')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8014')
    args=parser.parse_args()
    try:
        run(args.url)
    except (ValueError,OSError,TimeoutError,KeyboardInterrupt) as exc:
        print('自动回初态未完成：'+str(exc),flush=True)
        raise SystemExit(1)


if __name__=='__main__':
    main()
