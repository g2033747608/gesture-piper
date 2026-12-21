"""Open single-arm mode on an existing console without taking its control lease."""
import argparse
import json
from urllib.error import HTTPError
from urllib.request import Request, build_opener, ProxyHandler


def run(url='http://127.0.0.1:8014'):
    url = url.rstrip('/')
    opener = build_opener(ProxyHandler({}))
    headers = {'Origin': url, 'Content-Type': 'application/json'}

    def request(path, body=None):
        data = None if body is None else json.dumps(body).encode()
        try:
            with opener.open(Request(url + path, data=data, headers=headers), timeout=40) as response:
                return json.load(response)
        except HTTPError as exc:
            try:
                reason = json.load(exc).get('error', str(exc))
            except ValueError:
                reason = str(exc)
            raise ValueError(reason) from exc

    info = request('/shared/info')
    if info['switching']:
        raise ValueError('工作站正在切换任务，请等待完成')
    if info['selected'] != 'single' or info['error']:
        headers['X-Station-Token'] = info['token']
        # The existing switch checks idle state before stopping any backend.
        request('/shared/select', {'selected': 'single', 'generation': info['generation']})
    info = request('/shared/info')
    if info['selected'] != 'single' or info['switching'] or info['error']:
        raise ValueError(info['error'] or '尚未进入单臂任务')
    print('已进入单臂任务，初态读取单臂项目 config/control.json 的 startup.target_joint_deg。', flush=True)
    print('已有工作站保持网页控制权；需要返回初态时，在单臂页面点击“回初态”。', flush=True)
    print('控制网页 ' + url, flush=True)
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8014')
    args = parser.parse_args()
    try:
        run(args.url)
    except (ValueError, OSError, TimeoutError, KeyboardInterrupt) as exc:
        print('单臂入口未完成：' + str(exc), flush=True)
        raise SystemExit(1)


if __name__ == '__main__':
    main()
