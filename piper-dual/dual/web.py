import secrets
from urllib.parse import urlsplit

from flask import Flask, Response, abort, jsonify, request, send_from_directory
from collection.timeline import ROOT
from .profile import SIDES


def application(pair, manifest):
    app = Flask(__name__, static_folder=None)
    transport = pair.limits['transport']
    app.config['MAX_CONTENT_LENGTH'] = transport['http_max_bytes']
    nonce = secrets.token_urlsafe(24)

    @app.before_request
    def local_requests():
        host = urlsplit('//'+request.host).hostname
        if host not in ('localhost','127.0.0.1','::1'):
            abort(403)
        if request.method == 'POST':
            if request.headers.get('Origin') != request.host_url.rstrip('/'):
                abort(403)
            if (not request.is_json and request.path!='/api/hand') or request.headers.get('X-Piper-Session') != nonce:
                abort(403)
            if request.path not in ('/api/hand','/api/measurements') and (request.content_length or 0)>8192:
                abort(413)
            if request.path=='/api/measurements' and (request.content_length or 0)>512*1024:
                abort(413)

    @app.after_request
    def cache(response):
        if request.path.startswith('/api/'):
            response.headers['Cache-Control'] = 'no-store'
        return response

    @app.get('/')
    def page():
        return send_from_directory(str(ROOT/'web'), 'single_pick.html')

    @app.get('/assets/<path:name>')
    def assets(name):
        return send_from_directory(str(ROOT/'web'), name)

    @app.get('/api/config')
    def config():
        return jsonify(nonce=nonce, gesture=pair.limits['gesture_parameters'],
                       transport=pair.limits['transport'], presets=pair.limits['speed_presets'],
                       labels={s:manifest['arms'][s]['hand_label'] for s in SIDES})

    @app.get('/api/status')
    def status():
        return jsonify(pair.status())

    @app.get('/api/camera/<side>')
    def camera(side):
        cam = pair.cameras.get(side)
        return Response(cam.jpeg, mimetype='image/jpeg') if cam and cam.healthy() else ('',503)

    @app.post('/api/<op>')
    def action(op):
        body = request.get_json() if op!='hand' else {}
        if not isinstance(body,dict):
            abort(400)
        owner = request.headers.get('X-Piper-Client','')
        if not 1 <= len(owner) <= transport['client_id_max_chars']:
            abort(400)
        try:
            if op=='hand':
                return jsonify(pair.recording.hand_chunk(owner,request.args['episode'],int(request.args['index']),request.args['ext'],request.get_data()))
            if op=='measurements':return jsonify(pair.recording.measurements(owner,body))
            if op in ('start','mark','save'):
                with pair.recording.operations:
                    if op=='start':
                        with pair.lock:
                            if pair.token or pair.home or pair.stopping:raise ValueError('请先停止遥操或等待回初态完成')
                            result=pair.recording.start(owner,body,pair.cameras)
                    elif op=='mark':
                        result=pair.recording.mark(owner,body)
                        if pair.token:pair.pause('示范截止')
                    else:result=pair.recording.save(owner,body)
                    return jsonify(result)
            if op in ('arm','control'):
                try:
                    result=pair.execute(op, body, owner)
                except Exception as exc:
                    if op=='control':pair.recording.action(body,owner,error=str(exc))
                    raise
                if op=='control':pair.recording.action(body,owner,result=result)
                return jsonify(result)
            if op == 'pause':
                errors = pair.pause('操作员暂停')
                if errors:
                    raise ValueError('双臂保持未完全确认：'+' / '.join(errors))
            elif op == 'home':
                pair.initialize(body.get('side'), owner, body.get('generation'),
                                release_held=body.get('release_held') is True)
            elif op == 'heartbeat':
                pair.heartbeat(owner)
            else:
                abort(404)
            return jsonify(ok=True)
        except (ValueError, KeyError, TypeError, OSError) as exc:
            return jsonify(error=str(exc)), 409
    return app
