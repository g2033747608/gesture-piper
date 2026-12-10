from flask import Flask,request,jsonify,send_from_directory,Response,g
from .timeline import ROOT,now
from .settings import settings

def application(st):
    app=Flask(__name__,static_folder=None)
    app.config['MAX_CONTENT_LENGTH']=settings('transport')['http_max_bytes']

    @app.before_request
    def local_only():
        g.request_received_s=now()
        if request.host.split(':')[0] not in ('127.0.0.1','localhost'):
            return 'loopback host required',403
        if request.method=='POST':
            if request.headers.get('Origin') not in (None,request.host_url.rstrip('/')):
                return 'same origin required',403
            if request.headers.get('X-Piper-Session')!=st.token:return 'invalid session',403

    @app.errorhandler(ValueError)
    @app.errorhandler(KeyError)
    @app.errorhandler(TypeError)
    def rejected(exc):return jsonify(error=str(exc)),409

    @app.get('/')
    def index():return send_from_directory(ROOT/'web','single_pick.html')

    @app.get('/assets/<path:name>')
    def assets(name):return send_from_directory(ROOT/'web',name)

    def can_transfer_control():
        return (not st.armed and st.lease is None and st.ep is None
                and st.runtime.get('phase') in ('waiting','ready','paused','failed','fault','offline','read-only'))

    @app.get('/api/status')
    def status():
        client=request.headers.get('X-Piper-Client')
        with st.lock:
            occupied=st.owner is not None
            page=dict(owned=occupied and client==st.owner, occupied=occupied,
                      can_takeover=occupied and client!=st.owner and can_transfer_control())
            return jsonify(dict(st.status(),token=st.token,control_page=page))

    @app.get('/api/camera/<name>')
    def preview(name):
        cam=st.cameras.get(name)
        if not cam or not cam.healthy():return 'camera unavailable',503
        return Response(cam.jpeg,mimetype='image/jpeg',headers={'Cache-Control':'no-store'})

    @app.post('/api/<name>')
    def operate(name):
        client=request.headers.get('X-Piper-Client','')
        if not client or len(client)>st.safety['transport']['client_id_max_chars']:raise ValueError('invalid client')
        if name=='claim':
            with st.operations, st.lock:
                if st.owner not in (None,client):
                    if (request.get_json() or {}).get('takeover') is not True:
                        raise ValueError('已有控制页面')
                    if not can_transfer_control():
                        raise ValueError('原页面仍在遥操、回初态或录制，暂不能接管')
                st.owner=client
                return jsonify(ok=True)
        if client!=st.owner:raise ValueError('需要取得本次会话的控制权')
        # A stop must not queue behind an encoder, a save, or another HTTP action.
        if name=='pause':return jsonify(st.op(name,{}))
        if name=='measurements':return jsonify(st.measurements(request.get_json()))
        if name=='hand':
            with st.lock:
                if not st.ep or request.args['episode']!=st.ep.id or st.ep.saving:raise ValueError('本条已关闭或正在保存')
                st.ep.hand_chunk(int(request.args['index']),request.args['ext'],request.get_data())
                return jsonify(ok=True)
        with st.operations:
            if client!=st.owner:raise ValueError('需要取得本次会话的控制权')
            if name=='control':return jsonify(st.op(name,request.get_json(),request_received_s=g.request_received_s))
            return jsonify(st.op(name,request.get_json()))
    return app
