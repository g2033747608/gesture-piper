import json
import math
import time

import cv2
import numpy as np
from flask import Flask, Response, abort, jsonify, request, send_from_directory
from werkzeug.exceptions import HTTPException


def create_app(root, capture):
    app = Flask(__name__, static_folder=None)
    app.config["MAX_CONTENT_LENGTH"] = 2 * 1024 * 1024
    web = root / "collection/piper_single_pick/web"
    assets = root / "collection/teleoperation/mediapipe"

    @app.before_request
    def local_only():
        if request.host.split(":")[0] not in {"127.0.0.1", "localhost"}:
            abort(403)
        if request.method == "POST" and request.headers.get("Origin") != request.host_url.rstrip("/"):
            abort(403)

    @app.errorhandler(HTTPException)
    def http_error(error):
        return jsonify(error=error.description), error.code

    @app.errorhandler(ValueError)
    def invalid(error):
        return jsonify(error=str(error)), 409

    @app.get("/")
    def index():
        return send_from_directory(web, "index.html")

    @app.get("/web/<path:filename>")
    def page_asset(filename):
        return send_from_directory(web, filename)

    @app.get("/vision/<path:filename>")
    def model_asset(filename):
        return send_from_directory(assets, filename)

    @app.get("/api/status")
    def status():
        with capture.lock:
            return jsonify(scene_ready=capture.scene_ready(), error=capture.error, demo=capture.demo,
                           recording=bool(capture.episode), fps=capture.fps,
                           server_monotonic_s=time.monotonic())

    @app.get("/api/scene.jpg")
    def preview():
        with capture.lock:
            if not capture.scene_ready():
                abort(503)
            return Response(capture.preview, mimetype="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.post("/api/start")
    def start():
        body = request.get_json()
        if not isinstance(body, dict) or not isinstance(body.get("hand_camera"), str):
            abort(400)
        return jsonify(episode_id=capture.begin(body["hand_camera"][:256]))

    @app.post("/api/episodes/<key>/hand")
    def hand(key):
        arrival = time.monotonic()
        with capture.lock:
            capture.require(key)
        if "frame" not in request.files:
            abort(400)
        details = json.loads(request.form.get("sample", "{}"))
        if not isinstance(details, dict):
            abort(400)
        stamp = details.get("browser_sample_ms")
        if type(stamp) not in (int, float) or not math.isfinite(stamp):
            abort(400)
        raw = request.files["frame"].read()
        pixels = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR) if raw else None
        if pixels is None:
            abort(400)
        json.dumps(details, allow_nan=False)
        with capture.lock:
            episode = capture.require(key)
            if episode.last_hand_time is not None and stamp <= episode.last_hand_time:
                abort(409, "人手样本时间未递增")
            episode.frame("hand", pixels, arrival, {"sample": details})
            episode.last_hand_time = stamp
            episode.last_upload = time.monotonic()
        return jsonify(ok=True)

    @app.post("/api/episodes/<key>/<operation>")
    def end(key, operation):
        if operation not in {"save", "interrupt"}:
            abort(404)
        with capture.lock:
            if not capture.episode and capture.last_result.get("episode_id") == key:
                return jsonify(capture.last_result)
            capture.require(key)
            reason = "操作端中止试录" if operation == "interrupt" else None
            if not capture.scene_ready():
                reason = "场景相机中断"
            return jsonify(capture._finish(reason))

    return app
