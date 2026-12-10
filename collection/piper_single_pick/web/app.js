import {GestureIntent} from "./intent.js";

const intent = new GestureIntent();
const element = id => document.getElementById(id);
const video = element("hand");
const canvas = document.createElement("canvas");
const context = canvas.getContext("2d", {alpha: false});
const message = text => { element("message").textContent = text; };
let stream, worker, workerReady = false, inference = null;
let episode = null, processing = null, changing = false, sceneReady = false;
let occupied = false, fps = 12, lastVideoTime = -1, nextSample = 0, frameId = 0;
let clockPair = null;

async function request(path, options = {}) {
  const response = await fetch(path, {cache: "no-store", signal: AbortSignal.timeout(8000), ...options});
  const body = await response.json();
  if (!response.ok) throw new Error(body.error || response.statusText);
  return body;
}

function controls() {
  element("connect").disabled = changing || Boolean(episode);
  element("device").disabled = changing || Boolean(episode);
  element("start").disabled = changing || occupied || Boolean(episode) || !workerReady || !sceneReady;
  element("save").disabled = changing || !episode;
}

async function refresh() {
  try {
    const sent = performance.now();
    const state = await request("/api/status");
    clockPair = {browser_request_ms: sent, browser_response_ms: performance.now(),
      server_monotonic_s: state.server_monotonic_s};
    sceneReady = state.scene_ready;
    occupied = state.recording;
    fps = state.fps;
    element("sceneState").textContent = state.error || (sceneReady ? (state.demo ? "测试画面" : "已连接") : "场景帧已中断");
    if (sceneReady) element("scene").src = "/api/scene.jpg?t=" + Date.now();
  } catch (error) {
    sceneReady = false;
    element("sceneState").textContent = "服务连接中断";
  } finally {
    element("scene").hidden = !sceneReady;
    controls();
    setTimeout(refresh, 230);
  }
}

function clearCamera() {
  workerReady = false;
  worker?.terminate();
  worker = null;
  stream?.getTracks().forEach(track => track.stop());
  stream = null;
  video.srcObject = null;
  lastVideoTime = -1;
  intent.reset();
  if (inference) inference.reject(new Error("人手相机已关闭"));
}

function workerReply() {
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => inference?.reject(new Error("手势识别超时")), 8000);
    const finish = callback => value => {
      clearTimeout(timer);
      inference = null;
      callback(value);
    };
    inference = {resolve: finish(resolve), reject: finish(reject)};
  });
}

async function setupCamera() {
  const selected = element("device").value;
  clearCamera();
  stream = await navigator.mediaDevices.getUserMedia({audio: false, video: {
    deviceId: selected ? {exact: selected} : undefined,
    width: {ideal: 640}, height: {ideal: 480}, frameRate: {ideal: 30},
  }});
  video.srcObject = stream;
  await video.play();
  const track = stream.getVideoTracks()[0];
  track.addEventListener("ended", () => captureError(new Error("人手相机已断开")));
  const devices = await navigator.mediaDevices.enumerateDevices();
  element("device").replaceChildren(...devices.filter(device => device.kind === "videoinput")
    .map((device, index) => new Option(device.label || "摄像头 " + (index + 1), device.deviceId)));
  element("device").value = track.getSettings().deviceId;
  canvas.width = video.videoWidth;
  canvas.height = video.videoHeight;
  worker = new Worker("/vision/gesture-worker.js");
  worker.onmessage = ({data}) => {
    if (data.type === "error") inference?.reject(new Error(data.message));
    else inference?.resolve(data);
  };
  worker.onerror = event => inference?.reject(new Error(event.message));
  const ready = workerReply();
  worker.postMessage({type: "init", wasmRoot: location.origin + "/vision/node_modules/@mediapipe/tasks-vision/wasm",
    modelUrl: location.origin + "/vision/models/gesture_recognizer.task", delegate: "CPU"});
  await ready;
  workerReady = true;
  element("connect").textContent = "重新连接人手相机";
  message("可在画面中张掌或握拳，确认识别后开始试录。");
}

async function sample(key) {
  const stamp = performance.now();
  context.drawImage(video, 0, 0);
  const bitmap = await createImageBitmap(canvas);
  const jpeg = key ? new Promise(resolve => canvas.toBlob(resolve, "image/jpeg", 0.82)) : null;
  const reply = workerReply();
  worker.postMessage({type: "frame", bitmap, frameId: ++frameId, capturedAt: stamp}, [bitmap]);
  const {result} = await reply;
  const categories = result.gestures.map(group => group[0]?.categoryName || "None");
  const proposed = intent.update(result, stamp);
  const labels = {hold: "保持", xy: "平移意图", z: "升降意图", open: "开爪意图", close: "合爪意图"};
  element("gesture").textContent = categories.length
    ? categories.join(" / ") + " · " + labels[proposed.mode] : "未检测到手";
  if (key) {
    const blob = await jpeg;
    if (!blob) throw new Error("人手帧编码失败");
    const form = new FormData();
    form.append("frame", blob, "hand.jpg");
    form.append("sample", JSON.stringify({
      browser_sample_ms: stamp, browser_time_origin_ms: performance.timeOrigin,
      clock_pair: clockPair, frame_id: frameId, intent_preview: proposed,
      gestures: result.gestures, handedness: result.handedness,
      landmarks: result.landmarks, world_landmarks: result.worldLandmarks,
    }));
    await request("/api/episodes/" + key + "/hand", {method: "POST", body: form});
  }
}

async function captureError(error) {
  const key = episode;
  episode = null;
  clearCamera();
  if (key) {
    try { await request("/api/episodes/" + key + "/interrupt", {method: "POST"}); }
    catch { message("连接中断，采集服务将结束本轮试录"); }
  }
  element("gesture").textContent = "等待重新连接";
  message(error.message);
  controls();
}

function loop(now) {
  if (workerReady && !processing && !changing && now >= nextSample &&
      video.readyState >= 2 && video.currentTime !== lastVideoTime) {
    lastVideoTime = video.currentTime;
    nextSample = now + 1000 / fps;
    processing = sample(episode).catch(captureError).finally(() => { processing = null; });
  }
  requestAnimationFrame(loop);
}

async function transition(action) {
  changing = true;
  controls();
  try {
    await processing;
    await action();
  } catch (error) {
    message(error.message);
  } finally {
    changing = false;
    controls();
  }
}

element("connect").onclick = () => transition(async () => {
  try { await setupCamera(); } catch (error) { await captureError(error); }
});
element("device").onchange = element("connect").onclick;
element("start").onclick = () => transition(async () => {
  const body = {hand_camera: stream.getVideoTracks()[0].label};
  const result = await request("/api/start", {method: "POST", headers: {"Content-Type": "application/json"},
    body: JSON.stringify(body)});
  episode = result.episode_id;
  intent.reset();
  message("正在试录 " + episode);
});
element("save").onclick = () => transition(async () => {
  if (!episode) return;
  const result = await request("/api/episodes/" + episode + "/save", {method: "POST"});
  episode = null;
  occupied = false;
  message(result.status === "saved"
    ? `已保存 ${result.episode_id} · 人手 ${result.frames.hand} 帧 / 场景 ${result.frames.scene} 帧`
    : "试录不完整：" + result.reason);
});
refresh();
requestAnimationFrame(loop);
