import {configureControls} from './control-config.js';
import {handMeasurement} from './hand-measurement.js';
import {stationGestureParameters} from './single-interaction-state.js';
import {DualHands, sides} from './dual-input.js';
import {MeasurementJournal} from './measurement-journal.js';
import {HandVideo} from './hand-video.js';
import {recordedMeasurement,recordedControl,GESTURE_IDS,GESTURE_SCHEMA,SHAPE_IDS,SHAPE_SCHEMA,WRIST_FILTER,WristJournalFilter} from './demonstration-fields.js';
import {isBindingPalm,handGestureText} from './gesture-modes.js';

const ROCK_TEXT = {rock_candidate:'检测到 rock', rock_paused:'rock 已暂停', rock_reanchor:'已恢复'};

const $ = id => document.getElementById(id);
document.title = document.querySelector('h1').textContent = 'PiPER · 双臂抓放';
$('home').textContent = '双臂回初态并张爪（会运动）';
$('gesture-help').textContent = '先用左手校对，再双手张掌绑定。绑定后无需双手同时入镜即可启用遥操；未识别的一侧保持。双手离镜也保持当前位置，重新入镜后继续控制，无需回初态。握拳原地夹取，夹稳后升降，🤟 平移。持续张掌松开。rock（🤘，拇指收起）让该侧暂停并保持，换任一手形恢复。';
$('home').closest('section').querySelector('h3').textContent = '双臂任务起点';
$('hand-select').closest('label').hidden = true;
$('hand-select').closest('.motion-options').insertAdjacentHTML('afterbegin',
  '<button type="button" id="align" disabled>用左手校对</button>');
$('actual-position').style.whiteSpace = 'pre-line';
$('target-position').style.whiteSpace = 'pre-line';
$('motion-displacement').hidden = true;
$('start').closest('section').hidden = false;
$('limits-source').textContent = '参数来源 · 双臂任务配置';
$('dispatch').textContent = '等待双臂任务';
$('trial-limits').textContent = '首次依次回左臂与右臂。正常暂停后可在当前位置重新启用遥操。';
for (const side of ['left','right']) {
  const label=side==='left'?'左腕相机':'右腕相机';
  $('view').add(new Option(label,side));
}
$('view').add(new Option('场景相机','scene'));
$('view').value='left';
const handsUI = {left:$('gesture'),right:$('binding')};
$('gesture').previousElementSibling.textContent='左手';
$('binding').previousElementSibling.textContent='右手';
for (const node of Object.values(handsUI)) {node.classList.add('hand');node.textContent='等待手势';}

const names = {left:'左臂', right:'右臂'};
const client = crypto.randomUUID();
let config, hands, status, worker, stream, ready = false, calibrated = false;
let alignment = null, latest = {}, epoch = 0, sequence = 0, token = null;
let working = false, sending = false, stopping = false, owningHome = false;
let clockOffset = 0, bestRtt = Infinity, lastSync = 0, frameId = 0, lastFrameTime = -1;
let activeEpisode=null,handJournal=null,videoLog=null,handBoundary=null,recordFrozen=false;
let recordStartedAt=0;
const wristFilters=Object.fromEntries(sides.map(s=>[s,new WristJournalFilter()]));
const info = text => { $('notice').textContent = text; };
const modes = {XY_HOLD:'平移', Z_CLOSE:'夹紧 / 升降', Z_OPEN:'张掌 / 升降', HOLD:'保持'};
async function api(op, body, keepalive = false) {
  const options = {cache:'no-store', keepalive};
  const blob=body instanceof Blob;
  if (body !== undefined) Object.assign(options, {method:'POST', headers:{...(blob?{}:{'Content-Type':'application/json'}),
    'X-Piper-Session':config.nonce,'X-Piper-Client':client}, body:blob?body:JSON.stringify(body)});
  const controller = new AbortController();
  options.signal = controller.signal;
  const timeout = setTimeout(()=>controller.abort(), op==='save'?120000:blob?config.transport.upload_timeout_ms:config?.transport.request_timeout_ms ?? 3500);
  try {
    const response = await fetch('/api/'+op, options);
    if (!response.ok) {
      const detail = await response.json().catch(()=>({}));
      throw Error(detail.error || '服务请求失败 '+response.status);
    }
    return await response.json();
  } finally {clearTimeout(timeout);}
}
function refreshButtons() {
  const active = Boolean(token || status?.active), homing = Boolean(status?.home || owningHome);
  $('align').disabled = !ready || active || homing || working;
  // Binding survives hand loss; still require a fresh recognition frame.
  const recent = sides.every(s => latest[s]?.calibrated) &&
    Date.now() - (latest.left?.measurement.capture_epoch_ms ?? 0) < (config?.gesture.maximum_age_ms ?? 0);
  $('arm').disabled = !calibrated || !recent || active || homing || working || stopping ||
    !sides.every(s => status?.arms[s].teleop_ready);
  $('arm').disabled ||= !status?.task_ready;
  $('home').disabled = !status || status.mode==='read-only' || active || homing || working || stopping ||
    status.stopping || status.episode || !sides.every(s=>status.arms[s].arm_healthy);
  $('check').disabled = !status;
  $('pause').disabled = !status || status.mode==='read-only';
  $('motion-speed').disabled = !config;
  const bound=calibrated&&sides.every(s=>hands?.engines[s].boundLabel);
  $('start').disabled=!ready||!bound||!status?.recording_ready?.ready||Boolean(status?.episode)||working||active||homing;
  for(const id of ['success','failure','abandoned'])$(id).disabled=working||!activeEpisode||status?.phase!=='recording';
  for(const id of ['save','partial'])$(id).disabled=working||!activeEpisode||status?.phase!=='cutoff';
  $('align').disabled ||= Boolean(status?.episode);
  $('arm').disabled ||= status?.phase==='cutoff';
  $('phase').textContent='工程示范 · '+({idle:'等待录制',recording:'录制中',cutoff:'已截止，待保存'}[status?.phase]??'连接中')+
    (status?.recording_directory?' · '+status.recording_directory:'');

}
function resetLocal() {
  epoch++; token = null; latest = {}; hands?.resetMotion();
}
async function pause(message) {
  resetLocal(); owningHome = false;
  if (!config || stopping) return;
  stopping = true; info(message); refreshButtons();
  try {await api('pause',{},true);} catch(e) {info('暂停确认失败 · '+e.message);}
  finally {stopping = false; refreshButtons();}
}
async function poll() {
  const start = performance.now(), polledToken = token, polledHome = owningHome;
  try {
    const next = await api('status');
    const end = performance.now(), rtt = end-start;
    if (end-lastSync > config.transport.clock_sync_refresh_ms) bestRtt = Infinity;
    if (rtt <= bestRtt) {
      clockOffset = next.server_s - (start+end)/2000; bestRtt = rtt; lastSync = end;
    }
    if (token && token===polledToken && !next.active && !working) {resetLocal(); info(next.reason || '双臂已暂停');}
    status = next;
    if (owningHome && next.home) await api('heartbeat',{});
    if (polledHome && !next.home && !working) owningHome = false;
    const label = {mock:'模拟',live:'真机','read-only':'真机只读'}[next.mode];
    $('connection').textContent = label+' · '+(next.active?'双臂遥操中':'遥操关闭');
    $('startup-state').textContent = next.home ? names[next.home]+'正在回初态' :
      next.active ? '双臂遥操中' : next.task_ready ? '双臂就绪，等待遥操' :
      next.mode==='read-only' ? '查看设备反馈 · 运动未启用' : '等待新任务回初态';
    $('feedback').textContent=sides.map(s=>names[s]+' · '+(next.arms[s].label || next.arms[s].phase)).join(' / ');
    $('actual-position').textContent=sides.map(s=>{
      const a=next.arms[s],xyz=a.xyz_m?.map(v=>Math.round(v*1000)).join(' / ') || '—';
      const torque=Number.isFinite(a.gripper_effort_raw)?'　力矩 '+(a.gripper_effort_raw/1000).toFixed(3)+' N·m':'';
      return names[s]+' XYZ（mm） '+xyz+'　爪宽 '+(a.width_m==null?'—':(a.width_m*1000).toFixed(1))+torque;
    }).join('\n');
    const jawTarget = Number.isFinite(next.home_gripper_width_m) ? '　爪宽 '+(next.home_gripper_width_m*1000).toFixed(1)+' mm' : '';
    $('target-position').textContent=sides.map(s=>names[s]+'初态（°） '+next.home_deg[s].map(v=>v.toFixed(2)).join(' / ')+jawTarget).join('\n');
    $('pose').textContent=sides.map(s=>names[s]+' · '+(next.at_home[s]?'在初态':'未确认到位')).join(' / ');
    $('transport-state').textContent='控制服务已连接';
    $('transmission-metrics').textContent=sides.map(s=>names[s]+'反馈 '+(next.arms[s].arm_healthy?'正常':'等待有效反馈')).join(' / ');
    $('transport-history').textContent=next.reason || '暂无异常';
    $('pause-reason').textContent=next.reason || '';
    $('stop-state').textContent=next.stopping?'双臂正在停止':next.active?'遥操中':'遥操关闭';
    const s = $('view').value, img=$('scene');
    img.closest('figure').querySelector('figcaption').textContent=(s==='scene'?'场景相机':names[s]+'腕部相机')+' · '+(next.cameras?.[s]?.ready?'在线':'等待画面');
    if(!next.cameras?.[s]?.ready) img.removeAttribute('src');
    refreshButtons();
  } catch(e) {
    if (token || owningHome) await pause('服务连接中断');
    $('connection').textContent = '服务连接中断'; status = null; refreshButtons();
  } finally {setTimeout(poll,config.transport.poll_interval_ms);}
}
function align(measurement) {
  if (!alignment) return;
  const seen = measurement.hands;
  const h = seen.length===1 && seen[0].valid && isBindingPalm(seen[0],config.gesture) ? seen[0] : null;
  const t = measurement.capture_browser_monotonic_ms;
  if (!h) {alignment = {}; return;}
  if (alignment.label !== h.raw_label || t-alignment.last > config.gesture.frame_gap_ms)
    alignment = {label:h.raw_label, start:t};
  alignment.last = t;
  if (t-alignment.start >= config.gesture.binding_ms) {
    hands = new DualHands({left:h.raw_label, right:h.raw_label==='left'?'right':'left'});
    alignment = null; calibrated = true; info('左手已校对。请双手完成张掌绑定；绑定后无需同时入镜即可启用双臂。');
  }
}
async function onFrame(d) {
  const m = handMeasurement(d.result,{...d,id:client+':'+d.frameId,epoch:d.control_epoch,receivedAt:performance.now(),recognizeShapes:true});
  const skip=d.control_epoch!==epoch?'epoch_changed':token&&sending?'control_busy':
    Date.now()-d.capturedEpochMs>config.gesture.maximum_age_ms?'stale_recognition':null;
  const original=recordedMeasurement(m);
  if(skip){logMeasurement(original,{skip_reason:skip,sides:null},d);return;}
  align(m);
  const anchors=Object.fromEntries(sides.map(s=>[s,hands.engines[s].anchor&&[...hands.engines[s].anchor]]));
  latest = hands.update(m,Date.now(),Number($('motion-speed').value),Boolean(token));
  if(handJournal&&!recordFrozen&&d.capturedAt>=recordStartedAt){
    logMeasurement(original,{sides:Object.fromEntries(sides.map(s=>[s,
      recordedControl(latest[s],hands.engines[s],anchors[s],wristFilters[s],original)]))},d);
  }
  for (const s of sides) {
    const h = latest[s];
    handsUI[s].textContent = '控制手 · '+(!h.hand?.valid ? '未识别' :
      !h.calibrated ? '绑定 '+Math.round(h.bindingProgress*100)+'%' :
      h.deferXyHold ? '等待手势确认' : handGestureText(h.hand)+' · '+(ROCK_TEXT[h.reason]??modes[h.mode]));
  }
  refreshButtons();
  // Fresh recognition frames keep the session alive even with no visible hands.
  // Each missing hand sends HOLD; camera/transport loss still expires the lease.
  if (!token) return;
  const arms = {};
  const requestedDeferrals=[];
  for (const s of sides) {
    const h = latest[s]; arms[s] = h.canSendControl ? {mode:h.mode,delta:h.delta} : {mode:'HOLD',delta:[0,0,0]};
    if(h.deferXyHold){arms[s].defer_xy_hold=true;requestedDeferrals.push(s);}
  }
  const sentEpoch = epoch;
  sending = true;
  try {
    const reply=await api('control',{token,sequence:++sequence,measurement_id:m.measurement_id,capture_s:d.capturedAt/1000+clockOffset,arms});
    if(sentEpoch===epoch)hands.confirmXyDeferrals(requestedDeferrals,reply.deferred_xy_sides??[]);
  }
  catch(e) {if (sentEpoch===epoch) await pause(e.message);}
  finally {sending = false;}
}
function logMeasurement(measurement,control,d){
  if(!handJournal||recordFrozen||d.capturedAt<recordStartedAt)return;
  handJournal.add('measurement',{measurement,control},{episode:activeEpisode,control_epoch:d.control_epoch,
    clock_offset_s:clockOffset,clock_rtt_ms:bestRtt,recording_mode:'dual'});
}

function stopCamera(message) {
  worker?.terminate(); worker = null;
  stream?.getTracks().forEach(t=>t.stop()); stream = null; $('hand').srcObject = null;
  ready = calibrated = false; alignment = null; latest = {}; hands = new DualHands(config.labels);
  $('camera').disabled = false;
  if (token || owningHome || working) void pause(message); else {epoch++; info(message); refreshButtons();}
}
async function startCamera() {
  $('camera').disabled = true;
  try {
    stream = await navigator.mediaDevices.getUserMedia({video:{width:640,height:480,frameRate:30},audio:false});
    const video = $('hand'); video.srcObject = stream; await video.play();
    stream.getVideoTracks()[0].onended = ()=>stopCamera('手势相机断开');
    const source = new Worker('/assets/gesture-worker.js'); worker = source;
    let busy = false;
    source.onerror = e => stopCamera(e.message || '手势识别失败');
    source.onmessage = ({data})=>{
      if (source !== worker) return;
      if (data.type==='error') {stopCamera(data.message); return;}
      if (data.type==='ready') {ready = true; refreshButtons(); info('请点击“用左手校对”，只举起左手并张掌。');}
      if (data.type==='result') {busy = false; void onFrame(data).catch(e=>stopCamera(e.message));}
    };
    source.postMessage({type:'init',wasmRoot:location.origin+'/assets/node_modules/@mediapipe/tasks-vision/wasm',
                        modelUrl:location.origin+'/assets/models/gesture_recognizer.task'});
    lastFrameTime = -1;
    async function draw() {
      if (worker!==source) return;
      if (ready && !busy && !document.hidden && video.readyState>=2 && lastFrameTime!==video.currentTime) {
        busy = true; lastFrameTime = video.currentTime;
        const meta = {type:'frame',frameId:++frameId,capturedAt:performance.now(),capturedEpochMs:Date.now(),
                      session:client,control_epoch:epoch};
        try {
          const bitmap = await createImageBitmap(video);
          if (worker!==source) {bitmap.close(); return;}
          source.postMessage({...meta,bitmap},[bitmap]);
        } catch(e) {stopCamera(e.message); return;}
      }
      if (video.requestVideoFrameCallback) video.requestVideoFrameCallback(draw); else requestAnimationFrame(draw);
    }
    draw();
  } catch(e) {stopCamera(e.message);}
}
async function action(run) {
  if (working || stopping) return;
  working = true; refreshButtons();
  try {await run();} catch(e) {
    if (e.name==='AbortError' || e instanceof TypeError) await pause('连接中断，已请求暂停双臂');
    else info(e.message);
  }
  finally {working = false; refreshButtons();}
}
$('check').onclick=()=>info($('pose').textContent);
$('home').onclick=()=>action(async()=>{
  const width = status?.home_gripper_width_m;
  const jawNotice = Number.isFinite(width) ? '请确认两侧木块已经放稳或夹爪为空。如仍保持夹持，会先原地张爪至 '+Math.round(width*1000)+' 毫米，再回初态。' : '';
  if (!confirm('开始新任务，依次返回左臂和右臂的初态。请确认两侧回程路径已清空。'+jawNotice)) return;
  const expected = epoch; await api('home',{side:'both',generation:status.generation,release_held:true});
  if (expected!==epoch) {await api('pause',{});return;}
  owningHome=true; info('双臂正在依次回初态');
});
$('view').onchange=()=>{$('scene').removeAttribute('src');};
$('camera').disabled = true;
$('camera').onclick=startCamera;
$('align').onclick=()=>{alignment = {}; calibrated = false; latest = {}; info('只举左手张掌，保持两秒。');refreshButtons();};
$('arm').onclick=()=>action(async()=>{
  const expected = ++epoch;
  hands.resetMotion(); sequence=0;
  const reply=await api('arm',{generation:status.generation});
  if (expected!==epoch) {await api('pause',{});return;}
  token=reply.token; info('双臂遥操已启用');
});
async function recordAction(name){
  if(name==='start'){
    if(!window.MediaRecorder)throw Error('此浏览器缺少人手录像支持');
    const video=new HandVideo(stream,(i,ext,blob)=>api('hand?episode='+activeEpisode+'&index='+i+'&ext='+ext,blob));
    const result=await api('start',{bound:calibrated&&sides.every(s=>hands.engines[s].boundLabel),
      hand_camera:stream.getVideoTracks()[0].getSettings(),placement:$('note').value,
      clock_sync:{offset_s:clockOffset,rtt_ms:bestRtt},hand_parameters:{...config.gesture,
        gesture_id_schema:GESTURE_SCHEMA,gesture_ids:GESTURE_IDS,shape_id_schema:SHAPE_SCHEMA,shape_ids:SHAPE_IDS,
        gesture_strategy:'geometric-shape-rock-pause-v1',wrist_filter:WRIST_FILTER,
        motion_speed_scale:Number($('motion-speed').value),hand_labels:Object.fromEntries(sides.map(s=>[s,hands.engines[s].boundLabel]))}});
    activeEpisode=result.episode;recordStartedAt=performance.now();recordFrozen=false;handBoundary=null;
    for(const filter of Object.values(wristFilters))filter.sample=null;
    handJournal=new MeasurementJournal({clientId:activeEpisode,send:data=>api('measurements',data),
      changed:s=>{$('journal').textContent='识别 '+s.completed+' · 已写 '+s.written+' · 待写 '+s.pending+' · 丢弃 '+s.dropped+(s.error?' · '+s.error:'');}});
    videoLog=video;videoLog.start();info('三路视频和双手双臂数据开始录制。');
  }else if(['success','failure','abandoned'].includes(name)){
    recordFrozen=true;videoLog?.stop();
    await api('mark',{episode:activeEpisode,outcome:name,reason:$('note').value});
    resetLocal();handBoundary=handJournal.freeze(Date.now());info('已截止，点击保存本条。');
  }else{
    if(name==='partial'&&!confirm('未通过完整性检查的真机示范会移到回收站，不会编号。继续？'))return;
    let boundary=handBoundary||handJournal.freeze(Date.now()),hand=null;
    try{boundary=await handJournal.flushBoundary(boundary);hand=await videoLog.finish();}
    catch(e){if(name!=='partial')throw e;boundary={...boundary,error:e.message};}
    const saved=await api('save',{episode:activeEpisode,boundary,hand_video:hand,allow_incomplete:name==='partial'});
    activeEpisode=null;handJournal=null;videoLog=null;recordFrozen=false;
    if(saved.archive_status==='success')info('已保存成功示范 '+saved.demo_number+' · '+saved.recording_directory);
    else if(saved.archive_status==='discarded')info('本条未进入成功示范目录，已移到回收站。');
    else info('已保存 '+saved.episode_id+(saved.complete?'':' · 不完整：'+saved.issues.join('；')));
  }
  status=await api('status');
}
for(const id of ['start','success','failure','abandoned','save','partial'])$(id).onclick=()=>action(()=>recordAction(id));
$('pause').onclick=()=>pause('已请求暂停双臂');
addEventListener('keydown',e=>{if (e.key==='Escape') void pause('已请求暂停双臂');});
document.addEventListener('visibilitychange',()=>{
  if (document.hidden && (token||owningHome||working)) void pause('页面已隐藏，暂停双臂');
});
addEventListener('pagehide',()=>{if (token || owningHome || working) void pause('离开页面');});
try {
  config=await api('config');
  config.gesture=stationGestureParameters(config.gesture);
  configureControls(config.gesture,config.transport); hands=new DualHands(config.labels);
  setInterval(()=>{if(handJournal)handJournal.flush().catch(e=>info('人手日志写入失败：'+e.message));},
    config.transport.journal_flush_ms);
  setInterval(()=>{
    const side=$('view').value;
    if(status?.cameras?.[side]?.ready)$('scene').src='/api/camera/'+side+'?t='+Date.now();
  },config.transport.scene_interval_ms);
  $('motion-speed').replaceChildren();
  for(const preset of config.presets) {
    const gain=config.gesture.motion_gain*preset.scale;
    const o=new Option(preset.label+' · '+Math.round(gain*100)+'%',String(preset.scale)); $('motion-speed').add(o);
  }
  $('motion-speed').value=String(config.gesture.speed_scale_default); $('camera').disabled=false; poll();
} catch(e) {info(e.message);}
