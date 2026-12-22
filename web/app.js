import {requestApi,transitBudget} from './transport.js';
import {startupPresentation,canReturnHome,gripperPresentation} from './status-panel.js';
import {configureControls,TRANSPORT} from './control-config.js';
import {handMeasurement} from './hand-measurement.js';
import {SingleInteractionState,createSingleJournal,stationGestureParameters} from './single-interaction-state.js';
import {isXyGesture,isUncertainGesture,handGestureText} from './gesture-modes.js';
import {HandVideo} from './hand-video.js';
import {recordedMeasurement,recordedControl,GESTURE_IDS,GESTURE_SCHEMA,SHAPE_IDS,SHAPE_SCHEMA,WRIST_FILTER,WristJournalFilter} from './demonstration-fields.js';

const XY_GESTURE_DROPOUT_MAX_MS=70;
const $=id=>document.getElementById(id), engine=new SingleInteractionState();
const wristFilter=new WristJournalFilter();
const client=sessionStorage.piperClient ||= crypto.randomUUID();
let st={}, owned=false, token, stream,worker,ready=false, busy=false, busyControl=null, frame=0,lastVideo=-1;
let offset=null,sync=null,epoch=0,lease=null,seq=0,activeEpisode=null,videoLog=null;
let pendingOp=false,frozen=false,handJournal,handBoundary=null,skippedControls=0,seenSession,exited=false;
let motionBaseline=null;
let pendingControls=[];
let lastTrustedXyCaptureMs=null, deferredXyHold=null;
let transitAgeSamples=[];
let connectionFailure=null,lastStatusAt=null,lastRecognitionAt=null,lastInferenceMs=null;
let transmission={sent:0,acked:0,dropped:0,rtt:null,inputAge:null,lastEvent:'等待输入'};
let recentIssues=[],lastIssueKeys={},timersStarted=false,presetsVersion=null;
function rememberIssue(kind,reason){
  const text=reasonText(reason),key=epoch+':'+text;
  if(!text||key===lastIssueKeys[kind])return;
  lastIssueKeys[kind]=key;
  recentIssues.unshift({time:new Date().toLocaleTimeString(),kind,text});
  if(TRANSPORT.history_items)recentIssues=recentIssues.slice(0,TRANSPORT.history_items);
}
function drawTransmission(){
  const t=performance.now(),statusAge=lastStatusAt===null?Infinity:t-lastStatusAt;
  const offline=connectionFailure||statusAge>TRANSPORT.status_stale_ms;
  $('transport-state').textContent=offline?'控制服务：连接中断或状态过期':
    lastStatusAt===null?'控制服务：连接中':'控制服务：已连接';
  const recognition=lastRecognitionAt===null?'尚无识别帧':
    '最近识别 '+Math.round(t-lastRecognitionAt)+' ms前'+(lastInferenceMs===null?'':' · 推理 '+Math.round(lastInferenceMs)+' ms');
  const feedbackAge=st.feedback&&lastStatusAt!==null?(st.server_s-st.feedback.source_s)*1000+statusAge:null;
  const output=st.command_output;
  $('transmission-metrics').textContent=recognition+'\n'+
    (busyControl?'发送：等待应答':pendingControls.length?'发送：等待发送':'发送：'+transmission.lastEvent)+
    ' · 待发 '+pendingControls.length+' · 已发 '+transmission.sent+' · 已应答 '+transmission.acked+' · 丢弃 '+transmission.dropped+'\n'+
    '请求往返 '+(transmission.rtt===null?'—':Math.round(transmission.rtt)+' ms')+
    ' · 服务端收到时输入年龄 '+(transmission.inputAge===null?'—':Math.round(transmission.inputAge)+' ms')+'\n'+
    (output?'机器人下发：设定 '+output.configured_hz+' Hz · 最近实测 '+(offline?'未知':output.measured_hz.toFixed(1)+' Hz')+
      ' · 已下发 '+output.total_sent+' · 跳过迟到周期 '+output.skipped_ticks+'\n':'')+
    'CAN反馈年龄 '+(feedbackAge===null?'—':Math.round(feedbackAge)+' ms')+
    (feedbackAge!==null&&(offline||feedbackAge>st.max_feedback_age_s*1000)?' · 已过期，不能据此判断当前使能状态':'');
  $('transport-history').textContent=recentIssues.length?recentIssues.map(x=>x.time+' · '+x.kind+'：'+x.text).join('\n'):'暂无异常或限幅记录';
  $('limits-source').textContent=st.config_source?'配置：'+st.config_source+(st.config_revision?' · '+st.config_revision:'')+' · 启动时加载':'';
}
const notice=x=>{$('notice').textContent=x;};
async function api(path,data,blob=false){return requestApi(path,data,blob,token,client,fetch);}
function journal(id){
  return createSingleJournal({clientId:id,send:data=>api('measurements',data),changed:s=>{
    $('journal').textContent='识别 '+s.completed+' · 已写 '+s.written+' · 待写 '+s.pending+' · 丢弃 '+s.dropped+(s.error?' · '+s.error:'');
  }});
}
function xyzText(values){
  return Array.isArray(values)&&values.length===3&&values.every(Number.isFinite)?
    values.map((v,i)=>'XYZ'[i]+' '+(v*1000).toFixed(3)).join(' · '):'等待有效坐标';
}
function reasonText(reason){
  return ({binding_required:'请张掌绑定控制手',binding_in_progress:'请保持张掌',binding_complete:'已绑定，请切换控制手势',
    binding_gesture_released:'绑定保护已解除',tracking_recovery:'正在确认手部稳定',gesture_mode_confirmation:'正在确认手势',
    gesture_dropout_pending:'手仍在画面内，等待下一帧确认手势',
    gesture_motion_baseline:'正在建立手腕基准',
    rock_candidate:'检测到 rock，确认后暂停',rock_paused:'rock 已暂停，换任一手形 0.1 秒恢复',rock_reanchor:'已恢复，从当前手腕位置重新起算',hand_lost:'未检测到绑定的手',unknown_gesture:'手势未确认，保持',
    operator_pause:'已手动暂停',input_timeout:'控制输入中断，已暂停',input_expired:'手势输入已过期，已暂停',backend_disconnected:'服务连接中断',
    stale_recognition:'识别结果已过期',out_of_order_measurement:'收到旧识别帧',wrist_dead_zone:'手腕在死区内，保持',
    xy_motion:'XY 平移',z_motion:'Z 升降',feedback_fault:'机械臂反馈异常',bridge_exit:'控制服务退出',
    input_expired_dropped:'过期帧已丢弃，等待新输入',input_before_hold_dropped:'已丢弃保持之前采集的运动输入',
    jerk_limited_trajectory:'平滑加减速轨迹',input_cancelled_dropped:'已丢弃保持或暂停之前的旧输入',tracking_limited:'等待机械臂跟随',
    insufficient_transit_budget:'本帧预计到达时已过期，已丢弃',expired_or_revoked:'帧已过期或本轮控制已撤销',
    pending_capacity:'待发帧已满，丢弃最旧帧',hold_pending:'先发送保持请求，本次移动未排队',
    control_request_failed:'控制请求失败',control_rejected:'服务端拒绝控制',recognition_error:'手势识别出错',
    workspace_limited:'已到工作区边界，可向内移动',table_clearance_limited:'已到桌面净空下限，可向上移动',acceleration_limited:'正在平滑加速',
    joint_speed_transient:'关节速度短时波动，正在监测'})[reason]||reason||'';
}
function drawStatus(){
  const startup=startupPresentation(st.runtime);
  $("startup-state").textContent=startup.text;
  const statusLag=lastStatusAt===null?0:Math.max(0,performance.now()-lastStatusAt)/1000;
  const fresh=st.feedback?Math.max(0,st.server_s-st.feedback.source_s)+statusLag:Infinity;
  const fixedJaw=st.gripper_motion_enabled===false||(st.trial&&st.gripper_motion_enabled!==true);
  const mode={mock:'模拟设备','read-only':'真机只读',live:'真机'}[st.mode]||'连接中';
  $('connection').textContent=mode+' · '+(st.armed?'遥操已启用':'遥操已暂停')+
    (st.trial?' · 工程试控：'+(fixedJaw?'夹爪固定':'夹爪联动')+(st.engineering_recording?'，可录制工程示范':'，暂不录制'):'');
  const fb=st.feedback;
  const stop=st.stop;
  if(stop?.reason)rememberIssue('暂停',stop.reason);
  $('pause-reason').textContent=stop?.reason?'暂停原因：'+reasonText(stop.reason):'';
  $('stop-state').textContent=stop?.action==='hold_requested'?
    ((fresh<=st.max_feedback_age_s&&fb?.enabled&&!fb?.fault)?'保持指令已发送，请现场确认停稳':'已请求保持，但当前反馈无法确认；请现场检查'):
    stop?.action==='damped_stop_requested'?'保持失败，已请求阻尼停止；机械臂可能下落，请勿伸手接臂':
    stop?.action==='stop_unconfirmed'?'停止指令未确认，请立即按现场处置方案处理':'尚未请求停止';
  $('feedback').textContent=st.bridge_offline?'控制进程已退出，请查看本会话的 bridge.log':
    fb&&fb.valid?('反馈年龄 '+Math.round(1000*fresh)+' ms · 爪宽 '+(fb.width_m*1000).toFixed(1)+' mm · 固件 '+fb.device.firmware+
      (fb.fault?' · 故障':(connectionFailure||fresh>st.max_feedback_age_s)?' · 状态已过期，当前使能未知':fb.enabled?' · 驱动就绪':' · 驱动未就绪')):'等待有效 CAN / 模拟反馈';
  if(fb?.valid&&!fixedJaw)$('feedback').textContent+=' · '+gripperPresentation(fb.device,true);
  const r=st.result;
  const sentState=st.last_command??(r?.scheduled?null:r);
  if(st.last_command?.reason)rememberIssue('下发',st.last_command.reason);
  if(st.last_command?.regulation?.length)rememberIssue('限幅（未必暂停）',st.last_command.regulation.map(reasonText).join('；'));
  if(r?.reason)rememberIssue(r.dropped?'丢帧':r.ok?'提示':'拒绝',r.reason);
  if(r?.regulation?.length)rememberIssue('限幅（未必暂停）',r.regulation.map(reasonText).join('；'));
  $('actual-position').textContent='实测 XYZ（mm）：'+xyzText(fb?.valid?fb.xyz_m:null)+
    (fb?.valid&&fresh>st.max_feedback_age_s?' · 反馈已过期':'');
  $('target-position').textContent='最近下发目标 XYZ（mm）：'+(sentState?.target?.xyz_m?xyzText(sentState.target.xyz_m):'尚未下发');
  $('motion-displacement').textContent='本次启用后实测位移（mm）：'+
    (motionBaseline&&fb?.valid?xyzText(fb.xyz_m.map((v,i)=>v-motionBaseline[i])):'尚未启用');
  $('gesture-help').textContent=fixedJaw?
    '张掌绑定。🤟 控制 XY 平移，张掌或握拳控制 Z 升降；本轮固定夹爪，手势不会开合夹爪。rock（🤘，拇指收起）暂停并保持，换任一手形恢复。':
    '握拳原地夹取。看到“保持夹持”后，握拳上下移动控制升降，🤟 平移。木块落在圆盘上后，持续张掌半秒开始松开。空爪张开到位后可张掌升降。rock（🤘，拇指收起）暂停并保持，换任一手形恢复。';
  $('trial-limits').textContent=st.trial_limits?
    '本轮限速 '+st.trial_limits.speed_mm_s+' mm/s · 基座坐标 · '+
    (st.trial_limits.workspace_mode==='table_floor_only'?
      '已取消初态XYZ小范围 · 保留关节自身限位 · 法兰Z下限 '+st.trial_limits.minimum_flange_z_mm+' mm':
      '工作区 '+(st.trial_limits.axis_half_span_mm?st.trial_limits.axis_half_span_mm.map((v,i)=>'XYZ'[i]+' ±'+v+' mm').join(' · '):
      '每轴 ±'+st.trial_limits.half_span_mm+' mm'))+
    (Number.isFinite(st.trial_limits.max_step_mm)?' · 单条≤'+st.trial_limits.max_step_mm+' mm':'')+
    (Number.isFinite(st.trial_limits.sdk_speed_percent)?' · SDK '+st.trial_limits.sdk_speed_percent+'%':'')+
    (Number.isFinite(st.trial_limits.joint_speed_limit_rad_s)?' · 关节速度保护 '+st.trial_limits.joint_speed_limit_rad_s.toFixed(2)+' rad/s':''):'';
  if(r)$('dispatch').textContent=(r.sent===null?'下发未确认':r.dropped?'已丢弃旧帧':r.sent?'目标已下发':r.ok&&r.scheduled?'目标已接收，由定时循环下发':r.ok?'保持':'拒绝')+
    (r.reason?' · '+reasonText(r.reason):'')+
    (r.regulation?.length?' · '+r.regulation.map(reasonText).join('；'):'');
  if(st.control_policy){
    const p=st.control_policy;
    $('trial-limits').textContent+=' · 目标领先软限 '+(p.target_lead_m*1000)+' mm · 持续超速 '+
      (p.speed_soft_mrad_s/1000).toFixed(2)+' rad/s / '+Math.round(p.speed_confirm_s*1000)+' ms';
  }
  if(Object.values(st.cameras||{}).some(c=>c.error))
    $('connection').textContent+=' · 场景录像异常，请检查录制质量';
  if(fb?.valid&&sentState?.target?.xyz_m){
    const error=Math.hypot(...fb.xyz_m.map((x,i)=>x-sentState.target.xyz_m[i]));
    $('feedback').textContent+=' · 与最近目标相距 '+(error*1000).toFixed(1)+' mm';
  }
  const pose=st.recording_ready||st.start_pose||{},err=pose.errors;
  $('pose').textContent=(pose.reason||'')+(err?' · 关节差 ° '+err.joint_rad.map(v=>(v*180/Math.PI).toFixed(1)).join(' / ')+' · 爪宽差 '+(err.width_m[0]*1000).toFixed(1)+' mm':'');
  $('phase').textContent={idle:'练习 / 等待录制',recording:'录制中',cutoff:'已截止 · 待保存'}[st.phase]||'';
  if(st.recording_directory)$('phase').textContent+=' · '+(st.engineering_recording?'工程示范 · ':'')+st.recording_directory;
  $('teach').hidden=!st.teach;
  $('check').disabled=!owned;
  const locked=!owned||pendingOp||Boolean(connectionFailure);
  $('takeover').hidden=owned||!st.control_page?.can_takeover;
  $('takeover').disabled=pendingOp||Boolean(connectionFailure);
  $('home').disabled=!canReturnHome(st,locked);
  $('start').disabled=locked||!st.recording_allowed||st.phase!=='idle'||!pose.ready||!engine.boundLabel||!ready;
  $('arm').disabled=!startup.ready||locked||st.mode==='read-only'||!engine.boundLabel||st.armed||st.phase==='cutoff'||fresh>st.max_feedback_age_s||Boolean(stop&&stop.action!=='hold_requested');
  for(const id of ['hand-select','motion-speed'])$(id).disabled=locked||st.armed||st.phase!=='idle';
  $('pause').disabled=!owned;
  $('teach').disabled=locked||st.armed||st.phase!=='idle';
  for(const id of ['success','failure','abandoned'])$(id).disabled=locked||st.phase!=='recording';
  for(const id of ['save','partial'])$(id).disabled=locked||st.phase!=='cutoff';
  $('camera').disabled=locked||st.phase==='recording';
  $('exit').disabled=locked||st.phase!=='idle';
  const options=Object.keys(st.cameras||{});
  if($('view').length!==options.length)$('view').replaceChildren(...options.map(x=>new Option(x,x)));
  drawTransmission();
}
async function poll(){
  const a=performance.now(),s=await api('status'),b=performance.now();
  if(seenSession && seenSession!==s.session){location.reload();return;}
  const gestureParameters=stationGestureParameters(s.gesture_parameters);
  configureControls(gestureParameters,s.transport_parameters);
  seenSession=s.session;token=s.token;connectionFailure=null;lastStatusAt=b;
  // Conservative lower bound for capture time. No clock synchronisation by wall clocks.
  if(!sync || b-a<=sync.rtt_ms || b-sync.at_ms>TRANSPORT.clock_sync_refresh_ms){
    offset=s.server_s-b/1000;sync={at_ms:b,rtt_ms:b-a,server_s:s.server_s,browser_epoch_ms:Date.now(),offset_s:offset};
  }
  st=s;
  const presetVersion=JSON.stringify([gestureParameters.motion_gain,s.speed_presets]);
  if(presetVersion!==presetsVersion){
    const selected=presetsVersion?Number($('motion-speed').value):gestureParameters.speed_scale_default;
    $('motion-speed').replaceChildren(...s.speed_presets.map(p=>new Option(p.label+' · '+Math.round(gestureParameters.motion_gain*p.scale*100)+'%',p.scale)));
    $('motion-speed').value=s.speed_presets.some(p=>p.scale===selected)?selected:gestureParameters.speed_scale_default;
    presetsVersion=presetVersion;
  }
  if(!timersStarted){timersStarted=true;setInterval(()=>{if(handJournal)void handJournal.flush().catch(e=>notice(e.message));},TRANSPORT.journal_flush_ms);
setInterval(()=>{const n=$('view').value;if(n&&st.cameras[n]?.ready)$('scene').src='/api/camera/'+n+'?t='+Date.now();},TRANSPORT.scene_interval_ms);
}

  Object.assign(engine.parameters,gestureParameters);
  if(lease && !st.armed && st.lease!==lease){revokeControl('server_disarmed');engine.resetMotion();}
  if(s.control_page && !s.control_page.owned && owned){
    owned=false;epoch++;revokeControl('control_page_changed');engine.reset();
    stream?.getTracks().forEach(track=>track.stop());worker?.terminate();
    stream=null;worker=null;ready=false;busy=false;handJournal=null;
    $('hand').srcObject=null;$('camera').textContent='启动人手摄像头';
  }
  if(!owned && !pendingOp){
    if(s.control_page?.occupied && !s.control_page.owned){
      notice(s.control_page.can_takeover?'已有控制页面。可在此页接管控制。':'原页面仍在遥操、回初态或录制。');
    } else {
      if(!s.control_page?.owned)await api('claim',{});
      owned=true;handJournal=journal(client+':'+crypto.randomUUID());
    }
  }
  if(st.episode&&!activeEpisode)activeEpisode=st.episode;
  drawStatus();
}
async function loop(){
  if(exited)return;
  try{await poll();}catch(e){connectionFailure=e.message;rememberIssue('连接异常',e.message);revokeControl('backend_disconnected');engine.interrupt('backend_disconnected');notice(e.message);drawStatus();}
  if(TRANSPORT.poll_interval_ms)setTimeout(loop,TRANSPORT.poll_interval_ms);
}
function context(){return {episode:activeEpisode,clock_sync:sync,mirrored_display:true,inference_mirrored:false,
  swap_labels:false,control_epoch:epoch,hand_model:'gesture_recognizer.task',motion_speed_scale:Number($('motion-speed').value),
  motion_gain:engine.parameters.motion_gain,xy_smoothing_ms:engine.parameters.xy_smoothing_ms};}
function transportLog(event,fields){
  if(event==='control_sent'){transmission.sent++;transmission.lastEvent='等待应答';}
  if(event==='control_dropped'){
    transmission.dropped+=fields.measurement_ids?.length||1;
    if(['insufficient_transit_budget','expired_or_revoked','pending_capacity'].includes(fields.reason))rememberIssue('发送层丢帧',fields.reason);
  }
  if(event==='control_ack'){
    transmission.acked++;transmission.rtt=fields.roundtrip_ms;
    transmission.inputAge=fields.server_timing?.input_age_at_service_ms??null;
    transmission.lastEvent=fields.ok?(fields.scheduled?'目标已接收，由定时循环下发':fields.sdk_sent?'目标已下发，等待实测反馈':'已应答，本帧未下发运动'):'请求失败或被拒绝';
    if(!fields.ok||fields.reason)rememberIssue(fields.ok?'提示':'发送异常',fields.reason||fields.error);
  }
  handJournal?.add('camera_event',{event,...fields},context());
  drawTransmission();
}
function clearPendingControl(reason){
  if(pendingControls.length)transportLog('control_dropped',{reason,measurement_ids:pendingControls.map(x=>x.measurement_id)});
  pendingControls=[];
}
function revokeControl(reason){lease=null;lastTrustedXyCaptureMs=null;deferredXyHold=null;clearPendingControl(reason);}
function transitBudgetMs(){
  const budget=transitBudget(transitAgeSamples,sync,performance.now());
  transitAgeSamples=budget.samples;return budget.milliseconds;
}
function flushControl(){
  if(busyControl)return;
  if(!lease||pendingOp||frozen||exited){clearPendingControl('control_not_allowed');return;}
  const t=performance.now(),maxAge=st.max_command_age_s*1000,reserve=transitBudgetMs();
  pendingControls=pendingControls.filter(x=>{
    const age=t-x.capture_browser_ms;
    const active=x.control_epoch===epoch&&x.lease===lease&&age>=0&&age<=maxAge;
    const valid=active&&age+reserve<=maxAge;
    if(!valid)transportLog('control_dropped',{reason:active?'insufficient_transit_budget':'expired_or_revoked',
      measurement_ids:[x.measurement_id],capture_age_ms:age,reserved_transit_ms:reserve,arrival_deadline_ms:maxAge});
    return valid;
  });
  if(!pendingControls.length)return;
  const samples=pendingControls;pendingControls=[];
  const oldest=samples.reduce((a,b)=>a.capture_s<=b.capture_s?a:b);
  const delta=samples.reduce((sum,x)=>sum.map((v,i)=>v+x.delta[i]),[0,0,0]);
  const scale=Math.min(1,engine.parameters.max_step_m/Math.max(1e-12,Math.hypot(...delta)));
  const transport={version:1,measurement_ids:samples.map(x=>x.measurement_id),
    send_browser_ms:t,oldest_capture_browser_ms:Math.min(...samples.map(x=>x.capture_browser_ms)),
    reserved_transit_ms:reserve,arrival_deadline_ms:maxAge,
    newest_recognition_browser_ms:Math.max(...samples.map(x=>x.recognition_browser_ms)),
    clock_sync:oldest.clock_sync,delta_scale:scale,
    source_frames:samples.map(({measurement_id,capture_browser_ms,recognition_browser_ms,inference_ms,capture_s,delta})=>
      ({measurement_id,capture_browser_ms,recognition_browser_ms,inference_ms,capture_s,delta}))};
  const cmd={lease,sequence:++seq,measurement_id:oldest.measurement_id,mode:oldest.mode,
    delta:delta.map(x=>x*scale),capture_s:oldest.capture_s,transport};
  const sentEpoch=epoch,sentLease=lease;
  transportLog('control_sent',{measurement_id:cmd.measurement_id,control_sequence:cmd.sequence,mode:cmd.mode,
    delta:cmd.delta,transport});
  busyControl=api('control',cmd).then(r=>{
    const reply=performance.now();
    const growth=Number.isFinite(r.timing?.input_age_at_service_ms)?
      r.timing.input_age_at_service_ms-(t-oldest.capture_browser_ms):null;
    if(growth!==null&&growth>=0&&lease===sentLease&&epoch===sentEpoch){
      transitAgeSamples.push({at_ms:reply,growth_ms:growth});
      if(transitAgeSamples.length>TRANSPORT.transit_samples)transitAgeSamples.shift();
    }
    transportLog('control_ack',{measurement_id:cmd.measurement_id,control_sequence:cmd.sequence,
      send_browser_ms:t,reply_browser_ms:reply,roundtrip_ms:reply-t,
      ok:r.ok,reason:r.reason??null,sdk_sent:r.sent??null,scheduled:r.scheduled??false,observed_post_send_age_growth_ms:growth,server_timing:r.timing??null});
    if(!r.ok&&lease===sentLease&&epoch===sentEpoch){revokeControl('control_rejected');notice(r.reason);}
  }).catch(e=>{
    const reply=performance.now();
    transportLog('control_ack',{measurement_id:cmd.measurement_id,control_sequence:cmd.sequence,
      send_browser_ms:t,reply_browser_ms:reply,roundtrip_ms:reply-t,ok:false,error:e.message});
    if(lease===sentLease&&epoch===sentEpoch){revokeControl('control_request_failed');notice(e.message);}
  }).finally(()=>{busyControl=null;flushControl();});
}
function queueControl(sample){
  // A pending HOLD is a barrier: recovery cannot erase an unsent stop intent.
  if(pendingControls[0]?.mode==='HOLD'&&sample.mode!=='HOLD'){
    transportLog('control_dropped',{reason:'hold_pending',measurement_ids:[sample.measurement_id]});return;
  }
  if(sample.mode==='HOLD'||pendingControls.some(x=>x.mode!==sample.mode||x.control_epoch!==sample.control_epoch||x.lease!==sample.lease))
    clearPendingControl('mode_or_epoch_changed');
  if(pendingControls.length>=TRANSPORT.pending_frames){
    const removed=pendingControls.shift();transportLog('control_dropped',{reason:'pending_capacity',measurement_ids:[removed.measurement_id]});
  }
  pendingControls.push(sample);
  if(busyControl)transportLog('control_buffered',{measurement_id:sample.measurement_id,pending:pendingControls.length});
  flushControl();
}
function measurementCommand(d,m,mode,delta){
  return {lease,control_epoch:epoch,measurement_id:m.measurement_id,mode,delta,
    capture_s:d.capturedAt/1000+offset,capture_browser_ms:d.capturedAt,
    recognition_browser_ms:m.received_browser_monotonic_ms??performance.now(),inference_ms:m.inference_ms??null,
    clock_sync:sync&&{...sync}};
}
function finishDeferredXyHold(pending){
  if(deferredXyHold!==pending)return;
  deferredXyHold=null;
  lastTrustedXyCaptureMs=null;
  if(lease!==pending.command.lease||epoch!==pending.command.control_epoch||pendingOp||frozen)return;
  engine.interrupt('unknown_gesture');
  queueControl(pending.command);
}
function inspectXyDropout(m,d,t){
  if(!lease||pendingOp||frozen||!Number.isFinite(offset)||d.control_epoch!==epoch)return null;
  const p=engine.parameters,age=Date.now()-m.capture_epoch_ms;
  const gap=m.capture_epoch_ms-engine.lastCapture;
  const fresh=m.accepted_recognition===true&&age>=0&&age<=p.maximum_age_ms&&gap>0&&gap<=p.frame_gap_ms&&
    m.measurement_id!==engine.lastId;
  const hand=fresh?engine.select(m):null;
  const wrist=hand?.image_landmarks_21?.[0]?.slice(0,2);
  const continuous=Boolean(wrist&&engine.lastWrist&&Math.hypot(...wrist.map((v,i)=>v-engine.lastWrist[i]))<=p.recovery_wrist_jump);
  const xy=continuous&&isXyGesture(hand,p);
  if(deferredXyHold){
    if(xy&&t<deferredXyHold.deadlineMs){
      // Never spend displacement accumulated across the uncertain observation.
      deferredXyHold=null;
      engine.anchor=[...wrist];
      engine.xyMotionSample=null;
      return null;
    }
    finishDeferredXyHold(deferredXyHold);
    return null;
  }
  const uncertain=continuous&&isUncertainGesture(hand,p);
  if(!uncertain||engine.mode!=='XY_HOLD'||engine.manualPaused||lastTrustedXyCaptureMs===null)return null;
  // Wait only inside the prior trusted frame's existing lifetime. Do not
  // renew the lease, transmit a movement command, or retain unsent deltas.
  const remaining=lastTrustedXyCaptureMs+st.max_command_age_s*1000-t-transitBudgetMs();
  if(!(remaining>0))return null;
  clearPendingControl('gesture_dropout_pending');
  const waitMs=Math.min(XY_GESTURE_DROPOUT_MAX_MS,remaining);
  const pending={deadlineMs:t+waitMs,command:measurementCommand(d,m,'HOLD',[0,0,0])};
  deferredXyHold=pending;
  setTimeout(()=>finishDeferredXyHold(pending),waitMs);
  return {hand,mode:'HOLD',delta:[0,0,0],reason:'gesture_dropout_pending',
    bindingProgress:engine.bindingProgress,canSendControl:false};
}
function onMeasurement(d){
  const t=performance.now();
  const m=handMeasurement(d.result,{...d,id:client+':'+d.frameId,epoch:d.control_epoch,capturedAt:d.capturedAt,
    capturedEpochMs:d.capturedEpochMs,receivedAt:t,gestureParameters:engine.parameters,recognizeShapes:true,dropReason:d.control_epoch===epoch?null:'epoch_changed'});
  lastRecognitionAt=t;lastInferenceMs=m.inference_ms;
  const original=recordedMeasurement(m),before=engine.anchor&&[...engine.anchor];
  const oldMode=engine.mode,oldReason=engine.reason,oldLabel=engine.boundLabel;
  const uncertain=inspectXyDropout(m,d,t);
  const next=uncertain??engine.update(m,Date.now(),Number($('motion-speed').value));
  $('gesture').textContent=handGestureText(next.hand)+' · '+next.mode;
  $('binding').textContent=engine.boundLabel?'已绑定 '+({left:'左手',right:'右手'}[engine.boundLabel]||engine.boundLabel)+' · '+reasonText(next.reason):'绑定进度 '+Math.round(100*next.bindingProgress)+'%';
  const control=recordedControl(next,engine,before,wristFilter,original);
  handJournal.add('measurement',{measurement:original,control},context());
  if(oldMode!==engine.mode||oldReason!==next.reason||oldLabel!==engine.boundLabel||Boolean(before)!==Boolean(engine.anchor)){
    handJournal.add('camera_event',{event:'control_state',measurement_id:m.measurement_id,previous_mode:oldMode,
      mode:next.mode,reason:next.reason,bound_label:engine.boundLabel,
      anchor_event:!before&&engine.anchor?'rebuilt':before&&!engine.anchor?'cleared':null},context());
  }
  if(uncertain||!lease||pendingOp||!Number.isFinite(offset)||frozen||d.control_epoch!==epoch)return;
  const mode=next.canSendControl?next.mode:'HOLD';
  lastTrustedXyCaptureMs=mode==='XY_HOLD'?d.capturedAt:null;
  queueControl(measurementCommand(d,m,mode,next.canSendControl?[...next.delta]:[0,0,0]));
}
async function camera(){
  if(stream){
    revokeControl('camera_closed');await api('pause',{});stream.getTracks().forEach(t=>t.stop());worker.terminate();
    stream=null;ready=false;busy=false;engine.reset();$('camera').textContent='启动人手摄像头';return;
  }
  stream=await navigator.mediaDevices.getUserMedia({video:{width:{ideal:640},height:{ideal:480},frameRate:{ideal:30}},audio:false});
  $('hand').srcObject=stream;await $('hand').play();
  worker=new Worker('/assets/gesture-worker.js');
  worker.onmessage=({data})=>{
    if(data.type==='ready'){ready=true;return;}
    busy=false;
    if(data.type==='error'){notice(data.message);revokeControl('recognition_error');void api('pause',{}).catch(()=>{});return;}
    if(data.type==='result')onMeasurement(data);
  };
  worker.onerror=e=>{ready=false;busy=false;revokeControl('worker_error');notice(e.message);void api('pause',{}).catch(()=>{});};
  worker.postMessage({type:'init',wasmRoot:location.origin+'/assets/node_modules/@mediapipe/tasks-vision/wasm/',
    modelUrl:location.origin+'/assets/models/gesture_recognizer.task'});
  $('camera').textContent='关闭人手摄像头';
}
async function frameLoop(){
  const v=$('hand');
  if(stream&&ready&&!busy&&!frozen&&!pendingOp&&v.readyState>=2&&lastVideo!==v.currentTime){
    busy=true;lastVideo=v.currentTime;
    const msg={type:'frame',frameId:++frame,capturedAt:performance.now(),capturedEpochMs:Date.now(),session:st.session,control_epoch:epoch};
    try{const bitmap=await createImageBitmap(v);worker.postMessage({...msg,bitmap},[bitmap]);}
    catch(e){busy=false;notice(e.message);}
  }
  requestAnimationFrame(frameLoop);
}
async function waitRecognition(){
  const deadline=performance.now()+TRANSPORT.recognition_drain_ms;
  while(busy&&performance.now()<deadline)await new Promise(r=>setTimeout(r,TRANSPORT.recognition_drain_poll_ms));
  if(busy)throw Error('识别未返回；可保留不完整记录');
  while(busyControl)await busyControl;
}
async function action(name){
  if(name==='pause'){
    revokeControl('operator_pause');epoch++;engine.interrupt('operator_pause');
    notice('正在请求停止并保持…');
    const r=await api('pause',{});
    if(!r.ok)throw Error(r.reason);
    notice(st.mode==='read-only'?'只读模式，没有发送运动指令':'已撤销遥操；请结合驱动反馈确认机械臂停稳。');
    await poll();return;
  }
  if(pendingOp)return;
  pendingOp=true;clearPendingControl('operator_action');drawStatus();
  try{
    if(name==='takeover'){
      await api('claim',{takeover:true});
      owned=true;handJournal=journal(client+':'+crypto.randomUUID());
      notice('已取得控制权，可继续操作。');return;
    }
    if(name==='exit'){
      frozen=true;revokeControl('exit');await waitRecognition();await handJournal.flush();
      await api('exit',{});exited=true;owned=false;ready=false;worker?.terminate();
      stream?.getTracks().forEach(t=>t.stop());stream=null;st.cameras={};
      $('connection').textContent='采集已退出';return;
    }
    if(name==='camera'){await camera();return;}
    if(name==='check'){await poll();return;}
    if(name==='home'){
      const releaseHeld=st.gripper_release_required===true;
      if(releaseHeld&&!confirm('夹爪可能仍夹着物体。确认木块已放稳或夹爪为空，且夹爪周围和回初态路径已清空。继续会先原地张爪，再回初态。'))return;
      revokeControl('return_home');epoch++;engine.interrupt('operator_pause');
      const r=await api('home',{release_held:releaseHeld});if(!r.ok)throw Error(r.reason);
      notice(releaseHeld?'正在原地张爪，再低速回初态。可按 Esc 暂停。':
        '正在低速回初态并张爪。可按 Esc 暂停，到位后需手动启用遥操。');return;
    }
    if(name==='teach'){await api('teach',{});return;}
    if(name==='arm'){
      if(busyControl)await busyControl;
      const requestedEpoch=++epoch;engine.interrupt('tracking_recovery');
      transitAgeSamples=[]; // A fresh explicit attempt must not inherit a closed lease's peak.
      const r=await api('arm',{bound:Boolean(engine.boundLabel)});
      if(epoch!==requestedEpoch){await api('pause',{});return;}
      if(!r.ok)throw Error(r.reason);
      motionBaseline=st.feedback?.valid?[...st.feedback.xyz_m]:null;
      lease=r.lease;seq=0;return;
    }
    if(name==='start'){
      revokeControl('record_start');await waitRecognition();await handJournal.flush();
      if(!window.MediaRecorder)throw Error('此浏览器缺少人手录像支持');
      videoLog=new HandVideo(stream,(i,ext,blob)=>api('hand?episode='+activeEpisode+'&index='+i+'&ext='+ext,blob,true));
      const r=await api('start',{bound:Boolean(engine.boundLabel),hand_camera:stream.getVideoTracks()[0].getSettings(),
        placement:$('note').value,clock_sync:sync,hand_parameters:{...engine.parameters,
          motion_speed_scale:Number($('motion-speed').value),preferred_hand:engine.preference,
          gesture_id_schema:GESTURE_SCHEMA,gesture_ids:GESTURE_IDS,shape_id_schema:SHAPE_SCHEMA,shape_ids:SHAPE_IDS,
          gesture_strategy:'geometric-shape-rock-pause-v1',wrist_filter:WRIST_FILTER}});
      activeEpisode=r.episode;handJournal=journal(activeEpisode);handBoundary=null;skippedControls=0;
      epoch++;engine.resetForScene();frozen=false;videoLog.start();
      notice('已录制。准备好后点击启用遥操。');return;
    }
    if(['success','failure','abandoned'].includes(name)){
      frozen=true;revokeControl('record_cutoff');videoLog?.stop();
      await api('mark',{episode:activeEpisode,outcome:name,reason:$('note').value});
      await waitRecognition();handBoundary=handJournal.freeze(Date.now());return;
    }
    if(name==='partial'&&!confirm('未通过完整性检查的真机示范会移到回收站，不会编号。继续？'))return;
    let boundary=handBoundary||handJournal.freeze(Date.now()),hand=null;
    try{await waitRecognition();boundary=await handJournal.flushBoundary(boundary);hand=videoLog&&await videoLog.finish();}
    catch(e){if(name!=='partial')throw e;boundary={...boundary,error:e.message};}
    const saved=await api('save',{episode:activeEpisode,boundary,hand_video:hand,allow_incomplete:name==='partial',
      skipped_control_requests:skippedControls});
    activeEpisode=null;videoLog=null;frozen=false;epoch++;engine.resetForScene();handJournal=journal(client+':'+crypto.randomUUID());
    if(saved.archive_status==='success')notice('已保存成功示范 '+saved.demo_number+' · '+saved.recording_directory);
    else if(saved.archive_status==='discarded')notice('本条未进入成功示范目录，已移到回收站。');
    else notice('已保存 '+saved.episode_id+(saved.complete?'':' · 不完整 '+saved.issues.join('，')));
  }finally{pendingOp=false;if(!exited)await poll();else{drawStatus();$('connection').textContent='采集已退出';}}
}
for(const id of ['camera','arm','pause','home','teach','check','start','success','failure','abandoned','save','partial','exit','takeover']){
  $(id).onclick=()=>action(id).catch(e=>{notice(e.message);rememberIssue('操作失败',e.message);drawTransmission();});
}
$('hand-select').onchange=()=>{engine.preference=$('hand-select').value;engine.reset();drawStatus();};
$('motion-speed').onchange=()=>engine.resetMotion();
document.addEventListener('keydown',e=>{
  if(e.key==='Escape'&&!e.repeat&&owned&&!exited){
    e.preventDefault();void action('pause').catch(err=>{notice('停止未确认：'+err.message);rememberIssue('停止未确认',err.message);drawTransmission();});
  }
});
drawStatus();loop();requestAnimationFrame(frameLoop);
