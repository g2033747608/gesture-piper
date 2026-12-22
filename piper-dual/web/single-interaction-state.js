/** One real hand and one real arm. No synthetic right-hand observations. */
import {MeasurementJournal} from './measurement-journal.js';
import {GESTURE,TRANSPORT} from './control-config.js';
import {gestureMode,releasesBindingGuard,isBindingPalm} from './gesture-modes.js';
import {RockPause} from './rock-pause.js';

export function createSingleJournal(options) {
  return new MeasurementJournal({...options,batchSize:TRANSPORT.journal_batch_size,capacity:TRANSPORT.journal_capacity});
}
export function logSingleControlResult(journal,fields,context) {
  journal.add('camera_event',{...fields,event:'control_result'},context);
}
export function operationExplicitlyRejected(error) {
  return error?.status>=400&&error.status<500&&error.response?.queued!==true;
}

export const SINGLE_DEFAULTS = GESTURE;

// Apply the workstation gain once to the raw server settings in either mode.
export function stationGestureParameters(gesture) {
  return {...gesture, motion_gain:gesture.motion_gain*2, xy_smoothing_ms:150};
}

/** Smooth small changes in XY direction without replaying motion on a stop. */
export function smoothXyDelta(delta, captureMs, previous, timeConstantMs) {
  const magnitude = Math.hypot(...delta);
  if (!magnitude) return null;
  const dt = previous ? captureMs - previous.captureMs : 0;
  let filtered = delta;
  if (timeConstantMs > 0 && dt > 0 && dt <= timeConstantMs * 2) {
    const alignment = delta.reduce((dot, value, i) => dot + value * previous.delta[i], 0);
    if (alignment >= .5 * magnitude * Math.hypot(...previous.delta)) {
      const alpha = -Math.expm1(-dt / timeConstantMs);
      filtered = delta.map((value, i) => {
        const blended = previous.delta[i] + alpha * (value - previous.delta[i]);
        return blended * value > 0 ? blended : 0;
      });
      const scale = Math.min(1, magnitude / Math.hypot(...filtered));
      filtered = filtered.map(value => value * scale);
    }
  }
  return {captureMs, delta: filtered};
}

export class SingleInteractionState {
  constructor(parameters={}) { this.parameters={...SINGLE_DEFAULTS,...parameters};this.manualPaused=false;this.preference='auto';this.reset(); }
  reset() {
    this.rockPause=new RockPause(undefined,this.parameters);
    this.boundLabel=null;this.bindingLabel=null;this.bindingSince=null;this.bindingWrist=null;this.bindingProgress=0;
    this.palmBindingGuard=true;this.lastCapture=null;this.lastId=null;this.lastWrist=null;
    this.recoverySince=null;this.recoveryCount=0;this.resetMotion();this.reason='binding_required';
  }
  resetForScene() {
    const label=this.boundLabel,guard=this.palmBindingGuard;
    this.reset();
    if(label) {
      this.boundLabel=this.bindingLabel=label;this.bindingProgress=1;
      this.palmBindingGuard=guard;this.reason='tracking_recovery';
    }
  }
  resetMotion() {this.candidate='HOLD';this.candidateSince=null;this.mode='HOLD';this.anchor=null;this.xyMotionSample=null;}
  interrupt(reason) {this.resetMotion();this.rockPause.breakContinuity();this.recoverySince=null;this.recoveryCount=0;this.lastWrist=null;this.reason=reason;}
  setPaused(value) {this.manualPaused=Boolean(value);this.interrupt(value?'operator_pause':'tracking_recovery');}
  select(measurement) {
    const p=this.parameters;
    let hands=measurement.hands.filter(h=>h.valid&&h.identity_score>=p.identity_score_min);
    const required=this.boundLabel??(this.preference==='auto'?null:this.preference);
    if(required)hands=hands.filter(h=>h.raw_label===required);
    // Before binding, avoid silently picking one of two people/hands.
    if(!this.boundLabel)hands=hands.filter(h=>isBindingPalm(h,p));
    return hands.length===1?hands[0]:null;
  }
  update(measurement, nowEpochMs, speed=this.parameters.speed_scale_default) {
    const p=this.parameters,now=measurement.capture_epoch_ms;
    const fresh=measurement.accepted_recognition===true&&Number.isFinite(now)&&nowEpochMs-now>=0&&nowEpochMs-now<=p.maximum_age_ms;
    const ordered=Number.isFinite(now)&&(this.lastCapture===null||now>this.lastCapture)&&measurement.measurement_id!==this.lastId;
    const gap=this.lastCapture===null||now-this.lastCapture>p.frame_gap_ms;
    let hand=fresh&&ordered?this.select(measurement):null;
    this.lastId=measurement.measurement_id;if(Number.isFinite(now)&&ordered)this.lastCapture=now;
    if(!hand) {
      // A fresh frame without the hand still ends any rock confirmation window.
      if(this.rockPause.lastTime!==null&&fresh&&ordered)this.rockPause.update(null,now);
      this.bindingSince=null;this.bindingProgress=0;this.bindingWrist=null;
      this.interrupt(!fresh?'stale_recognition':!ordered?'out_of_order_measurement':this.boundLabel?'hand_lost':'binding_required');
      const candidates=this.boundLabel?measurement.hands.filter(h=>h.raw_label===this.boundLabel):measurement.hands;
      const observed=candidates.length===1?{...candidates[0],valid:false,invalid_reason:candidates[0].invalid_reason??this.reason}:null;
      return this.output(observed,measurement);
    }
    const wrist=hand.image_landmarks_21[0].slice(0,2);
    if(!this.boundLabel) {
      if(gap||this.bindingLabel!==hand.raw_label||!this.bindingWrist||Math.hypot(...wrist.map((v,i)=>v-this.bindingWrist[i]))>p.binding_wrist_drift) {
        this.bindingSince=now;this.bindingLabel=hand.raw_label;this.bindingWrist=[...wrist];
      }
      this.bindingProgress=Math.min(1,(now-this.bindingSince)/p.binding_ms);
      if(this.bindingProgress>=1) {this.boundLabel=hand.raw_label;this.palmBindingGuard=true;this.interrupt('binding_complete');}
      else this.reason='binding_in_progress';
      return this.output(hand,measurement);
    }
    if(gap||this.lastWrist&&Math.hypot(...wrist.map((v,i)=>v-this.lastWrist[i]))>p.recovery_wrist_jump)this.interrupt('tracking_recovery');
    this.lastWrist=[...wrist];
    if(this.manualPaused) {this.resetMotion();this.reason='operator_pause';return this.output(hand,measurement);}
    // Rock latches a neutral HOLD that keeps teleoperation armed; a recognised
    // shape held for rock_confirm_ms resumes from the current wrist position.
    let rock=null;
    if(hand.shape!==undefined) {
      rock=this.rockPause.update(hand.shape,now);
      hand={...hand,rock_pause:rock};
    } else this.rockPause.breakContinuity();
    if(rock?.reanchor||this.rockPause.paused||hand.shape==='rock') {
      this.resetMotion();
      if(rock?.reanchor)this.anchor=[...wrist];
      this.reason=rock?.reanchor?'rock_reanchor':this.rockPause.paused?'rock_paused':'rock_candidate';
      return this.output(hand,measurement);
    }
    const candidate=gestureMode(hand,p);
    if(this.palmBindingGuard) {
      if(!releasesBindingGuard(candidate)) {this.reason='binding_complete';return this.output(hand,measurement);}
      this.palmBindingGuard=false;this.interrupt('binding_gesture_released');
    }
    this.recoverySince??=now;this.recoveryCount++;
    if(this.recoveryCount<p.recovery_samples||now-this.recoverySince<p.recovery_ms) {
      this.resetMotion();this.reason='tracking_recovery';return this.output(hand,measurement);
    }
    if(candidate==='HOLD') {this.resetMotion();this.reason='unknown_gesture';return this.output(hand,measurement);}
    if(candidate!==this.candidate) {this.resetMotion();this.candidate=candidate;this.candidateSince=now;}
    if(now-this.candidateSince<p.mode_confirm_ms) {this.reason='gesture_mode_confirmation';return this.output(hand,measurement);}
    this.mode=candidate;
    if(!this.anchor) {this.anchor=[...wrist];this.reason='gesture_motion_baseline';return this.output(hand,measurement);}
    const du=wrist[0]-this.anchor[0],dv=wrist[1]-this.anchor[1];
    // XY has one vector gate: emit and consume both components together so
    // a shallow diagonal does not alternate between horizontal/vertical steps.
    const xyMotion=candidate==='XY_HOLD'&&Math.hypot(du,dv)>p.wrist_dead_zone;
    const x=xyMotion?du:0,y=candidate==='XY_HOLD'?(xyMotion?dv:0):(Math.abs(dv)>p.wrist_dead_zone?dv:0);
    const xyGain=candidate==='XY_HOLD'?(p.xy_gain_multiplier??1):1;
    const gain=p.motion_gain*xyGain*Math.max(p.speed_scale_min,Math.min(p.speed_scale_max,Number(speed)||p.speed_scale_default));
    // Push-T's top camera has screen up = +X and screen right = -Y.
    // Raw webcam du is opposite mirrored display motion; image up raises Z.
    const delta=candidate==='XY_HOLD'?[-y*gain,x*gain,0]:[0,0,-y*gain];
    const scale=Math.min(1,p.max_step_m/Math.max(1e-9,Math.hypot(...delta)));
    if(xyMotion)this.anchor=[...wrist];else if(candidate!=='XY_HOLD'&&y)this.anchor[1]=wrist[1];
    this.reason=candidate==='XY_HOLD'?'xy_motion':'z_motion';
    const boundedDelta=delta.map(v=>v===0?0:v*scale);
    if(candidate==='XY_HOLD'&&p.xy_smoothing_ms>0){
      this.xyMotionSample=smoothXyDelta(boundedDelta,now,this.xyMotionSample,p.xy_smoothing_ms);
      return this.output(hand,measurement,this.xyMotionSample?.delta??boundedDelta);
    }
    return this.output(hand,measurement,boundedDelta);
  }
  output(hand,measurement,delta=[0,0,0]) {
    const selected=hand?{...hand,bound_side:'left'}:null;
    // Preserve true handedness; left is the robot channel, not the human hand.
    measurement.hands=selected?[selected]:[];
    measurement.control_hand_raw_label=this.boundLabel;
    const active=this.boundLabel&&!this.manualPaused&&!this.palmBindingGuard&&selected?.valid;
    return {measurement,hand:selected,reason:this.reason,mode:active?this.mode:'HOLD',delta:active?delta:[0,0,0],
      calibrated:Boolean(this.boundLabel),bindingProgress:this.bindingProgress,
      bindingLabel:this.boundLabel??this.bindingLabel,palmBindingGuard:this.palmBindingGuard,
      canSendControl:Boolean(active)};
  }
}

export function continuousPacket(next,telemetry,taskId='push_t') {
  if(!next.canSendControl)return null;
  const packet={command:'continuous_input',control_protocol:'gesture-rate-gripper-v3',mode:next.mode==='XY_HOLD'?'XY':'Z',
    interaction_modes:[next.mode],delta_task_m:{left:[...next.delta]},release_intent:[next.mode==='Z_OPEN'],
    measurement_id:next.measurement.measurement_id,sentAt:next.measurement.capture_epoch_ms,telemetry};
  if(taskId==='push_t')packet.widths_m=[0];
  return packet;
}

/** The controller consumes visible; valid is retained for research diagnostics. */
export function singleHandTelemetry(next) {
  const valid=Boolean(next?.hand?.valid),hand=next?.hand;
  return {left:{gesture:hand?.gesture??'None',confidence:hand?.gesture_score??0,visible:valid,valid,
    ...(hand?.shape!==undefined?{shape:hand.shape,rock_pause:hand.rock_pause??null}:{})}};
}

const NEUTRAL_HOLD_REASONS=['unknown_gesture','gesture_mode_confirmation','rock_candidate','rock_paused','rock_reanchor'];
export function singleTelemetry(engine,next,diagnostic,speed=GESTURE.speed_scale_default) {
  let controlMode=next?.mode==='XY_HOLD'?'XY':'Z';
  // A neutral HOLD (rock pause, unrecognised shape) keeps control armed: IDLE, not PAUSE.
  if(next?.mode==='HOLD')controlMode=next.canSendControl&&!engine.manualPaused&&NEUTRAL_HOLD_REASONS.includes(engine.reason)?'IDLE':'PAUSE';
  return {calibrated:Boolean(engine.boundLabel),
    calibration:{phase:engine.boundLabel?'READY':'BINDING',palm_binding_guard:engine.palmBindingGuard,bound_raw_label:engine.boundLabel},
    aperture_calibration:{phase:'NOT_REQUIRED',reason:'categorical_rate_control'},
    control_mode:controlMode,
    mode:next?.mode??'HOLD',pause_reason:engine.reason,tracking_valid:Boolean(next?.hand?.valid),
    hands:singleHandTelemetry(next),operator_control:{motion_mapping:'incremental',motion_speed_scale:Number(speed)},
    recognition_result:diagnostic,recordable:Boolean(next?.canSendControl)};
}

/** Buttons follow confirmed backend recording state; task success never saves. */
export function recordingButtons(status, connected, pending=false) {
  const terminal=['DONE','FAIL'].includes(status.task_state);
  const finishing=status.recording && status.task_state==='DONE' && status.success_tail?.seconds>0 && !status.episode_end;
  const idle=connected&&!status.saving&&!pending&&!finishing;
  return {record_start:idle&&!status.recording&&!terminal,
    record_save:idle&&status.recording&&status.task_state==='DONE',
    record_failure:idle&&status.recording,record_discard:idle&&status.recording,
    reset:idle&&!status.recording,record_stop:idle&&!status.recording};
}
