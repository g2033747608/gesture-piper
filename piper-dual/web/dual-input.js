import {SingleInteractionState} from './single-interaction-state.js';

export const sides = ['left', 'right'];
export const DUAL_XY_TUNING = Object.freeze({xy_smoothing_ms:150,xy_gain_multiplier:4});
const XY_DROPOUT_MAX_MS=70;
export class DualHands {
  constructor(labels) {
    this.engines = {};
    this.xyDeferrals = {};
    for (const side of sides) {
      const engine = new SingleInteractionState(DUAL_XY_TUNING);
      engine.preference = labels[side];
      this.engines[side] = engine;
    }
  }
  resetMotion() {
    this.xyDeferrals = {};
    for (const engine of Object.values(this.engines)) {
      engine.interrupt('tracking_recovery');
      engine.palmBindingGuard = true;
    }
  }
  confirmXyDeferrals(requested,accepted) {
    for(const side of requested){
      if(!accepted.includes(side)&&this.xyDeferrals[side]!==undefined){
        delete this.xyDeferrals[side];
        this.engines[side].interrupt('unknown_gesture');
      }
    }
  }
  update(measurement, time, speed, allowXyDeferral=false) {
    const result = {};
    for (const side of sides) {
      // The original engine narrows measurement.hands to its chosen hand.
      const frame = {...measurement, hands: [...measurement.hands]};
      const engine=this.engines[side];
      if(allowXyDeferral){
        const p=engine.parameters,captured=measurement.capture_epoch_ms;
        const age=time-captured,gap=captured-engine.lastCapture;
        const fresh=measurement.accepted_recognition===true&&age>=0&&age<=p.maximum_age_ms&&
          gap>0&&gap<=p.frame_gap_ms&&measurement.measurement_id!==engine.lastId;
        const hand=fresh?engine.select(frame):null;
        const wrist=hand?.image_landmarks_21?.[0]?.slice(0,2);
        const continuous=Boolean(wrist&&engine.lastWrist&&Math.hypot(...wrist.map((v,i)=>v-engine.lastWrist[i]))<=p.recovery_wrist_jump);
        const previousExpiry=this.xyDeferrals[side];
        if(previousExpiry!==undefined){
          delete this.xyDeferrals[side];
          if(continuous&&time<previousExpiry&&hand.gesture==='ILoveYou'&&hand.gesture_score>=p.motion_score_min){
            engine.anchor=[...wrist];
            engine.xyMotionSample=null;
          }else engine.interrupt('unknown_gesture');
        }else if(continuous&&engine.mode==='XY_HOLD'&&!engine.manualPaused&&
            (hand.gesture==='None'||hand.gesture==='Unknown'||hand.gesture==='ILoveYou'&&hand.gesture_score<p.motion_score_min)){
          const expiresAt=Math.min(time+XY_DROPOUT_MAX_MS,engine.lastCapture+p.maximum_age_ms);
          if(expiresAt>time){
            this.xyDeferrals[side]=expiresAt;
            result[side]={hand,mode:'HOLD',delta:[0,0,0],reason:'gesture_dropout_pending',calibrated:true,
              canSendControl:false,deferXyHold:true,measurement:frame};
            continue;
          }
        }
      }
      const next = engine.update(frame, time, speed);
      result[side] = next;
    }
    return result;
  }
}
