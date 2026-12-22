// Logging only: never changes the hand engine, motion filters, or commands.
export const GESTURE_IDS = Object.freeze({None:0, Closed_Fist:1, Open_Palm:2,
  ILoveYou:3, Pointing_Up:4, Thumb_Down:5, Thumb_Up:6, Victory:7});
export const GESTURE_SCHEMA = 'piper-gesture-id-v1';
// Geometric hand shapes (web/hand-shape.js). 0 is reserved for Unknown/absent.
export const SHAPE_IDS = Object.freeze({Unknown:0, palm:1, fist:2, ILoveYou:3, rock:4, like:5,
  one:6, two:7, three:8, three2:9, four:10});
export const SHAPE_SCHEMA = 'piper-hand-shape-id-v1';
export const WRIST_FILTER = Object.freeze({method:'ema-v1',tau_ms:75,coordinate:'normalized_image_xy',
  displacement:'difference_between_consecutive_filtered_samples',purpose:'logging_only'});

export class WristJournalFilter {
  constructor(){this.sample=null;}
  update(wrist,captureMs,identity,maxGapMs){
    if(!wrist||!wrist.every(Number.isFinite)||!Number.isFinite(captureMs)||!identity){
      this.sample=null;
      return {filtered_wrist:null,filtered_wrist_delta:null};
    }
    const previous=this.sample, dt=previous?captureMs-previous.captureMs:0;
    const continuous=previous?.identity===identity&&dt>0&&dt<=maxGapMs;
    const alpha=continuous?-Math.expm1(-dt/WRIST_FILTER.tau_ms):1;
    const position=continuous?wrist.map((v,i)=>previous.position[i]+alpha*(v-previous.position[i])):[...wrist];
    this.sample={position,captureMs,identity};
    return {filtered_wrist:position,filtered_wrist_delta:continuous?position.map((v,i)=>v-previous.position[i]):null};
  }
}
export function recordedMeasurement(measurement) {
  const result=structuredClone(measurement);
  result.gesture_id_schema=GESTURE_SCHEMA;
  result.hands=result.hands.map(hand=>({...hand,gesture_id:Object.hasOwn(GESTURE_IDS,hand.gesture)?GESTURE_IDS[hand.gesture]:0,
    ...(hand.shape!==undefined?{shape_id:Object.hasOwn(SHAPE_IDS,hand.shape)?SHAPE_IDS[hand.shape]:0}:{})}));
  if(result.hands.some(hand=>hand.shape!==undefined))result.shape_id_schema=SHAPE_SCHEMA;
  return result;
}
export function recordedControl(next, engine, anchorBefore, filter, measurement) {
  const wrist=next.hand?.valid?next.hand.image_landmarks_21[0].slice(0,2):null;
  const identity=next.hand?.raw_label?`${measurement.source_control_epoch}:${next.hand.raw_label}`:null;
  return {mode:next.mode,delta:[...next.delta],reason:next.reason,
    anchor_before:anchorBefore&&[...anchorBefore],anchor_after:engine.anchor&&[...engine.anchor],
    wrist_used:wrist, wrist_coordinate:'normalized_image_xy',
    wrist_delta_from_anchor:wrist&&anchorBefore?wrist.map((v,i)=>v-anchorBefore[i]):null,
    ...filter.update(wrist,measurement.capture_browser_monotonic_ms,identity,engine.parameters.frame_gap_ms),
    delta_semantics:'robot_xyz_m_after_deadzone_mapping_and_step_limit',
    shape:next.hand?.shape??null,rock_pause:next.hand?.rock_pause??null,
    bound_label:engine.boundLabel,can_send:next.canSendControl};
}
