import {configureControls,GESTURE} from '../web/control-config.js';
import {readFileSync} from 'node:fs';
const unifiedConfig=JSON.parse(readFileSync(new URL('../config/control.json',import.meta.url),'utf8'));
configureControls(unifiedConfig.gesture,unifiedConfig.transport);
import test from 'node:test';
import assert from 'node:assert/strict';
import {explainHandShape,HAND_SHAPES} from '../web/hand-shape.js';
import {handMeasurement} from '../web/hand-measurement.js';
import {gestureMode,isXyGesture,isUncertainGesture,isBindingPalm,handGestureText} from '../web/gesture-modes.js';
import {RockPause} from '../web/rock-pause.js';
import {SingleInteractionState} from '../web/single-interaction-state.js';
import {DualHands} from '../web/dual-input.js';
import {recordedMeasurement,recordedControl,SHAPE_IDS,WristJournalFilter} from '../web/demonstration-fields.js';
import {gestureResult,poseResult} from './fixtures/hand-shapes.mjs';

const measure=(raw,t,extra={})=>handMeasurement(raw,{width:640,height:480,id:`m-${t}`,capturedEpochMs:t,recognizeShapes:true,...extra});

test('geometric classifier separates the control shapes, rock and thumbs-up',()=>{
  for(const pose of ['palm','ILoveYou','rock','fist','like']) {
    const hand=measure(poseResult(pose),0).hands[0];
    assert.equal(hand.shape,pose,pose);
    assert.equal(hand.shape_source,'world');
    assert.equal(hand.shape_reason,'matched');
  }
  assert.deepEqual([...HAND_SHAPES].sort(),['ILoveYou','fist','four','like','one','palm','rock','three','three2','two']);
});

test('shape thresholds come from control.json and borderline thumbs stay Unknown',()=>{
  const raw=poseResult('ILoveYou'),width=640,height=480;
  const points=raw.landmarks[0].map(p=>[p.x,p.y,p.z]),world=raw.worldLandmarks[0].map(p=>[p.x,p.y,p.z]);
  assert.equal(explainHandShape(points,world,width,height).shape,'ILoveYou');
  const strict=explainHandShape(points,world,width,height,{shape_thumb_spread_min:5});
  assert.equal(strict.shape,'Unknown');
  assert.equal(strict.reason,'thumb_spread_between_thresholds');
  assert.equal(GESTURE.shape_thumb_spread_min,unifiedConfig.gesture.shape_thumb_spread_min);
});

test('shape diagnostics are recorded for field threshold tuning',()=>{
  const hand=measure(poseResult('rock'),0).hands[0];
  assert.equal(hand.shape_detail.pattern,'1001');
  assert.ok(hand.shape_detail.thumb.spread<=GESTURE.shape_thumb_tucked_max);
  assert.ok(Number.isFinite(hand.shape_detail.fingers.middle.straightness));
});

test('without recognizeShapes the measurement keeps the MediaPipe-only schema',()=>{
  const m=handMeasurement(poseResult('palm'),{width:640,height:480,id:'legacy',capturedEpochMs:0});
  assert.equal('shape' in m.hands[0],false);
  assert.equal('shape_detail' in m.hands[0],false);
});

test('a present shape decides the mode; MediaPipe label and score are ignored',()=>{
  const p=GESTURE;
  assert.equal(gestureMode({shape:'fist',gesture:'Open_Palm',gesture_score:.1},p),'Z_CLOSE');
  assert.equal(gestureMode({shape:'palm',gesture:'None',gesture_score:0},p),'Z_OPEN');
  assert.equal(gestureMode({shape:'ILoveYou',gesture:'Closed_Fist',gesture_score:.2},p),'XY_HOLD');
  for(const shape of ['like','rock','two','Unknown'])assert.equal(gestureMode({shape,gesture:'ILoveYou',gesture_score:1},p),'HOLD');
  // Legacy hands without a shape keep the configured MediaPipe score gates.
  assert.equal(gestureMode({gesture:'ILoveYou',gesture_score:p.motion_score_min},p),'XY_HOLD');
  assert.equal(gestureMode({gesture:'ILoveYou',gesture_score:p.motion_score_min-.01},p),'HOLD');
  assert.equal(isXyGesture({shape:'ILoveYou',gesture:'None'},p),true);
  assert.equal(isUncertainGesture({shape:'Unknown',gesture:'ILoveYou',gesture_score:1},p),true);
  assert.equal(isUncertainGesture({shape:'rock',gesture:'None'},p),false);
  assert.equal(isUncertainGesture({gesture:'None'},p),true);
  assert.equal(isBindingPalm({shape:'palm',gesture:'None',gesture_score:0},p),true);
  assert.equal(isBindingPalm({shape:'four',gesture:'Open_Palm',gesture_score:1},p),false);
  assert.match(handGestureText({shape:'rock',gesture:'ILoveYou'}),/rock/);
  assert.equal(handGestureText(null),'未检测');
});

test('an engine built before the server config arrives picks up rock timing later',()=>{
  // The page constructs its engine at import time and fills parameters after /api/status.
  const params={};
  const gate=new RockPause(undefined,params);
  assert.throws(()=>gate.update('rock',0),/not configured/);
  Object.assign(params,{rock_confirm_ms:100,rock_max_gap_ms:250});
  gate.update('rock',10);
  assert.deepEqual(gate.update('rock',110).event,{type:'start',at:10});
});

test('rock pause timing follows the configured confirm window',()=>{
  const gate=new RockPause();
  const step=GESTURE.rock_confirm_ms/2;
  assert.equal(gate.update('rock',1000).paused,false);
  assert.equal(gate.update('rock',1000+step).paused,false);
  assert.deepEqual(gate.update('rock',1000+2*step).event,{type:'start',at:1000});
  assert.equal(gate.update('like',1200).hold,true);
  const end=gate.update('like',1200+GESTURE.rock_confirm_ms);
  assert.deepEqual(end.event,{type:'end',at:1200+GESTURE.rock_confirm_ms});
  assert.equal(end.reanchor,true);
  assert.throws(()=>gate.update('rock',1000),RangeError);
});

function singleRun() {
  const engine=new SingleInteractionState();
  const frame=(t,pose,dx=0)=>{
    const m=measure(poseResult(pose,{dx}),t);
    assert.equal(m.hands[0].shape,pose);
    return engine.update(m,t+10);
  };
  return {engine,frame};
}
const assertNeutralHold=next=>{
  assert.equal(next.mode,'HOLD');
  assert.deepEqual(next.delta,[0,0,0]);
  // HOLD heartbeats keep teleoperation armed instead of revoking it.
  assert.equal(next.canSendControl,true);
};

test('geometric binding, rock pause and resume without a wrist jump',()=>{
  const {engine,frame}=singleRun();
  for(let t=1000;t<=3000;t+=50)frame(t,'palm');
  assert.equal(engine.boundLabel,'left');
  let next;
  for(let t=3050;t<=3650;t+=50)next=frame(t,'ILoveYou');
  assert.equal(next.mode,'XY_HOLD');
  assert.ok(Math.hypot(...frame(3700,'ILoveYou',.02).delta)>0);
  next=frame(3750,'rock',.05);assert.equal(next.reason,'rock_candidate');assertNeutralHold(next);
  next=frame(3800,'rock',.06);assert.equal(next.reason,'rock_candidate');assertNeutralHold(next);
  next=frame(3850,'rock',.07);assert.equal(next.reason,'rock_paused');assertNeutralHold(next);
  assert.deepEqual(next.hand.rock_pause.event,{type:'start',at:3750});
  frame(3900,'ILoveYou',.1);
  engine.update({measurement_id:'lost',capture_epoch_ms:3950,accepted_recognition:true,hands:[]},3960);
  next=frame(4000,'like',.11);assert.equal(next.reason,'rock_paused');
  next=frame(4050,'like',.12);assert.equal(next.reason,'rock_paused');
  next=frame(4100,'like',.13);assert.equal(next.reason,'rock_reanchor');assertNeutralHold(next);
  assert.deepEqual(next.hand.rock_pause.event,{type:'end',at:4100});
  for(let t=4150;t<=4400;t+=50)next=frame(t,'like',.14);
  assert.equal(next.reason,'unknown_gesture');assertNeutralHold(next);
  for(const [start,pose,mode] of [[4450,'fist','Z_CLOSE'],[4750,'palm','Z_OPEN'],[5050,'ILoveYou','XY_HOLD']]) {
    for(let t=start;t<=start+250;t+=50) {next=frame(t,pose,.14);assert.deepEqual(next.delta,[0,0,0]);}
    assert.equal(next.mode,mode);
  }
  assert.ok(Math.hypot(...frame(5350,'ILoveYou',.16).delta)>0);
});

test('stale and out-of-order captures break rock confirmation without clearing a latched pause',()=>{
  const engine=new SingleInteractionState({binding_ms:50});
  const tick=(t,shape,received=t+10)=>{
    const hand={raw_label:'left',valid:true,identity_score:1,shape,image_landmarks_21:[[.5,.5,0]]};
    return engine.update({measurement_id:`m-${t}`,capture_epoch_ms:t,accepted_recognition:true,hands:[hand]},received);
  };
  tick(1000,'palm');tick(1050,'palm');tick(1100,'ILoveYou');
  tick(1150,'rock');tick(1200,'rock',1410);
  assert.equal(tick(1250,'rock').reason,'rock_candidate');
  assert.equal(tick(1300,'rock').reason,'rock_candidate');
  assert.deepEqual(tick(1350,'rock').hand.rock_pause.event,{type:'start',at:1250});
  tick(1400,'fist');tick(1375,'fist');
  assert.equal(engine.rockPause.paused,true);
  assert.equal(tick(1450,'fist').reason,'rock_paused');
  assert.equal(tick(1500,'fist').reason,'rock_paused');
  assert.deepEqual(tick(1550,'fist').hand.rock_pause.event,{type:'end',at:1550});
});

test('a non-palm shape cannot bind even when MediaPipe says Open_Palm',()=>{
  const engine=new SingleInteractionState();
  let next;
  for(let t=1000;t<=3200;t+=50)next=engine.update(measure(gestureResult(['FIST'],{gestures:['Open_Palm'],scores:[.99]}),t),t+10);
  assert.equal(engine.boundLabel,null);
  assert.equal(next.reason,'binding_required');
});

test('legacy MediaPipe-only hands keep the original control path',()=>{
  const engine=new SingleInteractionState();
  let next;
  for(let t=1000;t<=3700;t+=50) {
    const m=handMeasurement(gestureResult([t<=3000?'PALM':'ILY']),{id:`old-${t}`,width:640,height:480,capturedEpochMs:t});
    next=engine.update(m,t+10);
    assert.equal('rock_pause' in next.hand,false);
  }
  assert.equal(next.mode,'XY_HOLD');
});

test('dual XY dropout waits on an Unknown shape but lets rock reach the pause gate',()=>{
  for(const [shape,reason] of [['Unknown','gesture_dropout_pending'],['rock','rock_candidate']]) {
    const hands=new DualHands({left:'left',right:'right'});
    const hand=(label,s,t)=>({raw_label:label,valid:true,identity_score:1,shape:s,gesture:'None',gesture_score:0,
      image_landmarks_21:[[label==='left'?.3:.7,.5+(t-1000)*1e-5,0]]});
    const frame=(t,left,right='ILoveYou')=>hands.update({measurement_id:`d-${t}`,capture_epoch_ms:t,
      accepted_recognition:true,hands:[hand('left',left,t),hand('right',right,t)]},t+10,GESTURE.speed_scale_default,true);
    let out;
    for(let t=1000;t<=3000;t+=50)out=frame(t,'palm','palm');
    for(let t=3050;t<=3700;t+=50)out=frame(t,'ILoveYou');
    assert.equal(out.left.mode,'XY_HOLD');
    out=frame(3750,shape);
    assert.equal(out.left.reason,reason,shape);
    assert.equal(out.left.mode,'HOLD');
  }
});

test('recordings keep the shape, its stable id and the rock pause state',()=>{
  const {engine,frame}=singleRun();
  for(let t=1000;t<=3000;t+=50)frame(t,'palm');
  for(let t=3050;t<=3700;t+=50)frame(t,'ILoveYou');
  const m=measure(poseResult('rock'),3750),original=recordedMeasurement(m);
  assert.equal(original.hands[0].shape,'rock');
  assert.equal(original.hands[0].shape_id,SHAPE_IDS.rock);
  const before=engine.anchor&&[...engine.anchor],next=engine.update(m,3760);
  const row=recordedControl(next,engine,before,new WristJournalFilter(),original);
  assert.equal(row.shape,'rock');
  assert.equal(row.rock_pause.paused,false);
  assert.equal(new Set(Object.values(SHAPE_IDS)).size,Object.keys(SHAPE_IDS).length);
});
