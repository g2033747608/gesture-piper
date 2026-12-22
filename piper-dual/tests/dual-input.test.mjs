import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {configureControls} from '../web/control-config.js';
import {DualHands} from '../web/dual-input.js';
import {SingleInteractionState,stationGestureParameters} from '../web/single-interaction-state.js';

const config=JSON.parse(readFileSync(new URL('../config/control.json',import.meta.url)));
configureControls(stationGestureParameters(config.gesture),config.transport);
for (const swapped of [false,true]) test('two independent hands, swapped='+swapped,()=>{
  const l=swapped?'right':'left', r=swapped?'left':'right';
  const engines=new DualHands({left:l,right:r});
  let t=8000,output;
  function frame(gl,gr,x) {
    const hand=(gesture,raw_label,x)=>gesture && ({gesture,raw_label,identity_score:.99,gesture_score:.99,valid:true,
      image_landmarks_21:Array.from({length:21},()=>[x,.5,0])});
    t+=50;
    const m={capture_epoch_ms:t,accepted_recognition:true,measurement_id:String(t),
      hands:[hand(gl,l,.4+x),hand(gr,r,.7-x)].filter(Boolean)};
    output=engines.update(m,t+2,.8);
    assert.equal(m.hands.length,Number(Boolean(gl))+Number(Boolean(gr)));
  }
  for(let i=0;i<50;i++) frame('Open_Palm','Open_Palm',0);
  assert.ok(output.left.calibrated && output.right.calibrated);
  for(let i=0;i<20;i++) frame('ILoveYou','ILoveYou',i*.003);
  assert.ok(output.left.delta[1]>0 && output.right.delta[1]<0);
  frame(null,'ILoveYou',.061);
  assert.equal(output.left.mode,'HOLD'); assert.equal(output.left.canSendControl,false);
  assert.equal(output.right.mode,'XY_HOLD');
  for(let i=0;i<12;i++) frame('Closed_Fist','ILoveYou',.06);
  assert.equal(output.left.mode,'Z_CLOSE'); assert.equal(output.right.mode,'XY_HOLD');
});

function preparedHands(mode='XY_HOLD') {
  const hands=new DualHands({left:'left',right:'right'});
  function prepare(engine,side){
    Object.assign(engine,{boundLabel:side,palmBindingGuard:false,mode,candidate:mode,candidateSince:7000,
      anchor:[.5,.5],lastWrist:[.5,.5],lastCapture:8000,lastId:'base',recoverySince:7000,recoveryCount:10});
  }
  for(const side of ['left','right'])prepare(hands.engines[side],side);
  const single=new SingleInteractionState({xy_smoothing_ms:150,motion_gain:config.gesture.motion_gain*2});
  prepare(single,'left');
  const makeFrame=(t,gesture,u,v,right='ILoveYou')=>({measurement_id:String(t),capture_epoch_ms:t,
    accepted_recognition:true,hands:[[gesture,'left',u,v],[right,'right',u,v]].filter(([g])=>g).map(([g,raw_label,x,y])=>
      ({gesture:g,raw_label,valid:true,identity_score:.99,gesture_score:.99,image_landmarks_21:[[x,y,0]]}))});
  return {hands,single,makeFrame};
}

test('both arms match single-arm XY smoothing and vertical gain',()=>{
  const {hands,single,makeFrame}=preparedHands();
  for(const [i,x,y] of [[1,.503,.503],[2,.506,.507],[3,.511,.510]]){
    const t=8000+i*40,m=makeFrame(t,'ILoveYou',x,y);
    const result=hands.update(m,t+2,.8);
    const expected=single.update({...m,hands:[m.hands[0]]},t+2,.8).delta;
    assert.deepEqual(result.left.delta,expected);assert.deepEqual(result.right.delta,expected);
  }
  const vertical=preparedHands('Z_CLOSE');
  const z=vertical.hands.update(vertical.makeFrame(8040,'Closed_Fist',.5,.504,'Closed_Fist'),8042,.8);
  assert.ok(Math.abs(z.left.delta[2]+.004*.8*config.gesture.motion_gain*2)<1e-12);
  assert.deepEqual(z.left.delta,z.right.delta);
});

test('single-arm gain clips both hands at the same step limit',()=>{
  const {hands,makeFrame}=preparedHands();
  const small=hands.update(makeFrame(8040,'ILoveYou',.5022,.5),8042,.6);
  const expected=.0022*.6*2*config.gesture.motion_gain;
  assert.ok(Math.abs(small.left.delta[1]-expected)<1e-12);
  assert.deepEqual(small.right.delta,small.left.delta);
  const fast=preparedHands();
  const clipped=fast.hands.update(fast.makeFrame(8040,'ILoveYou',.52,.5),8042,1);
  for(const side of ['left','right'])assert.ok(Math.abs(Math.hypot(...clipped[side].delta)-config.gesture.max_step_m)<1e-12);
});

test('an allowed one-side classifier dropout leaves the other input intact and does not accumulate travel',()=>{
  const {hands,makeFrame}=preparedHands();
  const questionable=hands.update(makeFrame(8085,'None',.504,.504),8087,.8,true);
  assert.equal(questionable.left.deferXyHold,true);
  assert.deepEqual(questionable.left.delta,[0,0,0]);
  assert.equal(questionable.right.mode,'XY_HOLD');
  assert.ok(questionable.right.delta.some(Boolean));
  hands.confirmXyDeferrals(['left'],['left']);
  const recovered=hands.update(makeFrame(8130,'ILoveYou',.510,.510),8132,.8,true);
  assert.equal(recovered.left.mode,'XY_HOLD');
  assert.deepEqual(recovered.left.delta,[0,0,0]);
});

test('two doubtful frames, hand loss, and server-rejected deferral request actual HOLD',()=>{
  for(const next of ['None',null,'ILoveYou']){
    const {hands,makeFrame}=preparedHands();
    const first=hands.update(makeFrame(8085,'None',.505,.505),8087,.8,true);
    assert.equal(first.left.deferXyHold,true);
    if(next==='ILoveYou')hands.confirmXyDeferrals(['left'],[]);
    const second=hands.update(makeFrame(8130,next,.510,.510),8132,.8,true);
    assert.equal(second.left.mode,'HOLD');assert.equal(second.left.deferXyHold,undefined);
    assert.equal(second.right.mode,'XY_HOLD');
  }
});
