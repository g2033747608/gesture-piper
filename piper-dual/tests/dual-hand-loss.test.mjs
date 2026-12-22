import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {configureControls} from '../web/control-config.js';
import {poseResult} from './fixtures/hand-shapes.mjs';
import {handGestureText} from '../web/gesture-modes.js';
import {handMeasurement} from '../web/hand-measurement.js';
import {DualHands, sides} from '../web/dual-input.js';

const config=JSON.parse(readFileSync(new URL('../config/control.json',import.meta.url)));
configureControls(config.gesture,config.transport);
const source=readFileSync(new URL('../web/dual-app.js',import.meta.url),'utf8');
const start=source.indexOf('async function onFrame(d)');
const frameSource=source.slice(start,source.indexOf('\nfunction ',start+1));
assert.ok(start>=0 && frameSource.includes("api('control'"));

function bench() {
  let time=10000,id=0;
  const requests=[],pauses=[];
  const scope={
    client:'hand-loss-test',epoch:4,token:null,sending:false,sequence:0,clockOffset:0,
    config,hands:new DualHands({left:'left',right:'right'}),sides,latest:{},
    handMeasurement,handGestureText,ROCK_TEXT:{},performance:{now:()=>time+2},Date:{now:()=>time+2},
    $:()=>({value:.8}),handsUI:{left:{},right:{}},modes:{},
    align:()=>{},refreshButtons:()=>{},recordedMeasurement:structuredClone,
    handJournal:null,recordFrozen:false,logMeasurement:()=>{},
    api:async(op,body)=>{requests.push({op,body:structuredClone(body)});return {accepted:true};},
    pause:async message=>{pauses.push(message);scope.token=null;scope.epoch++;},
  };
  vm.createContext(scope);vm.runInContext(frameSource,scope);
  async function frame(left,right,x=[.3,.7],overrides={}) {
    time+=50;
    const result={landmarks:[],worldLandmarks:[],handedness:[],gestures:[]};
    [left,right].forEach((gesture,i)=>{
      if(!gesture)return;
      const shape={Open_Palm:'palm',Closed_Fist:'fist',ILoveYou:'ILoveYou'}[gesture];
      const detected=poseResult(shape,{dx:x[i]-.28,labels:[sides[i]]});
      for(const key of Object.keys(result))result[key].push(detected[key][0]);
    });
    await scope.onFrame({result,frameId:++id,control_epoch:scope.epoch,
      capturedAt:time,capturedEpochMs:time,width:640,height:480,...overrides});
    return requests.at(-1)?.body;
  }
  async function bind() {
    for(let i=0;i<Math.ceil(config.gesture.binding_ms/50)+2;i++)await frame('Open_Palm','Open_Palm');
    for(const side of sides)assert.equal(scope.hands.engines[side].boundLabel,side);
    scope.token='existing-session';scope.hands.resetMotion();
    for(let i=0;i<14;i++)await frame('ILoveYou','ILoveYou');
  }
  return {scope,requests,pauses,frame,bind,elapse:ms=>{time+=ms;}};
}

function assertHold(packet,side) {
  assert.equal(packet.arms[side].mode,'HOLD');
  assert.deepEqual(packet.arms[side].delta,[0,0,0]);
}

test('both absent hands continuously hold without releasing the session or binding',async()=>{
  const b=bench();await b.bind();
  const moved=await b.frame('ILoveYou','ILoveYou',[.32,.68]);
  assert.ok(moved.arms.left.delta[1]>0 && moved.arms.right.delta[1]<0);
  const before=b.requests.length,seq=b.scope.sequence;
  for(let i=0;i<120;i++) {
    const packet=await b.frame(null,null);
    assert.equal(b.requests.length,before+i+1);
    assert.equal(packet.sequence,seq+i+1);
    assert.equal(packet.token,'existing-session');
    for(const side of sides) {
      assertHold(packet,side);
      assert.equal(b.scope.hands.engines[side].boundLabel,side);
      assert.equal(b.scope.hands.engines[side].anchor,null);
    }
  }
  assert.equal(b.scope.token,'existing-session');
  assert.deepEqual(b.pauses,[]);
  assert.ok(b.requests.every(r=>r.op==='control'));
});

test('reentry at a different wrist position establishes a new baseline before moving',async()=>{
  const b=bench();await b.bind();await b.frame('ILoveYou','ILoveYou',[.32,.68]);
  for(let i=0;i<20;i++)await b.frame(null,null);
  for(let i=0;i<14;i++) {
    const packet=await b.frame('ILoveYou','ILoveYou',[.65,.35]);
    for(const side of sides)assert.deepEqual(packet.arms[side].delta,[0,0,0]);
    if(i===0)for(const side of sides)assertHold(packet,side);
  }
  const resumed=await b.frame('ILoveYou','ILoveYou',[.67,.33]);
  assert.ok(resumed.arms.left.delta[1]>0 && resumed.arms.right.delta[1]<0);
  assert.equal(b.scope.token,'existing-session');
  assert.deepEqual(b.pauses,[]);
  assert.ok(b.requests.every(r=>r.op==='control'));
});

test('one hand can resume while the other continues holding',async()=>{
  const b=bench();await b.bind();await b.frame(null,null);
  for(let i=0;i<14;i++)await b.frame('ILoveYou',null,[.6,.7]);
  const packet=await b.frame('ILoveYou',null,[.62,.7]);
  assert.ok(packet.arms.left.delta[1]>0);assertHold(packet,'right');
  assert.deepEqual(b.pauses,[]);
});

test('invalid detections hold both arms without revoking the session',async()=>{
  const b=bench();await b.bind();
  const packet=await b.frame('ILoveYou','ILoveYou',[.02,.98]);
  for(const side of sides)assertHold(packet,side);
  assert.equal(b.scope.token,'existing-session');
});

test('stale frames, old epochs, a busy request and absent camera frames do not renew control',async()=>{
  const b=bench();await b.bind();const count=b.requests.length;
  await b.frame(null,null,undefined,{capturedEpochMs:0});
  await b.frame(null,null,undefined,{control_epoch:b.scope.epoch-1});
  b.scope.sending=true;await b.frame(null,null);b.scope.sending=false;
  b.elapse(10000);
  assert.equal(b.requests.length,count);
  b.scope.token=null;await b.frame(null,null);
  assert.equal(b.requests.length,count);
});

test('a failed HOLD request still invokes the existing pause protection',async()=>{
  const b=bench();await b.bind();
  b.scope.api=async()=>{throw Error('connection lost');};
  await b.frame(null,null);
  assert.deepEqual(b.pauses,['connection lost']);
  assert.equal(b.scope.token,null);assert.equal(b.scope.sending,false);
});
