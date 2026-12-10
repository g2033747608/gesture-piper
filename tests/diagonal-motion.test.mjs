import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {configureControls} from '../web/control-config.js';
import {SingleInteractionState} from '../web/single-interaction-state.js';
const config=JSON.parse(readFileSync(new URL('../config/control.json',import.meta.url)));
configureControls(config.gesture,config.transport);

function ready(parameters={}) {
  const e=new SingleInteractionState({...config.gesture,motion_gain:1,speed_scale_default:.8,wrist_dead_zone:.002,...parameters});
  let t=8000;
  function move(u=.5,v=.5,gesture='ILoveYou') {
    t+=50;
    const hand={valid:true,raw_label:'right',identity_score:.99,gesture_score:.99,gesture,
      image_landmarks_21:Array.from({length:21},()=>[u,v,0])};
    return e.update({measurement_id:String(t),capture_epoch_ms:t,accepted_recognition:true,hands:[hand]},t+5);
  }
  for(let i=0;i<60;i++)move(.5,.5,'Open_Palm');
  for(let i=0;i<12;i++)move();
  assert.equal(move().mode,'XY_HOLD');
  return {move,e};
}
const near=(a,b)=>assert.ok(Math.abs(a-b)<1e-12,`${a} != ${b}`);

test('a shallow diagonal retains its smaller component and consumes both once',()=>{
  const {move}=ready();const r=move(.503,.501);
  near(r.delta[0],-.0008);near(r.delta[1],.0024);near(r.delta[2],0);
  assert.deepEqual(move(.503,.501).delta,[0,0,0]);
});
test('slow diagonal motion keeps direction instead of alternating axes',()=>{
  const {move}=ready();let positive=0;
  for(let n=1;n<=40;n++){
    const r=move(.5+n*.0005,.5+n*.0002);
    if(r.delta.some(Boolean)){positive++;near(-r.delta[0]/r.delta[1],.4);}
  }
  assert.ok(positive>=8);
});
test('XY gate rejects small vector noise and releases both components together',()=>{
  const {move}=ready();assert.deepEqual(move(.501,.501).delta,[0,0,0]);
  const r=move(.5015,.5015);near(r.delta[0],-.0012);near(r.delta[1],.0012);
});
test('vertical mode retains its original one-axis threshold',()=>{
  const {move}=ready();for(let n=0;n<12;n++)move(.5,.5,'Open_Palm');
  assert.deepEqual(move(.6,.501,'Open_Palm').delta,[0,0,0]);
  const r=move(.6,.503,'Open_Palm');near(r.delta[0],0);near(r.delta[1],0);near(r.delta[2],-.0024);
});

test('100ms smoothing reduces XY zigzag and stops or reverses on the next sample',()=>{
  const raw=ready().move, smooth=ready({xy_smoothing_ms:100}).move;
  let x=.5,y=.5,rawAngle=0,smoothAngle=0;
  let rawVariation=0,smoothVariation=0;
  for(let n=0;n<12;n++){
    x+=.004;y+=n%2?.002:.004;
    const a=raw(x,y).delta,b=smooth(x,y).delta;
    const angleA=Math.atan2(a[1],-a[0]),angleB=Math.atan2(b[1],-b[0]);
    if(n){rawVariation+=Math.abs(angleA-rawAngle);smoothVariation+=Math.abs(angleB-smoothAngle);}
    [rawAngle,smoothAngle]=[angleA,angleB];
    assert.ok(Math.hypot(...b)<=Math.hypot(...a)+1e-12);
    assert.equal(b[2],0);
  }
  assert.ok(smoothVariation<rawVariation*.6);
  assert.deepEqual(smooth(x,y).delta,[0,0,0]);
  assert.deepEqual(smooth(x+.004,y+.003).delta,raw(x+.004,y+.003).delta);
  assert.deepEqual(smooth(x,y).delta,raw(x,y).delta);
  assert.equal(smooth(x,y,'None').mode,'HOLD');
});
