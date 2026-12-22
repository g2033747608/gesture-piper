import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import vm from 'node:vm';
import {configureControls} from '../web/control-config.js';
import {DualHands, sides} from '../web/dual-input.js';

const config = JSON.parse(readFileSync(new URL('../config/control.json', import.meta.url)));
configureControls(config.gesture, config.transport);
const source = readFileSync(new URL('../web/dual-app.js', import.meta.url), 'utf8');
const buttons = source.slice(source.indexOf('function refreshButtons()'), source.indexOf('function resetLocal()'));
assert.ok(buttons.includes('function refreshButtons()'));

function bench() {
  const hands = new DualHands({left:'left', right:'right'});
  let time = 10000, latest;
  const elements = {};
  const scope = {
    sides, hands, activeEpisode:null, ready:true, calibrated:true, token:null, owningHome:false,
    working:false, stopping:false,
    status:{phase:"idle",active:false, home:null, task_ready:true, mode:'live', stopping:false,
      arms:{left:{teleop_ready:true,arm_healthy:true},right:{teleop_ready:true,arm_healthy:true}}},
    config:{gesture:config.gesture},
    $:id => elements[id] ??= {}, Date:{now:() => time+2},
  };
  vm.createContext(scope);
  vm.runInContext(buttons, scope);
  function frame(left, right) {
    time += 50;
    const hand = (side, gesture) => gesture && ({gesture,raw_label:side,identity_score:.99,
      gesture_score:.99,valid:true,image_landmarks_21:Array.from({length:21},()=>[side==='left'?.3:.7,.5,0])});
    latest = hands.update({capture_epoch_ms:time,accepted_recognition:true,measurement_id:String(time),
      hands:[hand('left',left),hand('right',right)].filter(Boolean)},time+2,.8);
    scope.latest = latest;
    scope.refreshButtons();
    return latest;
  }
  function bind() {for(let i=0;i<50;i++) frame('Open_Palm','Open_Palm');}
  return {scope,elements,frame,bind,hands,age:ms=>{time+=ms;scope.refreshButtons();}};
}

test('both hands must first finish binding',()=>{
  const b=bench();
  b.frame('Open_Palm','Open_Palm');
  assert.equal(b.elements.arm.disabled,true);
  for(let i=0;i<50;i++) b.frame('Open_Palm',null);
  assert.equal(b.elements.arm.disabled,true);
  b.bind();
  assert.equal(b.elements.arm.disabled,false);
});

for(const missing of sides) test('can enable after '+missing+' leaves; missing arm remains HOLD',()=>{
  const b=bench(); b.bind();
  let latest;
  for(let i=0;i<12;i++) latest=b.frame(missing==='left'?null:'ILoveYou',missing==='right'?null:'ILoveYou');
  assert.equal(b.elements.arm.disabled,false);
  assert.equal(latest[missing].calibrated,true);
  assert.equal(latest[missing].canSendControl,false);
  assert.equal(latest[missing].mode,'HOLD');
  assert.deepEqual(latest[missing].delta,[0,0,0]);
});

test('absent hands do not erase binding or produce motion; stale frames still block enabling',()=>{
  const b=bench(); b.bind();
  const latest=b.frame(null,null);
  assert.equal(b.elements.arm.disabled,false);
  for(const side of sides) {
    assert.equal(latest[side].calibrated,true);
    assert.equal(latest[side].canSendControl,false);
    assert.equal(latest[side].mode,'HOLD');
  }
  b.age(config.gesture.maximum_age_ms+1);
  assert.equal(b.elements.arm.disabled,true);
});

test('device readiness, active/home state, operations and camera calibration still gate enabling',()=>{
  const cases = [s=>s.calibrated=false,s=>s.status.task_ready=false,
    s=>s.status.arms.left.teleop_ready=false,s=>s.status.arms.right.teleop_ready=false,
    s=>s.status.active=true,s=>s.token='active',s=>s.status.home='left',
    s=>s.owningHome=true,s=>s.working=true,s=>s.stopping=true];
  for(const change of cases) {
    const b=bench();b.bind();b.frame(null,'Open_Palm');
    change(b.scope);b.scope.refreshButtons();
    assert.equal(b.elements.arm.disabled,true);
  }
});
