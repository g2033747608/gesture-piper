import {configureControls,TRANSPORT} from '../web/control-config.js';
import {readFileSync as readConfigFile} from 'node:fs';
const unifiedConfig=JSON.parse(readConfigFile(new URL('../config/control.json',import.meta.url),'utf8'));
configureControls(unifiedConfig.gesture,unifiedConfig.transport);
import test from 'node:test';
import assert from 'node:assert/strict';
import {existsSync,readFileSync} from 'node:fs';
import {SingleInteractionState} from '../web/single-interaction-state.js';
const reference=new URL('../../paperA/collection/push_t/web/single-interaction-state.js',import.meta.url);
const getJson=url=>JSON.parse(readFileSync(url,'utf8'));
// Compare the recorded PaperA fixture at its original gain and cap; site
// tuning must not change this historical behavior comparison.
const parameters={...unifiedConfig.gesture,motion_gain:.6,speed_scale_default:.7,max_step_m:.004};
function trace(Engine,settings){
  const engine=new Engine(settings), rows=[];let t=8000;
  for(const [n,g,du] of [[54,'Open_Palm',0],[12,'ILoveYou',.003],[12,'Closed_Fist',.002],[11,'None',.01],
                          [12,'Open_Palm',-.004],[6,null,0],[14,'ILoveYou',-.003]]){
    for(let i=0;i<n;i++){
      t+=50;
      const h={valid:true,raw_label:'right',identity_score:.99,gesture_score:.99,gesture:g,
        image_landmarks_21:Array.from({length:21},()=>[.5+i*du,.5+i*du,0])};
      const v=engine.update({measurement_id:String(t),capture_epoch_ms:t,accepted_recognition:true,hands:g?[h]:[]},t+5);
      rows.push([v.mode,v.delta,v.reason,v.canSendControl,v.calibrated]);
    }
  }
  return rows;
}
test('binding, mode transitions, Unknown and hand loss retain the Paper A mapping',async()=>{
  const rows=trace(SingleInteractionState,parameters);
  assert.deepEqual(new Set(rows.map(r=>r[0])),new Set(['HOLD','XY_HOLD','Z_OPEN','Z_CLOSE']));
  assert.ok(rows.slice(0,54).every(r=>!r[3] && r[1].every(x=>x===0)));
  assert.ok(rows.some(([m,d])=>m==='XY_HOLD' && d[0]<0 && d[1]>0 && d[2]===0));
  assert.ok(rows.some(([m,d])=>m==='Z_OPEN' && d[2]>0));
  assert.ok(rows.some(([m,d])=>m==='Z_CLOSE' && d[2]<0));
  assert.ok(rows.filter(r=>r[2]==='gesture_motion_baseline').every(r=>r[1].every(x=>x===0)));
  const saved=getJson(new URL('./fixtures/papera_gesture_cases.json',import.meta.url));
  assert.deepEqual(rows,saved.expected,'must match the captured PaperA behavior without a sibling checkout');
  if(existsSync(reference)){
    const config=getJson(new URL('../../paperA/config/collection.json',import.meta.url));
    const scene=getJson(new URL('../../paperA/tasks/pick_place_variation/scene.json',import.meta.url));
    const original={...config.gesture_control,...scene.gesture_control};
    for(const key of ['mode_confirm_ms','open_score_min','close_score_min','motion_score_min'])assert.equal(parameters[key],original[key]);
    assert.deepEqual(rows,trace((await import(reference)).SingleInteractionState,original));
  }
});
