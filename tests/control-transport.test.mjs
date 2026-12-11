import {requestApi,transitBudget} from '../web/transport.js';
import {startupPresentation,canReturnHome,gripperPresentation} from '../web/status-panel.js';
import {configureControls,TRANSPORT} from '../web/control-config.js';
import {readFileSync as readConfigFile} from 'node:fs';
const unifiedConfig=JSON.parse(readConfigFile(new URL('../config/control.json',import.meta.url),'utf8'));
configureControls(unifiedConfig.gesture,unifiedConfig.transport);
import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import vm from 'node:vm';
import {SingleInteractionState} from '../web/single-interaction-state.js';
import {WristJournalFilter,recordedMeasurement,recordedControl} from '../web/demonstration-fields.js';
import {isXyGesture,isUncertainGesture,handGestureText} from '../web/gesture-modes.js';

const source=(await readFile(new URL('../web/app.js',import.meta.url),'utf8')).replace(/^import .*;\r?\n/gm,'');
const settle=()=>new Promise(resolve=>setImmediate(resolve));
function harness(){
  let clock=1000,number=0;
  const nodes=new Map(),requests=[],logs=[],events=new Map(),timers=[];
  const node=id=>{if(!nodes.has(id))nodes.set(id,{value:id==='motion-speed'?'.3':'',length:0,replaceChildren(){}});return nodes.get(id);};
  const context=vm.createContext({document:{getElementById:node,addEventListener:(n,f)=>events.set(n,f)},
    configureControls,TRANSPORT,requestApi,transitBudget,startupPresentation,canReturnHome,gripperPresentation,sessionStorage:{},crypto:{randomUUID:()=> 'offline'},performance:{now:()=>clock},Date:class extends Date {static now(){return clock;}},
    AbortSignal,structuredClone,SingleInteractionState,WristJournalFilter,recordedMeasurement,recordedControl,handMeasurement:r=>structuredClone(r),
    isXyGesture,isUncertainGesture,handGestureText,
    fetch:()=>new Promise(()=>{}),setInterval(){},setTimeout(fn,delay){timers.push({run:fn,due:clock+delay});},requestAnimationFrame(){},
    record:(kind,row)=>logs.push({kind,...row}),
    send:(path,data)=>path==='control'?new Promise(resolve=>requests.push({data,resolve})):Promise.resolve({ok:true,lease:'rearmed'})});
  vm.runInContext(source,context);
  vm.runInContext(`api=send;poll=async()=>{};lease='offline';offset=20;owned=true;ready=true;
    st={session:'offline',mode:'mock',phase:'idle',cameras:{},max_feedback_age_s:.15,max_command_age_s:.15};
    handJournal={add:record};engine.boundLabel='right';engine.palmBindingGuard=false;
    engine.recoverySince=0;engine.recoveryCount=10;engine.candidate='XY_HOLD';engine.candidateSince=0;
    engine.mode='XY_HOLD';engine.anchor=[.5,.5];engine.lastWrist=[.5,.5];engine.lastCapture=950;engine.lastId='previous';`,context);
  function frame(u,gesture='ILoveYou',recognitionDelay=0,shape){
    const captured=clock-recognitionDelay;
    number++;context.input={frameId:number,control_epoch:vm.runInContext('epoch',context),capturedAt:captured,capturedEpochMs:captured,
      result:{measurement_id:String(number),capture_epoch_ms:captured,accepted_recognition:true,hands:gesture?[{
        valid:true,raw_label:'right',identity_score:.99,gesture,gesture_score:.99,...(shape===undefined?{}:{shape}),
        image_landmarks_21:Array.from({length:21},()=>[u,.5,0])}]:[]}};
    vm.runInContext('onMeasurement(input)',context);
  }
  return {context,requests,logs,events,frame,time:t=>{
    clock=t;
    for(const timer of timers.splice(0))if(timer.due<=t)timer.run();else timers.push(timer);
  }};
}

test('server configured input deadline replaces the old fixed 150 ms ceiling',async()=>{
  const h=harness();
  vm.runInContext('st.max_command_age_s=.4;engine.parameters.maximum_age_ms=400;engine.lastCapture=700;',h.context);
  h.frame(.51,'ILoveYou',180);
  assert.equal(h.requests.length,1);
  assert.ok(h.requests[0].data.delta.some(x=>x!==0));
  assert.equal(h.requests[0].data.capture_s,20.82);
  h.requests[0].resolve({ok:true});await settle();
});

test('a nonzero wrist increment survives a busy request followed by a stationary frame',async()=>{
  const h=harness();h.frame(.5);assert.equal(h.requests.length,1);
  h.time(1030);h.frame(.51);h.time(1060);h.frame(.51);
  assert.equal(h.requests.length,1);
  h.time(1070);h.requests[0].resolve({ok:true});await settle();
  assert.equal(h.requests.length,2);
  assert.ok(h.requests[1].data.delta[1]>0);
  assert.equal(h.requests[1].data.capture_s,21.03,'old increment must retain its own capture age');
  h.requests[1].resolve({ok:true});await settle();
  assert.equal(h.requests.length,2,'no accumulated tail may replay');
});

test('Esc discards pending movement before the in-flight reply',async()=>{
  const h=harness();h.frame(.5);h.time(1030);h.frame(.51);
  await vm.runInContext("action('pause')",h.context);
  h.requests[0].resolve({ok:true});await settle();
  assert.equal(h.requests.length,1);assert.equal(vm.runInContext('lease',h.context),null);
});

test('hand loss invalidates pending motion even if a movement reply arrives later',async()=>{
  const h=harness();h.frame(.5);h.time(1030);h.frame(.51);h.time(1060);h.frame(.51,null);
  h.requests[0].resolve({ok:true});await settle();
  assert.ok(h.requests.slice(1).every(r=>r.data.mode==='HOLD'&&r.data.delta.every(v=>v===0)));
});

test('one doubtful XY gesture sends no goal and reacquires without accumulated displacement',async()=>{
  const h=harness();h.frame(.51);h.requests[0].resolve({ok:true});await settle();
  h.time(1040);h.frame(.52,'None');
  assert.equal(h.requests.length,1);
  assert.ok(h.logs.some(r=>r.control?.reason==='gesture_dropout_pending'));
  h.time(1080);h.frame(.54);
  assert.equal(h.requests.length,2);
  assert.equal(h.requests[1].data.mode,'XY_HOLD');
  assert.ok(h.requests[1].data.delta.every(v=>v===0));
  h.requests[1].resolve({ok:true});await settle();h.time(1120);
  assert.equal(h.requests.length,2);
});

test('with geometric shapes an Unknown shape defers XY but rock goes straight to a neutral HOLD',async()=>{
  const h=harness();h.frame(.51,'ILoveYou',0,'ILoveYou');h.requests[0].resolve({ok:true});await settle();
  // MediaPipe still says ILoveYou; the shape is what decides.
  h.time(1040);h.frame(.52,'ILoveYou',0,'Unknown');
  assert.equal(h.requests.length,1);
  assert.ok(h.logs.some(r=>r.control?.reason==='gesture_dropout_pending'));
  const rock=harness();rock.frame(.51,'ILoveYou',0,'ILoveYou');rock.requests[0].resolve({ok:true});await settle();
  rock.time(1040);rock.frame(.52,'ILoveYou',0,'rock');
  assert.equal(rock.requests.length,2);
  assert.equal(rock.requests[1].data.mode,'HOLD');
  assert.ok(rock.requests[1].data.delta.every(v=>v===0));
  assert.ok(rock.logs.some(r=>r.control?.reason==='rock_candidate'));
});

test('a doubtful XY gesture becomes HOLD by its deadline or immediately on actual hand loss',async()=>{
  for(const missing of [false,true]){
    const h=harness();h.frame(.51);h.requests[0].resolve({ok:true});await settle();
    h.time(1040);h.frame(.52,'None');
    if(missing){h.time(1070);h.frame(.52,null);}else h.time(1111);
    assert.equal(h.requests.length,2);
    assert.equal(h.requests[1].data.mode,'HOLD');
    assert.ok(h.requests[1].data.delta.every(v=>v===0));
    assert.ok(h.requests[1].data.capture_s<=21.07);
  }
});

test('expired increments are never rejuvenated by a newer zero frame',async()=>{
  const h=harness();h.frame(.5);h.time(1030);h.frame(.51);h.time(1210);h.frame(.51);
  h.requests[0].resolve({ok:true});await settle();
  assert.ok(h.requests.slice(1).every(r=>r.data.delta.every(v=>v===0)));
});

test('failed control response clears pending movement',async()=>{
  const h=harness();h.frame(.5);h.time(1030);h.frame(.51);
  h.requests[0].resolve({ok:false,reason:'input_timeout'});await settle();
  assert.equal(h.requests.length,1);assert.equal(vm.runInContext('lease',h.context),null);
});

test('merged input retains provenance and logs measured send/ack intervals',async()=>{
  const h=harness();h.frame(.5);h.time(1030);h.frame(.51);h.time(1060);h.frame(.52);
  h.time(1070);h.requests[0].resolve({ok:true,timing:{http_received_s:21.02}});await settle();
  assert.equal(h.requests.length,2);
  const cmd=h.requests[1].data;
  assert.deepEqual(Array.from(cmd.transport.measurement_ids),['2','3']);
  assert.ok(Math.hypot(...cmd.delta)<=unifiedConfig.gesture.max_step_m);
  h.time(1090);h.requests[1].resolve({ok:true});await settle();
  const ack=h.logs.find(r=>r.event==='control_ack'&&r.measurement_id==='2');
  assert.equal(ack.roundtrip_ms,20);assert.equal(ack.send_browser_ms,1070);assert.equal(ack.reply_browser_ms,1090);
});

test('a pending HOLD cannot be overwritten by fast recovery before it is sent',async()=>{
  const h=harness();h.frame(.5);h.time(1030);h.frame(.51,null);
  vm.runInContext("engine.recoverySince=0;engine.recoveryCount=10;engine.candidate='XY_HOLD';engine.candidateSince=0;engine.mode='XY_HOLD';engine.anchor=[.5,.5];",h.context);
  h.time(1060);h.frame(.52);h.requests[0].resolve({ok:true});await settle();
  assert.equal(h.requests.length,2);assert.equal(h.requests[1].data.mode,'HOLD');
  assert.ok(h.requests[1].data.delta.every(v=>v===0));
  assert.ok(h.logs.some(r=>r.event==='control_dropped'&&r.reason==='hold_pending'));
});

test('a new epoch cannot drain an old pending increment',async()=>{
  const h=harness();h.frame(.5);h.time(1030);h.frame(.51);
  vm.runInContext("epoch++;lease='new-session'",h.context);
  h.requests[0].resolve({ok:false,reason:'old request rejected'});await settle();
  assert.equal(h.requests.length,1);assert.equal(vm.runInContext('lease',h.context),'new-session');
});

test('multiple queued wrist steps are capped to the existing per-input limit',async()=>{
  const h=harness();h.frame(.5);
  for(const [t,u] of [[1030,.53],[1060,.56],[1090,.59]]){h.time(t);h.frame(u);}
  h.time(1100);h.requests[0].resolve({ok:true});await settle();
  assert.equal(h.requests.length,2);assert.equal(h.requests[1].data.transport.measurement_ids.length,3);
  assert.ok(Math.abs(Math.hypot(...h.requests[1].data.delta)-unifiedConfig.gesture.max_step_m)<1e-12);
  assert.equal(h.requests[1].data.capture_s,21.03);
});

test('recorded 143.9ms queued frame does not expire the whole fresh batch in transit',async()=>{
  const h=harness();h.frame(.5,'ILoveYou',45);
  h.time(1008.2);h.frame(.51,'ILoveYou',45.9);
  h.time(1057);h.frame(.52,'ILoveYou',45);
  h.time(1103);h.frame(.53,'ILoveYou',45);
  h.time(1106.2);
  h.requests[0].resolve({ok:true,timing:{input_age_at_service_ms:103.45}});await settle();
  assert.equal(h.requests.length,2);
  const cmd=h.requests[1].data;
  const ageAtSend=1106.2-cmd.transport.oldest_capture_browser_ms;
  assert.ok(ageAtSend+30.331689<150,'recorded delivery delay must fit the unchanged 150ms deadline');
  assert.equal(cmd.measurement_id,'4');
  assert.ok(h.logs.some(r=>r.event==='control_dropped'&&r.reason==='insufficient_transit_budget'));
});

test('unusable measured delay blocks fresh movement without extending its deadline',async()=>{
  const h=harness();h.frame(.5,'ILoveYou',45);
  h.time(1180);h.requests[0].resolve({ok:true,timing:{input_age_at_service_ms:205}});await settle();
  h.time(1200);h.frame(.51,'ILoveYou',45);
  assert.equal(h.requests.length,1);
  const drop=h.logs.find(r=>r.reason==='insufficient_transit_budget');
  assert.equal(drop.arrival_deadline_ms,150);assert.equal(drop.reserved_transit_ms,170);
  assert.equal(vm.runInContext('pendingControls.length',h.context),0);
});

test('clock-bound uncertainty is included before sending a buffered frame',async()=>{
  const h=harness();h.frame(.5);h.time(1030);h.frame(.51);h.time(1100);
  vm.runInContext('sync={rtt_ms:100}',h.context);
  h.requests[0].resolve({ok:true});await settle();
  assert.equal(h.requests.length,1);
  assert.ok(h.logs.some(r=>r.reason==='insufficient_transit_budget'&&r.reserved_transit_ms===100));
});

test('recorded delay peak cannot starve fresh input after explicit re-arm',async()=>{
  const h=harness();h.frame(.5,'ILoveYou',43.9);
  h.time(1115.5);h.requests[0].resolve({ok:true,timing:{input_age_at_service_ms:156.979955}});await settle();
  vm.runInContext("revokeControl('server_disarmed');st.armed=false;",h.context);
  h.time(1200);await vm.runInContext("action('arm')",h.context);
  h.time(1250);h.frame(.51,'ILoveYou',45.6);
  assert.equal(h.requests.length,2,'fresh recovery HOLD must reach server after re-arm');
  assert.equal(h.requests[1].data.mode,'HOLD');
  assert.ok(h.requests[1].data.delta.every(v=>v===0));
  assert.equal(h.requests[1].data.transport.arrival_deadline_ms,150);
});

test('old transit peaks expire by time even when no new request can be admitted',async()=>{
  const h=harness();h.frame(.5,'ILoveYou',43.9);
  h.time(1115.5);h.requests[0].resolve({ok:true,timing:{input_age_at_service_ms:156.979955}});await settle();
  h.time(1200);h.frame(.51,'ILoveYou',45.6);
  assert.equal(h.requests.length,1,'recent delay evidence still blocks doubtful input');
  h.time(2200);h.frame(.52,'ILoveYou',45.6);
  assert.equal(h.requests.length,2,'an old peak cannot permanently block all requests');
  assert.deepEqual(Array.from(h.requests[1].data.transport.measurement_ids),['3']);
  assert.equal(h.requests[1].data.capture_s,(2200-45.6)/1000+20,'never rejuvenate rejected input');
});

test('a late acknowledgement cannot poison transit estimates after lease revocation',async()=>{
  const h=harness();h.frame(.5,'ILoveYou',43.9);
  await vm.runInContext("action('pause')",h.context);
  h.time(1200);h.requests[0].resolve({ok:true,timing:{input_age_at_service_ms:250}});await settle();
  assert.equal(vm.runInContext('transitAgeSamples.length',h.context),0);
  assert.equal(h.requests.length,1);
  assert.equal(vm.runInContext('lease',h.context),null);
});

test('budget expiry cannot resurrect a stale frame or revoke the server deadline',async()=>{
  const h=harness();h.frame(.5,'ILoveYou',43.9);
  h.time(1115.5);h.requests[0].resolve({ok:true,timing:{input_age_at_service_ms:156.979955}});await settle();
  h.time(2200);h.frame(.51,'ILoveYou',200);
  assert.equal(h.requests.length,1);
  assert.ok(h.logs.some(r=>r.event==='control_dropped'&&r.reason==='expired_or_revoked'));
});
