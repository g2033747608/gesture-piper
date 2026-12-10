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
import {WristJournalFilter} from '../web/demonstration-fields.js';

// Exercise app.js event handlers with no browser camera or hardware connection.
const source=(await readFile(new URL('../web/app.js',import.meta.url),'utf8')).replace(/^import .*;\r?\n/gm,'');
function app(){
  const nodes=new Map(),events=new Map(),calls=[];
  const node=id=>{
    if(!nodes.has(id))nodes.set(id,{value:id==='motion-speed'?'0.3':'',length:0,replaceChildren(){}});
    return nodes.get(id);
  };
  const sandbox={document:{getElementById:node,addEventListener:(name,fn)=>events.set(name,fn)},
    configureControls,TRANSPORT,requestApi,transitBudget,startupPresentation,canReturnHome,gripperPresentation,sessionStorage:{},crypto:{randomUUID:()=> 'test-client'},performance,Date,AbortSignal,
    WristJournalFilter,setTimeout(){},setInterval(){},requestAnimationFrame(){},
    fetch:()=>new Promise(()=>{}),
    SingleInteractionState:class{
      constructor(){this.parameters={};this.boundLabel='right';}
      interrupt(){} resetMotion(){}
    },
    pauseApi:async name=>{calls.push(name);return {ok:true};}};
  const context=vm.createContext(sandbox);
  vm.runInContext(source,context);
  vm.runInContext("owned=true;ready=true;st={mode:'mock',phase:'idle',cameras:{},max_feedback_age_s:.15};api=pauseApi;poll=async()=>{};",context);
  return {context,events,calls,nodes};
}

test('home revokes gesture input and does not automatically rearm',async()=>{
  const a=app();vm.runInContext("lease='previous';",a.context);
  await vm.runInContext("action('home')",a.context);
  assert.deepEqual(a.calls,['home']);assert.equal(vm.runInContext('lease',a.context),null);
  assert.match(a.nodes.get('notice').textContent,/手动启用/);
});

test('transmission diagnostics retain rejection after later successful response',()=>{
  const a=app();
  vm.runInContext(`lastStatusAt=performance.now();st.config_source='config/control.json';st.config_revision='test-version';
    transportLog('control_ack',{ok:false,reason:'input_timeout',roundtrip_ms:81,server_timing:{input_age_at_service_ms:155}});
    transportLog('control_ack',{ok:true,sdk_sent:true,roundtrip_ms:12,server_timing:{input_age_at_service_ms:45}});`,a.context);
  assert.match(a.nodes.get('transport-history').textContent,/控制输入中断/);
  assert.match(a.nodes.get('transmission-metrics').textContent,/请求往返 12 ms/);
  assert.match(a.nodes.get('transmission-metrics').textContent,/服务端收到时输入年龄 45 ms/);
  assert.match(a.nodes.get('limits-source').textContent,/test-version/);
});

test('scheduled input acknowledgement is not presented as a sent robot command',()=>{
  const a=app();
  vm.runInContext(`lastStatusAt=performance.now();st={...st,
    result:{ok:true,sent:false,scheduled:true,target:{xyz_m:[.4,0,.2]}},
    command_output:{configured_hz:50,measured_hz:49.8,total_sent:100,skipped_ticks:0}};
    drawStatus();`,a.context);
  assert.match(a.nodes.get('dispatch').textContent,/目标已接收/);
  assert.match(a.nodes.get('target-position').textContent,/尚未下发/);
  assert.match(a.nodes.get('transmission-metrics').textContent,/设定 50 Hz · 最近实测 49.8 Hz/);
});

test('last actual dispatch is displayed separately from a newer input goal',()=>{
  const a=app();
  vm.runInContext(`st={...st,result:{ok:true,sent:false,scheduled:true,target:{xyz_m:[.4,0,.2]}},
    last_command:{ok:true,sent:true,target:{xyz_m:[.301,0,.2]}}};drawStatus();`,a.context);
  assert.match(a.nodes.get('target-position').textContent,/301.000/);
  assert.doesNotMatch(a.nodes.get('target-position').textContent,/400.000/);
});

test('stale enabled feedback is explicitly unknown and cannot unlock arm',()=>{
  const a=app();
  vm.runInContext(`lastStatusAt=performance.now()-2000;st={...st,server_s:10,
    feedback:{valid:true,enabled:true,fault:false,source_s:10,width_m:.0644,device:{firmware:'test'}}};drawStatus();`,a.context);
  assert.match(a.nodes.get('feedback').textContent,/当前使能未知/);
  assert.doesNotMatch(a.nodes.get('feedback').textContent,/驱动就绪/);
  assert.match(a.nodes.get('transmission-metrics').textContent,/已过期/);
  assert.equal(a.nodes.get('arm').disabled,true);
});

test('incomplete browser configuration fails before controls can use NaN thresholds',()=>{
  assert.throws(()=>configureControls({binding_ms:2000},unifiedConfig.transport),/不完整/);
  configureControls(unifiedConfig.gesture,unifiedConfig.transport);
});

test('Esc submits pause while a save/other action is pending',async()=>{
  const a=app();vm.runInContext('pendingOp=true;lease="old";',a.context);
  let prevented=false;
  a.events.get('keydown')({key:'Escape',repeat:false,preventDefault(){prevented=true;}});
  await new Promise(resolve=>setImmediate(resolve));
  assert.equal(prevented,true);
  assert.deepEqual(a.calls,['pause']);
  assert.equal(vm.runInContext('lease',a.context),null);
});

test('an arm reply arriving after stop never restores the browser lease',async()=>{
  const a=app();let finish;
  a.context.pauseApi=async name=>{
    a.calls.push(name);
    if(name==='arm')return new Promise(resolve=>{finish=resolve;});
    return {ok:true};
  };
  vm.runInContext('api=pauseApi',a.context);
  const arming=vm.runInContext("action('arm')",a.context);
  await vm.runInContext("action('pause')",a.context);
  finish({ok:true,lease:'must-not-use'});
  await arming;
  assert.deepEqual(a.calls,['arm','pause','pause']);
  assert.equal(vm.runInContext('lease',a.context),null);
});

test('feedback shows measured and requested positions separately at submillimetre resolution',()=>{
  const a=app();
  vm.runInContext(`st={...st,server_s:10,trial:true,trial_limits:{speed_mm_s:1,half_span_mm:2},
    feedback:{valid:true,enabled:true,fault:false,source_s:10,xyz_m:[.167123,.018546,.264965],width_m:.0986,device:{firmware:'test'}},
    result:{ok:true,sent:true,target:{xyz_m:[.168,.019,.265]}}};
    motionBaseline=[.167118,.018546,.264965];drawStatus();`,a.context);
  assert.match(a.nodes.get('actual-position').textContent,/X 167\.123/);
  assert.match(a.nodes.get('target-position').textContent,/X 168\.000/);
  assert.match(a.nodes.get('motion-displacement').textContent,/X 0\.005/);
  assert.match(a.nodes.get('gesture-help').textContent,/不会开合夹爪/);
  assert.match(a.nodes.get('trial-limits').textContent,/1 mm\/s/);
});

test('visible trial shows its different XY and Z bounds without overstating Z travel',()=>{
  const a=app();
  vm.runInContext(`st={...st,trial:true,trial_limits:{speed_mm_s:10,half_span_mm:10,axis_half_span_mm:[10,10,5],joint_speed_limit_rad_s:.3}};drawStatus();`,a.context);
  assert.match(a.nodes.get('trial-limits').textContent,/10 mm\/s/);
  assert.match(a.nodes.get('trial-limits').textContent,/X ±10 mm · Y ±10 mm · Z ±5 mm/);
  assert.match(a.nodes.get('trial-limits').textContent,/关节速度保护 0\.30 rad\/s/);
});

test('following limit and stale drop are distinguished from a rejected control',()=>{
  const a=app();
  vm.runInContext(`st={...st,control_policy:{target_lead_m:.002,speed_soft_mrad_s:300,speed_confirm_s:.05},
    result:{ok:true,sent:true,regulation:['tracking_limited']}};drawStatus();`,a.context);
  assert.match(a.nodes.get('dispatch').textContent,/等待机械臂跟随/);
  assert.doesNotMatch(a.nodes.get('dispatch').textContent,/拒绝/);
  assert.match(a.nodes.get('trial-limits').textContent,/目标领先软限 2 mm/);
  vm.runInContext(`st.result={ok:true,sent:false,dropped:true,reason:'input_expired_dropped'};drawStatus();`,a.context);
  assert.match(a.nodes.get('dispatch').textContent,/已丢弃旧帧/);
});

test('speed profile shows rate, per-command displacement and SDK ratio separately',()=>{
  const a=app();
  vm.runInContext(`st={...st,trial:true,trial_limits:{speed_mm_s:50,max_step_mm:1,sdk_speed_percent:5,
    axis_half_span_mm:[20,20,10],joint_speed_limit_rad_s:.6}};drawStatus();`,a.context);
  const text=a.nodes.get('trial-limits').textContent;
  assert.match(text,/50 mm\/s/);
  assert.match(text,/单条≤1 mm/);
  assert.match(text,/SDK 5%/);
  assert.match(text,/关节速度保护 0\.60 rad\/s/);
});

test('floor-only mode displays no initial-pose box and keeps floor and joint protection visible',()=>{
  const a=app();
  vm.runInContext(`st={...st,trial:true,trial_limits:{speed_mm_s:50,max_step_mm:1,sdk_speed_percent:5,
    workspace_mode:'table_floor_only',axis_half_span_mm:null,half_span_mm:null,
    minimum_flange_z_mm:251.359,joint_speed_limit_rad_s:.6},
    result:{ok:true,sent:true,regulation:['table_clearance_limited']}};drawStatus();`,a.context);
  const text=a.nodes.get('trial-limits').textContent;
  assert.match(text,/已取消初态XYZ小范围/);
  assert.match(text,/保留关节自身限位/);
  assert.match(text,/法兰Z下限 251.359 mm/);
  assert.doesNotMatch(text,/±|null|undefined/);
  assert.match(a.nodes.get('dispatch').textContent,/桌面净空下限，可向上移动/);
});


test('gripper UI distinguishes probable contact from an empty close',()=>{
  assert.match(gripperPresentation({gripper_control_state:'contact_hold'},true),/接触.*观察确认/);
  assert.doesNotMatch(gripperPresentation({gripper_control_state:'contact_hold'},true),/夹稳/);
  assert.match(gripperPresentation({gripper_control_state:'empty_limit'},true),/未确认夹到/);
  assert.match(gripperPresentation({gripper_enabled:false},true),/等待使能/);
});
