import test from 'node:test';
import assert from 'node:assert/strict';
import {startupPresentation,canReturnHome} from '../web/status-panel.js';

test('enabled motors do not unlock teleop while initialization is incomplete',()=>{
  const view=startupPresentation({label:'移动到初态',motor_enabled:true,control_mode_ready:true,
    teleop_ready:false,progress:{step:3,total:27}});
  assert.equal(view.ready,false);assert.match(view.text,/3\/27/);assert.match(view.text,/电机已使能/);
});
test('failed startup displays the concrete reason instead of a generic disabled label',()=>{
  const view=startupPresentation({label:'启动未完成',detail:'第5关节与已验证初态不匹配',teleop_ready:false});
  assert.match(view.text,/第5关节/);assert.equal(view.ready,false);
});
test('missing startup state cannot unlock the control button',()=>{
  assert.equal(startupPresentation(null).ready,false);
});
test('stale startup feedback is unknown even if the last motor state was enabled',()=>{
  const view=startupPresentation({label:'就绪',motor_enabled:true,teleop_ready:true,feedback_fresh:false});
  assert.equal(view.ready,false);assert.match(view.text,/状态未知/);
});
test('return home is available when paused or startup failed, without hand binding',()=>{
  for(const phase of ['ready','paused','failed','limit_hold'])
    assert.equal(canReturnHome({mode:'live',armed:false,phase:'idle',runtime:{phase,feedback_fresh:true}}),true);
});
test('return home cannot overlap motion, recording, or a previous return',()=>{
  const s={mode:'live',armed:false,phase:'idle',runtime:{phase:'ready',feedback_fresh:true}};
  for(const change of [{armed:true},{phase:'recording'},{mode:'read-only'},
    {runtime:{phase:'initializing',feedback_fresh:true}},{runtime:{phase:'paused',feedback_fresh:false}}])
    assert.equal(canReturnHome({...s,...change}),false);
  assert.equal(canReturnHome(s,true),false);
});
