import test from 'node:test';
import assert from 'node:assert/strict';
import {recordedMeasurement,recordedControl,GESTURE_IDS,WristJournalFilter} from '../web/demonstration-fields.js';

test('gesture IDs are stable and unknown labels stay unknown without changing observations',()=>{
  const m={measurement_id:'m1',hands:[{gesture:'Open_Palm'},{gesture:'future_label'}]};
  const original=structuredClone(m),saved=recordedMeasurement(m);
  assert.equal(saved.hands[0].gesture_id,2);
  assert.equal(saved.hands[1].gesture_id,0);
  assert.deepEqual(m,original);
  assert.equal(new Set(Object.values(GESTURE_IDS)).size,Object.keys(GESTURE_IDS).length);
});
test('raw wrist, anchor displacement, and limited robot displacement remain distinct',()=>{
  const next={hand:{valid:true,raw_label:'left',image_landmarks_21:[[.6,.45,0]]},mode:'XY_HOLD',delta:[.004,.002,0],reason:'xy_motion',canSendControl:true};
  const engine={anchor:[.6,.45],boundLabel:'left',parameters:{frame_gap_ms:250}};
  const original=structuredClone({next,engine});
  const filter=new WristJournalFilter();
  filter.update([.5,.5],0,'1:left',250);
  const row=recordedControl(next,engine,[.5,.5],filter,{source_control_epoch:1,capture_browser_monotonic_ms:50});
  assert.deepEqual(row.delta,[.004,.002,0]);
  assert.ok(Math.abs(row.wrist_delta_from_anchor[0]-.1)<1e-10);
  assert.ok(Math.abs(row.wrist_delta_from_anchor[1]+.05)<1e-10);
  assert.ok(row.filtered_wrist[0]>.5&&row.filtered_wrist[0]<.6);
  assert.ok(row.filtered_wrist_delta[0]>0&&row.filtered_wrist_delta[0]<.1);
  assert.equal(filter.update([.7,.4],350,'1:left',250).filtered_wrist_delta,null);
  assert.equal(filter.update([.7,.4],400,'2:left',250).filtered_wrist_delta,null);
  assert.deepEqual({next,engine},original);
});
