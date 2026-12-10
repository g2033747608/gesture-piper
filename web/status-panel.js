export function canReturnHome(st,locked=false){
  return !locked&&st.mode==='live'&&!st.armed&&st.phase==='idle'&&
    st.runtime?.feedback_fresh===true&&!['connecting','checking','enabling','position_mode','initializing','settling','offline'].includes(st.runtime.phase);
}
export function startupPresentation(runtime){
  if(!runtime)return {text:'等待启动状态',ready:false};
  if(runtime.feedback_fresh===false)return {text:(runtime.label||runtime.phase)+
    (runtime.detail?' · '+runtime.detail:'')+' · 反馈缺失或过期，当前电机状态未知',ready:false};
  const p=runtime.progress;
  return {text:(runtime.label||runtime.phase)+(p?' · '+p.step+'/'+p.total:'')+
    (runtime.detail?' · '+runtime.detail:'')+
    ' · 电机'+(runtime.motor_enabled?'已使能':'未使能')+
    ' · 控制模式'+(runtime.control_mode_ready?'就绪':'未就绪'),ready:runtime.teleop_ready===true};
}
export function gripperPresentation(device,enabled) {
  if(!enabled)return '夹爪固定';
  if(device?.gripper_enabled===false)return '夹爪等待使能';
  return ({idle:'待握拳夹紧',closing:'原地夹紧中',opening:'原地张开中',open:'夹爪已张开，可张掌升降',
    contact_hold:'检测到接触，保持夹持，请观察确认',empty_limit:'已到闭合下限，未确认夹到木块',
    paused:'夹爪已停止'})[device?.gripper_control_state]||'夹爪就绪';
}
