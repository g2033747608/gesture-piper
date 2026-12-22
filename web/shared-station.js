const select = document.getElementById('station-mode');
const notice = document.getElementById('notice');
async function boot() {
  const res = await fetch('/shared/info', {cache:'no-store'});
  let topology;
  if (res.ok && res.headers.get('content-type')?.includes('application/json')) {
    const state = await res.json();
    if (state.switching) {setTimeout(()=>boot().catch(e=>notice.textContent=e.message),350);return;}

    topology = state.selected;
    if (state.calibration) document.getElementById('notice').textContent='双臂只读 · '+state.calibration;
    document.getElementById('station-mode-field').hidden = false;
    select.value = topology;
    select.onchange = async () => {
      select.disabled=true;
      try {
        const reply=await fetch('/shared/select',{method:'POST',
          headers:{'Content-Type':'application/json','X-Station-Token':state.token},
          body:JSON.stringify({selected:select.value, generation:state.generation})});
        const result=await reply.json();
        if(!reply.ok) throw Error(result.error);
        location.reload();
      } catch(error) {select.value=topology;select.disabled=false;notice.textContent=error.message;}
    };
    setInterval(async()=>{
      try {const r=await fetch('/shared/info',{cache:'no-store'});
        if(r.ok) {const current=await r.json();if(!current.switching && current.generation!==state.generation) location.reload();}
      } catch { /* The control client reports connection failures. */ }
    },2000);
    if(state.error) {notice.textContent=state.error;return;}
  } else {
    const response=await fetch('/api/status',{cache:'no-store'});
    if(!response.ok) throw Error('工作站状态读取失败');
    topology=(await response.json()).arms?'dual':'single';
  }
  if (topology==='dual') await import('./dual-app.js?v=20261222-single-sync');
  else await import('./app.js?v=20261216-daily-demos');
}
boot().catch(error=>{notice.textContent=error.message;});
