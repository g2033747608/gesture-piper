import {TRANSPORT} from './control-config.js';

export async function requestApi(path,data,blob,token,client,doFetch=fetch){
  const response=await doFetch('/api/'+path,{method:data===undefined?'GET':'POST',cache:'no-store',
    headers:{'X-Piper-Session':token||'','X-Piper-Client':client,...(blob?{}:{'Content-Type':'application/json'})},
    body:data===undefined?undefined:blob?data:JSON.stringify(data),
    signal:path==='save'?undefined:(TRANSPORT.request_timeout_ms?AbortSignal.timeout(blob?TRANSPORT.upload_timeout_ms:TRANSPORT.request_timeout_ms):undefined)});
  if(!response.ok){let msg;try{msg=(await response.json()).error;}catch{}throw Error(msg||response.statusText);}
  return response.json();
}

export function transitBudget(samples,sync,t){
  const recent=samples.filter(x=>t-x.at_ms>=0&&t-x.at_ms<=TRANSPORT.transit_window_ms);
  return {samples:recent,milliseconds:Math.max(TRANSPORT.transit_reserve_min_ms,
    Number.isFinite(sync?.rtt_ms)?sync.rtt_ms:0,...recent.map(x=>x.growth_ms+TRANSPORT.transit_slack_ms))};
}
