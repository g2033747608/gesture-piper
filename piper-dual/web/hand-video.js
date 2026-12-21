import {TRANSPORT} from './control-config.js';
export class HandVideo {
  constructor(stream, upload) {
    const type=['video/webm;codecs=vp8','video/webm','video/mp4'].find(t=>MediaRecorder.isTypeSupported(t));
    if(!type)throw Error('浏览器缺少可用录像编码');
    this.ext=type.includes('mp4')?'mp4':'webm';
    this.rec=new MediaRecorder(stream,{mimeType:type,videoBitsPerSecond:TRANSPORT.hand_video_bps});
    this.upload=upload;this.index=0;this.pending=Promise.resolve();this.error=null;this.unwritten=0;
    this.done=new Promise(resolve=>{this.rec.onstop=resolve;});
    this.rec.onerror=e=>{this.error=String(e.error||'录像异常');};
    this.rec.ondataavailable=e=>{
      if(!e.data.size)return;
      const index=this.index++;
      if(this.error || this.unwritten>TRANSPORT.hand_video_pending_bytes){this.error=this.error||'人手视频上传积压';return;}
      this.unwritten+=e.data.size;
      this.pending=this.pending.then(async()=>{
        if(!this.error)await this.upload(index,this.ext,e.data);
      }).catch(err=>{this.error=err.message;}).finally(()=>{this.unwritten-=e.data.size;});
    };
  }
  start(){this.started=Date.now();this.rec.start(TRANSPORT.hand_video_chunk_ms);}
  stop(){if(this.rec.state!=='inactive'){this.stopped=Date.now();this.rec.stop();}}
  async finish(){
    this.stop();await this.done;await this.pending;
    return {mime:this.rec.mimeType,chunks:this.index,start_browser_ms:this.started,
      stop_browser_ms:this.stopped,error:this.error};
  }
}
