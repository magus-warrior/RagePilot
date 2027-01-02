'use strict';
// In-memory test consumer mirroring the 9-byte paired phone frame envelope.
window.report=(async()=>{
  const surface=document.querySelector('#inset'), live=document.querySelector('#live');
  const ctx=live.getContext('2d');
  const api=apexVision(surface);
  let frames=0, observations=0, labels=0, first=null, after_reconnect=0, last=0;
  let decoderError, buf=new Uint8Array(0);
  const decoder=new VideoDecoder({
    output(frame){
      try {
        ctx.drawImage(frame,0,0);
        api.remember(frame);
        frames++;
      } finally {frame.close();}
    },
    error(error){decoderError=error;}
  });
  decoder.configure({codec:'avc1.64001f',optimizeForLatency:true});
  const reader=(await fetch(location.pathname+'/stream',{cache:'no-store'})).body.getReader();
  try {
    while(true){
      const {value,done}=await reader.read();
      if(done) break;
      const combined=new Uint8Array(buf.length+value.length);
      combined.set(buf); combined.set(value,buf.length); buf=combined;
      while(buf.length>=9){
        const header=new DataView(buf.buffer,buf.byteOffset,9);
        const size=header.getUint32(0), id=header.getUint32(4), type=header.getUint8(8);
        if(!size || size>4194304 || (type===3 && size>25600)) throw Error("Unexpected length");
        if(buf.length<9+size)break;
        const data=buf.subarray(9,9+size);
        if(type===3){
          const meta=JSON.parse(new TextDecoder().decode(data));
          if(!first) first=meta.session;
          const painted=api.metadata(id,meta);
          if(painted && !surface.hidden){
            const r=meta.result;
            if(r.frame_id<=last || (meta.kind==='observation'?r.frame_id!==id:r.frame_id>=id || r.frame_id<id-5))throw Error("Invalid association");
            last=r.frame_id;
            observations++;
            requestAnimationFrame(()=>{
              if(!surface.hidden && last===r.frame_id)window.benchReport(r.frame_id);
            });
            if(meta.session!==first)after_reconnect++;
            // Detect actual paint on the exact source canvas, not just a received packet.
            const pixels=surface.getContext('2d').getImageData(0,0,526,330).data;
            let green=0;
            for(let pos=0;pos<pixels.length;pos+=4){
              if(pixels[pos]===117&&pixels[pos+1]===235&&pixels[pos+2]===186)green++;
            }
            if(green>100 && r.tracks.some(t=>t.class===5))labels++;
          }
        } else if(type<=1) {
          decoder.decode(new EncodedVideoChunk({type:type?'key':'delta',timestamp:id,data}));
        } else throw Error('Unknown test record');
        buf=buf.subarray(9+size);
      }
      if(decoderError)throw decoderError;
    }
    await decoder.flush();
    if(buf.byteLength)throw Error("Truncated frame");
    return {frames,observations,labels,after_reconnect,cleared:surface.hidden};
  } finally {
    api.clear();
    if(decoder.state!=='closed')decoder.close();
  }
})();
