'use strict';
// Optional, exact-frame 2D inset. Never paint an old observation on the live camera.
window.apexVision = function (canvas) {
  const ctx = canvas.getContext('2d');
  const sources = new Map(), frames = new Map();
  const names = new Map([[0,'Person'],[1,'Bicycle'],[2,'Car'],[3,'Motorcycle'],
    [5,'Bus'],[7,'Truck'],[9,'Traffic light'],[11,'Stop sign']]);
  let session=null, seq=null, last=0n, delivered=0n, timer=null;
  const validId=x=>Number.isInteger(x) && x>=0 && x<=0xffffffff;
  const stamp=x=>typeof x==='string' && /^[1-9][0-9]{0,19}$/.test(x) && BigInt(x)<(1n<<64n);
  const age=x=>Number.isInteger(x) && x>=0 && x<250000;
  function hide() {
    clearTimeout(timer);
    ctx.clearRect(0,0,canvas.width,canvas.height);
    canvas.hidden=true;
  }
  function clear() {
    hide();
    sources.clear();
    frames.clear();
    session=seq=null;
    delivered=last=0n;
  }
  function valid(t) {
    if (!t || !validId(t.id) || t.id===0 || !validId(t.class) || t.class>79 ||
        !Number.isFinite(t.score) || t.score<0 || t.score>1 || t.observation_age_us!==0 ||
        t.uncertainty!==null || !Array.isArray(t.xyxy) || t.xyxy.length!==4 ||
        !t.xyxy.every(v=>Number.isFinite(v) && v>=0 && v<=1)) return false;
    const [x,y,u,v]=t.xyxy;
    return x<u && y<v;
  }
  const revisions=new Set([
    'yolox-s-onnx:a39c8476d10c242298d6a8654cb29937a9cc3c062358f4d96367689df23d1796',
    'yolox-s-ncnn-fp16:35097869516ae7fdafe7ad79d4c19f28ca29053dd282a771b65646ccb160ece5',
    'yolox-s-rk3588-int8:fb8c1c8a7f97bf0d0feac8ec09ce1d49ac6461dd663fb39403294f943bc1877c'
  ]);
  const equals=(a,b)=>Array.isArray(a) && a.length===b.length && a.every((v,i)=>v===b[i]);
  function draw(result,ageUs,now) {
    if (!result || result.version!==1 || result.camera!=='road' || result.stream!=='qRoad' ||
        !revisions.has(result.model) || !equals(result.crop,[0,0,526,330]) ||
        !equals(result.resized,[640,402]) || !equals(result.pad,[0,119,0,119]) ||
        result.session!==session || !stamp(result.timestamp_eof_ns) || !age(ageUs) ||
        !Number.isInteger(result.processing_us) || result.processing_us<0 || result.processing_us>ageUs ||
        !Array.isArray(result.image) || result.image.length!==2 ||
        result.image[0]!==526 || result.image[1]!==330 ||
        !Array.isArray(result.tracks) || result.tracks.length>64 ||
        !result.tracks.every(valid) || new Set(result.tracks.map(t=>t.id)).size!==result.tracks.length) return;
    const frame=frames.get(result.timestamp_eof_ns);
    if (!frame || frame.meta.frame_id!==result.frame_id || frame.meta.encode_id!==result.encode_id ||
        BigInt(result.timestamp_eof_ns)<=delivered) return;
    const expires=Math.min(frame.deadline,now+250-ageUs/1000);
    if (expires<=performance.now()) return;
    delivered=BigInt(result.timestamp_eof_ns);
    hide();
    // A weak association may preserve a track ID internally. Draw only current
    // measurements in evaluated classes above the evaluation threshold.
    const shown=result.tracks.filter(t=>names.has(t.class) && t.score>=0.25)
      .sort((a,b)=>b.score-a.score || a.id-b.id);
    if (!shown.length) return;
    const w=canvas.width=526, h=canvas.height=330;
    ctx.drawImage(frame.image,0,0);
    ctx.font='bold 13px system-ui';
    ctx.textBaseline='top';
    ctx.lineWidth=2;
    const labels=[];
    ctx.strokeStyle='#75ebba';
    for (const track of shown) {
      const [l,t,r,b]=track.xyxy;
      const x=l*w,y=t*h;
      ctx.strokeRect(x,y,(r-l)*w,(b-t)*h);
      const text=names.get(track.class)+' '+track.id;
      const width=Math.ceil(ctx.measureText(text).width)+10;
      // Try each edge in turn. Never overlap a higher-scoring label or draw
      // outside the visible crop. A crowded object can retain only its box.
      const choices=[[x,y-19],[r*w-width,y-19],[x,b*h],[r*w-width,b*h],
                     [x,y],[r*w-width,y],[x,b*h-19],[r*w-width,b*h-19]];
      for (const [left,top] of choices) {
        const tx=Math.round(Math.min(w-width,Math.max(0,left))),ty=Math.round(top);
        if (ty<0 || ty+19>h || labels.some(label=>
            tx<label.x+label.width+2 && tx+width+2>label.x &&
            ty<label.y+21 && ty+21>label.y)) continue;
        labels.push({x:tx,y:ty,width,text});
        break;
      }
    }
    for (const label of labels) {
      ctx.fillStyle='#75ebba';
      ctx.fillRect(label.x,label.y,label.width,19);
      ctx.fillStyle='#071c19';
      ctx.fillText(label.text,label.x+5,label.y+2);
    }
    canvas.hidden=false;
    if(expires<=performance.now()){hide();return false;}
    timer=setTimeout(hide,Math.max(0,expires-performance.now()));
    return true;
  }
  function metadata(id,m) {
    const now=performance.now();
    if(m && m.kind==='observation'){
      if(m.version!==1 || m.camera!=='road' || m.stream!=='qRoad' || !session ||
         m.session!==session || !validId(id) || m.frame_id!==id || m.result?.frame_id!==id) return false;
      return draw(m.result,m.result_age_us,now);
    }
    if (!m || m.version!==1 || m.camera!=='road' || m.stream!=='qRoad' ||
        typeof m.session!=='string' || !/^[a-f0-9]{32}$/.test(m.session) ||
        m.frame_id!==id || !validId(id) || !validId(m.encode_id) ||
        !stamp(m.timestamp_eof_ns) || !age(m.age_us)) return clear();
    if (session!==m.session || seq===null || ((seq+1)>>>0)!==m.encode_id ||
        BigInt(m.timestamp_eof_ns)<=last) clear();
    session=m.session;
    seq=m.encode_id;
    last=BigInt(m.timestamp_eof_ns);
    sources.set(id,{meta:m,deadline:now+250-m.age_us/1000});
    if (sources.size>6) sources.delete(sources.keys().next().value);
    if (m.result) return draw(m.result,m.result_age_us,now);
  }
  function remember(frame) {
    const item=sources.get(frame.timestamp);
    sources.delete(frame.timestamp);
    if (!item || item.meta.session!==session || item.deadline<=performance.now() ||
        frame.displayWidth!==526 || frame.displayHeight!==330) return;
    let image;
    if (frames.size===6) {
      const oldest=frames.keys().next().value;
      image=frames.get(oldest).image;
      frames.delete(oldest);
    } else {
      image=document.createElement('canvas');
      image.width=526;
      image.height=330;
    }
    image.getContext('2d').drawImage(frame,0,0);
    frames.set(item.meta.timestamp_eof_ns,{...item,image});
  }
  clear();
  return {metadata,remember,clear};
};
