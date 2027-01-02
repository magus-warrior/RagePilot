'use strict';
// The stage is also the export surface. The video stays on its native range URL.
window.driveStage=function(canvas,metric) {
  const ctx=canvas.getContext('2d'), inset=document.createElement('canvas');
  const valid=Number.isFinite;
  let style, lastTime;
  const hud={
    metric,mode:window.roadHud?.mode, confidence:window.roadHud?.confidence,
    path:()=>style?.path || window.roadHud?.path() || 'rainbow',
    width:()=>style?.width || window.roadHud?.width() || .46
  };
  const model=window.roadRenderer(inset,hud,true), camera=window.roadRenderer(canvas,hud,true);

  // Trace times are relative to the drive. Scene times are frame offsets within a minute.
  function bracket(rows,t) {
    let lo=0,hi=rows.length;
    while (lo<hi) {
      const mid=(lo+hi)>>1;
      if (rows[mid][0]<=t) lo=mid+1;
      else hi=mid;
    }
    const a=rows[lo-1],b=rows[lo];
    const nearest=!b || (a && t-a[0]<=b[0]-t)?a:b;
    return [a,b,nearest && Math.abs(nearest[0]-t)<.23?nearest:null];
  }
  function sample(rows,t) {return bracket(rows,t)[2];}

  // Older logs kept only the near lane locations and a single curvature.
  // Draw that short arc only in the inset, never projected onto the camera.
  function estimate(data) {
    if (!data?.near?.every(valid) || !valid(data.curvature)) return data;
    const k=data.curvature, length=Math.min(36,.6/Math.max(.001,Math.abs(k)));
    const arc=y=>Array.from({length:13},(_,i)=>{
      const x=i*length/12;
      return [x,y+k*x*x/2,0];
    });
    return {...data,estimated:true,road:{path:arc(0),lines:data.near.map(arc)}};
  }
  function state(samples,offset,frames,t) {
    const row=sample(samples,offset+t), [a,b,match]=bracket(frames,t);
    if (!match) return estimate(row?.[5]) || {};
    let d=match[1];
    if (a && b && b[0]-a[0]<=.31 && a[1].recomputed===b[1].recomputed) {
      // Keep discrete indicators on the nearest frame.
      const smooth=model.blend(a[1],b[1],(t-a[0])/(b[0]-a[0]));
      d={...d,road:smooth.road};
      if (d.streets && smooth.streets) {
        // Smooth distances only for objects present on the nearest frame.
        const streets={...d.streets};
        for (const k of ['next','control','turn']) {
          if (streets[k] && streets[k][1]===smooth.streets[k]?.[1] && Math.abs(streets[k][0]-smooth.streets[k][0])<11) streets[k]=smooth.streets[k];
        }
        if (streets.crossings && streets.crossings.length===smooth.streets.crossings?.length) streets.crossings=smooth.streets.crossings;
        d.streets=streets;
      }
    }
    return d.recomputed?{...row?.[5],...d}:d;
  }

  function text(value,x,y,size,color='#ffffff',weight=700,align='left') {
    ctx.font=weight+' '+size+'px Inter, system-ui, sans-serif';
    ctx.fillStyle=color;
    ctx.textAlign=align;
    ctx.textBaseline='middle';
    ctx.fillText(value,x,y);
    return ctx.measureText(value).width;
  }
  function shade(x,y,w,h) {
    const g=ctx.createLinearGradient(0,y,0,y+h);
    g.addColorStop(0,'#030a16ef');
    g.addColorStop(1,'#030a1600');
    ctx.fillStyle=g;
    ctx.fillRect(x,y,w,h);
  }
  function brand() {
    // Same vector paths and prism stops as abrasax.svg. No external image
    // load or cross-origin dependency while capturing a clip.
    ctx.save();
    ctx.translate(26,26);
    const g=ctx.createLinearGradient(3,0,77,0);
    for (const [t,c] of [[0,'#aa81ff'],[.27,'#58eaff'],[.53,'#9fffc4'],[.76,'#ffd06f'],[1,'#ff679f']]) g.addColorStop(t,c);
    ctx.lineWidth=3.5;
    ctx.lineJoin='round';
    ctx.strokeStyle=g;
    ctx.stroke(new Path2D('M3 36 40 4 77 36H58L40 20 22 36Z'));
    ctx.fillStyle='#6de6ff';
    ctx.fill(new Path2D('m31 36 9-8 9 8-9 4Z'));
    const n=text('RAGE',94,24,34,'white',900);
    text('PILOT',96+n,24,34,'#dbecff',500);
    ctx.restore();
  }
  function telemetry(d,w,h) {
    const k=metric()?3.6:2.23694;
    if (valid(d.speed)) {
      text(Math.round(d.speed*k),w-28,56,66,'white',800,'right');
      text(metric()?'KM/H':'MPH',w-29,104,21,'#c2ddf8',700,'right');
    }
    if (d.cruise>0) text('MAX  '+Math.round(d.cruise*k),w-146,53,23,'#c2ddf8',700,'right');
    const apex=d.mode==='apex' && d.apex_active===true && d.lateral===true;
    const mode=hud.mode?.(d);
    if (apex) {
      ctx.fillStyle='#6ce8ff';
      ctx.fillRect(30,91,6,25);
      text('APEX',48,106,27,'#73efff',900);
      const detail=valid(d.apex_weight) && d.apex_weight<1?'Acquiring':d.apex_side?(d.apex_side==='left'?'Left line':'Right line'):'';
      if (detail) text(detail,132,106,20,'#d5edff',500);
    } else if (d.mode==='apex') {
      text('APEX',31,106,27,'#a9bbcd',900);
      text(d.steering_source==='model'?'Model steering':'Standby',117,106,20,'#c2d0de',500);
    } else if (mode?.[0]) text(mode[0].toUpperCase(),31,105,22,mode[2]);
    if (d.gap>0) {
      text('LEAD',30,h-37,19,'#afcbe6');
      text(Math.round(d.gap*(metric()?1:3.28084))+(metric()?' m':' ft'),100,h-39,29);
    }
  }
  function wheel(d) {
    if (!valid(d.angle)) return;
    ctx.save();
    ctx.translate(56,610);
    ctx.rotate(-d.angle*Math.PI/180);
    ctx.lineWidth=3;
    ctx.strokeStyle='#c8edff';
    ctx.beginPath();
    ctx.arc(0,0,22,0,Math.PI*2);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(0,0,6,0,Math.PI*2);
    ctx.stroke();
    ctx.stroke(new Path2D('M-21 -4H-5 M5 -4H21 M0 6V22 M0 -21V-15'));
    ctx.restore();
    text(d.angle.toFixed(1)+'°',97,612,30);
  }
  function draw(video,layout,d,t,overlay) {
    const stack=layout==='stack', split=layout==='split', pip=layout==='pip';
    const W=stack?720:1280,H=stack?1280:720;
    if (canvas.width!==W || canvas.height!==H) {canvas.width=W;canvas.height=H;}
    const w=split?700:W,h=stack?640:H;
    const dt=t-lastTime;
    lastTime=t;
    style=d.style;
    const scale=Math.max(w/video.videoWidth,h/video.videoHeight);
    const vw=video.videoWidth*scale,vh=video.videoHeight*scale;
    ctx.fillStyle='#070f1f';
    ctx.fillRect(0,0,W,H);
    ctx.save();
    ctx.beginPath();
    ctx.rect(0,0,w,h);
    ctx.clip();
    ctx.translate((w-vw)/2,(h-vh)/2);
    ctx.drawImage(video,0,0,vw,vh);
    const projected=d.road?.pose?.length===4 && (layout==='cockpit' || (layout!=='camera' && overlay));
    if (projected) camera.overlay(d,vw,vh);
    ctx.restore();
    shade(0,0,w,180);
    brand();
    if (layout==='camera') return;
    if (layout==='cockpit') {
      shade(0,h,w,-210);
      wheel(d);
    } else if (d.gap>0) shade(0,h,w,-97);
    telemetry(d,w,h);
    const source=d.estimated?'Estimated 3D':d.recomputed?'Reprocessed · '+d.recomputed.replace(/^toad-/,'').toUpperCase():'Recorded 3D';
    if (split || stack || pip) {
      const x=split?w+3:pip?846:0, y=stack?h+3:pip?340:0;
      const width=pip?410:W-x,height=pip?356:H-y;
      if (inset.width!==width || inset.height!==height) {inset.width=width;inset.height=height;}
      if (pip) {
        ctx.fillStyle='#a8e4ffba';
        ctx.fillRect(x-2,y-2,width+4,height+4);
      }
      ctx.fillStyle='#0c162b';
      ctx.fillRect(x,y,width,height);
      if (d.road) {
        model.draw(d,dt>0 && dt<.3?dt:0);
        ctx.drawImage(inset,x,y);
        shade(x,y,width,pip?68:98);
        text(source,x+(pip?15:24),y+(pip?23:38),pip?18:23,'#cce1f6',600);
        if (!pip && valid(d.left) && valid(d.right)) {
          const pct=p=>Math.round(100*p)+'%';
          text('L '+pct(d.left),x+width-125,y+38,21,hud.confidence?.(d.left,d.lane_floor),700,'right');
          text('R '+pct(d.right),x+width-24,y+38,21,hud.confidence?.(d.right,d.lane_floor),700,'right');
        }
      } else text('No matching 3D data',x+width/2,y+height/2,22,'#94aac6',500,'center');
    } else if (projected) {
      text(source,W-29,H-37,22,'#d1e7ff',600,'right');
    }
  }
  return {draw,state,sample};
};
