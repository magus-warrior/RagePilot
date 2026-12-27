'use strict';
// Project the same geometry into a calibrated camera frame or the 3D scene.
// Separate contexts let a portrait handset show both views at once.
window.roadRenderer=function(canvas,hud) {
  const ctx=canvas.getContext('2d'), wheel=document.querySelector('.signals svg');
  const clamp=(n,a,b)=>Math.max(a,Math.min(n,b));
  const mix=(a,b,t)=>a+(b-a)*t;
  const valid=Number.isFinite;
  let distance=0, cameraOffset=0;
  function project(x,y,z=0) {
    const scale=660/(9+x);
    return [320+(y-cameraOffset)*scale,64+(3.45-z)*scale];
  }
  function shape(color,points,opacity=1) {
    ctx.globalAlpha=opacity;
    ctx.fillStyle=color;
    ctx.beginPath();
    for (const p of points) ctx.lineTo(...p);
    ctx.closePath();
    ctx.fill();
    ctx.globalAlpha=1;
  }
  function fade(y1,y2,a,b) {
    const g=ctx.createLinearGradient(0,y1,0,y2);
    g.addColorStop(0,a); g.addColorStop(1,b);
    return g;
  }
  // Both views consume the same measured lines. Only the projection differs.
  const layers=hud?.options || {lanes:true,edges:true,lead:true};
  const spectrum=['#ff1d6c','#ff6813','#ffe223','#27f679','#00dfff','#4463ff','#bf39ff'];
  function paintRoad(d,projectPoint,height,ground=0) {
    const {lines,path,outer=[],edges=[]}=d.road;
    function ribbon(points,left,right,color,alpha,zoff=0) {
      const a=[],b=[];
      for (const [x,y,z] of points) {
        if (!valid(x) || !valid(y) || (ground && (!valid(z) || x<2))) continue;
        const l=projectPoint(x,y+left,(z||0)+zoff),r=projectPoint(x,y+right,(z||0)+zoff);
        if (l && r) {a.push(l);b.push(r);}
      }
      if (a.length>1) shape(color,a.concat(b.reverse()),alpha);
    }
    function line(points,strength,width,color,opacity) {
      if (!points?.length || !valid(strength) || strength<.15) return;
      const data=ground?points:[[-5,points[0][1]],...points];
      ribbon(data,-width,width,color,clamp(strength,0,1)*opacity);
    }
    if (layers.edges) {
      for (const edge of edges) if (edge) line(edge.points,edge.strength,.065,'#ff323b',.95);
      for (const lane of outer) if (lane) line(lane.points,lane.strength,.05,'#1dff80',.55);
    }
    if (layers.lanes) lines.forEach((points,i)=>line(points,i?d.right:d.left,.052,'#1dff80',.96));
    const style=hud?.path() || 'classic', width=hud?.width() || .85;
    const end=d.gap>0?Math.min(100,d.gap*2-Math.min(d.gap*.7,10)):100;
    const track=path.filter(([x])=>x<=end);
    const top=height*(ground ? .5 : .22);
    if (style==='rainbow') {
      spectrum.forEach((color,i)=>{
        const band=n=>width*(2*n/spectrum.length-1);
        ribbon(track,band(i),band(i+1),fade(height,top,color+'d4',color+'48'),1,ground);
      });
    } else if (style==='rage') {
      const heat=fade(height,top,'#ff6400b0','#c6058640');
      heat.addColorStop(.5,'#ff211c99');
      ribbon(track,-width,width,heat,1,ground);
      for (let i=0;i<9;i++) {
        const u=(i-4)*width/4.5;
        ribbon(track,u-.07*width,u+.07*width,fade(height,height*(.5+.3*Math.abs(Math.sin(i*4.3))),'#ffda42cc','#ff460000'),1,ground);
      }
    } else if (style!=='off') {
      const color=d.lateral?'#39dcff':'#b0c3dd';
      ribbon(track,-width,width,fade(height,top,color+'a6',color+'1a'),1,ground);
      ribbon(track,-.035,.035,color,.8,ground);
    }
  }
  function marker(x,y,r,d) {
    const polygon=(color,points,alpha)=>shape(color,points.map(([u,v])=>[x+u*r,y+v*r]),alpha);
    const core=[[0,.06],[1.11,.91],[.66,.91],[.48,.80],[-.48,.80],[-.66,.91],[-1.11,.91]];
    polygon('#090e1c',[[0,-.1],[1.54,1.08],[.67,1.08],[.48,.96],[-.48,.96],[-.67,1.08],[-1.54,1.08]]);
    polygon('#daca25',core);
    polygon('#ff4141',core,d.gap<40?clamp(1-d.gap/40+Math.max(0,-(d.relative_speed||0)/10),0,1):0);
    polygon('#090e1c',[[-.46,.61],[0,.36],[.46,.61],[0,.77]]);
    polygon('#f4fffa',[[-.14,.59],[0,.46],[.14,.59],[0,.70]]);
  }
  function vehicle(x,y,lead) {
    const p=(dx,dy,z)=>project(x+dx,y+dy,z);
    const paint=lead?'#889eca':'#b6ddff';
    const flank=lead?'#364266':'#446390';
    const panel=(color,...pts)=>shape(color,pts.map(v=>p(...v)));
    shape('#030719',[p(-.22,-1,0),p(4.6,-1,0),p(4.6,1,0),p(-.22,1,0)],.8);
    for (const sign of [-1,1]) {
      const s=(dx,dy,z)=>[dx,dy*sign,z];
      panel('#060c18',s(.1,.93,0),s(.1,.68,0),s(.1,.68,.45),s(.1,.93,.45));
      panel(flank,s(0,.91,.22),s(4.5,.9,.25),s(4.3,.88,.84),s(.4,.92,1));
      panel('#15223b',s(.45,.9,1),s(1.45,.69,1.46),s(3,.65,1.46),s(3.94,.87,.93));
      panel(paint,s(2.4,.94,1),s(2.4,1.07,1),s(2.55,1.07,1.09),s(2.55,.88,1.09));
    }
    panel(paint,[.3,-.92,.9],[1.48,-.69,1.49],[3,-.68,1.49],[3,.68,1.49],[1.48,.69,1.49],[.3,.92,.9]);
    panel('#101d37',[.58,-.79,1],[1.45,-.65,1.45],[1.45,.65,1.45],[.58,.79,1]);
    panel(flank,[0,-.91,.86],[0,-.91,.37],[0,-.74,.18],[0,.74,.18],[0,.91,.37],[0,.91,.86]);
    panel(paint,[0,-.91,.86],[.58,-.9,1.02],[.58,.9,1.02],[0,.91,.86]);
    panel('#122037',[0,-.86,.83],[0,-.64,.58],[0,.64,.58],[0,.86,.83]);
    panel('#8094b6',[0,-.19,.54],[0,.19,.54],[0,.19,.38],[0,-.19,.38]);
    ctx.shadowColor='#ff244f'; ctx.shadowBlur=9;
    for (const s of [-1,1]) panel('#ff506b',[0,s*.89,.83],[0,s*.31,.75],[0,s*.25,.68],[0,s*.84,.71]);
    ctx.shadowBlur=0;
  }
  function blend(a,b,t) {
    if (!a || t>=1) return b;
    const interpolate=(p,q)=>q.map(([x,y,z],i)=>p[i]?[mix(p[i][0],x,t),mix(p[i][1],y,t),z]:[x,y,z]);
    const out={...b,road:{...b.road,lines:b.road.lines.map((l,i)=>interpolate(a.road.lines[i],l)),path:interpolate(a.road.path,b.road.path)}};
    for (const k of ['offset','left','right','speed','angle','gap','lead_right']) {
      if ((k==='gap'||k==='lead_right') && (a.lead_track!==b.lead_track || Math.abs(a.gap-b.gap)>10)) continue;
      if (valid(a[k]) && valid(b[k])) out[k]=mix(a[k],b[k],t);
    }
    return out;
  }
  function draw(d,dt) {
    const w=canvas.clientWidth,h=canvas.clientHeight;
    if (!w || !h) return;
    const ratio=Math.min(devicePixelRatio,2,1400/w,1400/h);
    const width=Math.round(w*ratio), height=Math.round(h*ratio);
    if (canvas.width!==width || canvas.height!==height) { canvas.width=width; canvas.height=height; }
    const scale=Math.min(width/354,height/360);
    ctx.resetTransform();
    ctx.clearRect(0,0,width,height);
    ctx.setTransform(scale,0,0,scale,width/2-320*scale,(height-360*scale)*.45);
    cameraOffset=clamp((d.offset||0)*.65,-1,1);
    distance=(distance+dt*Math.max(0,d.speed||0))%6;
    ctx.fillStyle=fade(0,76,'#0c162b00','#34527c');
    ctx.fillRect(-2000,0,4640,77);
    ctx.fillStyle=fade(76,360,'#22395b','#080e1d');
    ctx.fillRect(-2000,76,4640,1600);
    for (let x=60-distance;x>-1;x-=6) {
      shape('#96c2f8',[project(x,-15),project(x,15),project(x+.075,15),project(x+.075,-15)],.17);
    }
    paintRoad(d,(x,y)=>project(x+3.7,y),360);
    if (layers.lead && d.gap>0 && d.gap<110 && valid(d.lead_right)) {
      vehicle(d.gap+4.5,d.lead_right,true);
      const [x,y]=project(d.gap+4.5,d.lead_right,1.6);
      const size=clamp(320/(d.gap+12),6,14);
      marker(x,y-1.3*size,size,d);
    }
    vehicle(0,0,false);
    if (wheel) wheel.style.transform='rotate('+(-(d.angle||0))+'deg)';
  }

  // Match the narrow camera's calibrated projection. The model's lane z
  // already includes camera height. Position z is relative to the vehicle.
  function overlay(d,w,h) {
    const [roll,pitch,yaw,height]=d.road.pose;
    const [sr,sp,sy]=[roll,pitch,yaw].map(Math.sin), [cr,cp,cy]=[roll,pitch,yaw].map(Math.cos);
    function pixel(x,y,z) {
      const a=cr*y-sr*z, b=sr*y+cr*z, c=cp*x+sp*b;
      const depth=cy*c-sy*a;
      if (depth<1) return null;
      return [w*(.5+2648/1928*(sy*c+cy*a)/depth),h*(.5+2648/1208*(cp*b-sp*x)/depth)];
    }
    paintRoad(d,pixel,h,height);
    if (layers.lead && d.gap>2 && valid(d.lead_right)) {
      const p=d.road.path.find(([x])=>x>=d.gap);
      if (!p || !valid(p[2])) return;
      const tip=pixel(d.gap,d.lead_right,p[2]+height);
      if (tip) marker(...tip,clamp(w/(d.gap/3+30),w*.016,w*.035),d);
    }
  }
  return {draw,blend,overlay};
};
