'use strict';
// Project the same geometry into a calibrated camera frame or the 3D scene.
// Separate contexts let a portrait handset show both views at once.
window.roadRenderer=function(canvas,hud,replay=false) {
  const ctx=canvas.getContext('2d'), wheel=!replay && document.querySelector('.signals svg');
  const clamp=(n,a,b)=>Math.max(a,Math.min(n,b));
  const mix=(a,b,t)=>a+(b-a)*t;
  const valid=Number.isFinite;
  let distance=0, cameraOffset=0, phase=0;
  function glow(x,y,rx,ry,color,opacity=1) {
    ctx.save();
    ctx.translate(x,y);
    ctx.scale(rx,ry);
    const halo=ctx.createRadialGradient(0,0,0,0,0,1);
    halo.addColorStop(0,color);
    halo.addColorStop(1,'transparent');
    ctx.fillStyle=halo;
    ctx.globalAlpha=opacity;
    ctx.fillRect(-1,-1,2,2);
    ctx.restore();
  }
  // Place short light strips along the measured curve, not a straight screen-space line.
  function reflectors(points,side,strength) {
    if (!points?.length || !(strength>=.55)) return;
    let i=1;
    for (let x=6-distance;x<54;x+=6) {
      while (i<points.length && points[i][0]<x+.48) i++;
      if (i===points.length) break;
      if (x<points[0][0]) continue;
      const at=u=>{
        let j=i;
        while(j>1 && points[j-1][0]>u) j--;
        const [a,b]=points[j-1], [c,d]=points[j];
        return mix(b,d,clamp((u-a)/Math.max(.001,c-a),0,1))+side*.13;
      };
      const a=at(x), b=at(x+.48);
      shape('#d3faff',[project(x+3.7,a-.033),project(x+3.7,a+.033),
        project(x+4.18,b+.033),project(x+4.18,b-.033)],.82*strength*(1-x/58));
    }
  }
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
      const data=ground?points:[[-11,points[0][1]],...points];
      ribbon(data,-width,width,color,clamp(strength,0,1)*opacity);
    }
    if (layers.edges) {
      for (const edge of edges) if (edge) line(edge.points,edge.strength,.065,'#ff323b',.95);
      for (const lane of outer) if (lane) line(lane.points,lane.strength,.05,'#1dff80',.55);
    }
    if (layers.lanes) lines.forEach((points,i)=>{
      const strength=i?d.right:d.left;
      line(points,strength,.052,hud?.confidence?.(strength) || '#1dff80',.96);
      if (!ground) reflectors(points,i?1:-1,strength);
    });
    const [,edge,ink]=hud?.mode?.(d) || ['',null,null];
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
      const color=ink || (d.lateral?'#39dcff':'#b0c3dd');
      ribbon(track,-width,width,fade(height,top,color+'a6',color+'1a'),1,ground);
      ribbon(track,-.035,.035,color,.8,ground);
    }
    if (edge && style!=='off' && (d.lateral || d.experimental || d.longitudinal)) {
      for (const side of [-width,width]) {
        ribbon(track,side-.045,side+.045,fade(height,top,edge+'ff',ink+'50'),1,ground);
      }
    }
    const point=d.road.steering_preview;
    if (point?.length===3 && point.every(valid) && point[0]>0) {
      const pixel=projectPoint(point[0],point[1],point[2]+ground);
      if (pixel && pixel.every(valid)) {
        const radius=clamp(height*.013,4,14);
        ctx.save();
        ctx.beginPath();
        ctx.arc(...pixel,radius,0,2*Math.PI);
        ctx.fillStyle='#ff45d4';
        ctx.fill();
        ctx.strokeStyle='#160e24';
        ctx.lineWidth=radius*.28;
        ctx.stroke();
        ctx.restore();
      }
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
  function vehicle(x,y,lead,d) {
    const p=(dx,dy,z)=>project(x+dx,y+dy,z);
    const unit=660/(x+9);
    const [cx,cy]=p(0,0,0);
    const contact=lead && d.contact;
    const accent=hud?.mode?.(d)?.[2];
    const tint=accent || '#7ad9ff';
    const paint=fade(cy-unit*1.86,cy-unit*.65,contact?'#aec2d8':lead?'#80b4ef':'#ffffff',contact?'#64788f':lead?'#35527c':'#92b4d6');
    glow(cx,cy,unit*1.75,unit*.29,'#010510',.95);
    if (!lead) {
      glow(cx,cy-unit*.06,unit*1.48,unit*.31,tint,.32);
      for(const side of [-1,1]) {
        const index=side===1?1:0;
        const selected=d.lane_direction===(index===0?'left':'right');
        if (selected && d.lane_change==='preLaneChange' && !d.blindspots?.[index]) {
          const at=(x,y)=>p(x,side*y,0);
          shape('#ffc761',[at(.1,1.2),at(1,1.52),at(1.9,1.2),at(1.9,1.34),at(1,1.66),at(.1,1.34)],.92);
        }
        if (d.blindspots?.[index]) {
          glow(cx+side*1.45*unit,cy-.48*unit,unit*.69,unit*1.18,'#ff4b35',.5);
          for(let i=0;i<3;i++) {
            const a=i*1.04-.46, b=a+.83;
            const arc=(x,outer)=>p(x,side*(1.31+.08*(x-1)**2+outer),0);
            shape('#ff705c',[arc(a,0),arc(b,0),arc(b,.085),arc(a,.085)],.95);
          }
        }
      }
    }
    const flank=lead?'#364266':'#446390';
    const panel=(color,...pts)=>shape(color,pts.map(v=>p(...v)));
    shape('#030719',[p(-.22,-1,0),p(4.6,-1,0),p(4.6,1,0),p(-.22,1,0)],.8);
    for (const sign of [-1,1]) {
      const s=(dx,dy,z)=>[dx,dy*sign,z];
      panel('#060c18',s(.1,.93,0),s(.1,.68,0),s(.1,.68,.45),s(.1,.93,.45));
      panel(flank,s(0,.91,.22),s(4.5,.9,.25),s(4.3,.88,.84),s(.4,.92,1));
      panel('#15223b',s(.45,.9,1),s(1.45,.69,1.46),s(3,.65,1.46),s(3.94,.87,.93));
      panel('#263f58',s(2.28,.6,1),s(2.4,1.02,1),s(2.54,1.03,1.055),s(2.46,.6,1.06));
      panel(paint,s(2.4,.94,1),s(2.4,1.07,1),s(2.55,1.07,1.09),s(2.55,.88,1.09));
    }
    panel(paint,[2.85,-.7,1.47],[3.98,-.88,.93],[4.47,-.8,.78],[4.47,.8,.78],[3.98,.88,.93],[2.85,.7,1.47]);
    panel('#182a43',[2.95,-.65,1.47],[3.92,-.82,.96],[3.92,.82,.96],[2.95,.65,1.47]);
    panel(paint,[.3,-.92,.9],[1.48,-.69,1.49],[3,-.68,1.49],[3,.68,1.49],[1.48,.69,1.49],[.3,.92,.9]);
    panel(fade(cy-unit*1.82,cy-unit,'#5680a2','#081325'),[.58,-.79,1],[1.45,-.65,1.45],[1.45,.65,1.45],[.58,.79,1]);
    panel('#16283e',[1.58,-.59,1.5],[2.68,-.57,1.5],[2.68,.57,1.5],[1.58,.59,1.5]);
    panel('#304967',[1.62,-.55,1.51],[2.58,-.54,1.51],[2.58,.31,1.51],[1.62,-.04,1.51]);
    panel('#5f7da0',[.68,-.74,1.06],[1.4,-.62,1.43],[1.4,-.49,1.43],[.68,-.66,1.06]);
    panel(fade(cy-unit*.86,cy-unit*.18,flank,'#1d3552'),[0,-.91,.86],[0,-.91,.37],[0,-.74,.18],[0,.74,.18],[0,.91,.37],[0,.91,.86]);
    panel(paint,[0,-.91,.86],[.58,-.9,1.02],[.58,.9,1.02],[0,.91,.86]);
    panel('#122037',[0,-.86,.83],[0,-.64,.58],[0,.64,.58],[0,.86,.83]);
    panel('#14233e',[0,-.26,.56],[0,.26,.56],[0,.22,.37],[0,-.22,.37]);
    panel('#88a7c9',[0,-.19,.54],[0,.19,.54],[0,.19,.4],[0,-.19,.4]);
    panel('#17243d',[0,-.77,.34],[0,.77,.34],[0,.64,.2],[0,-.64,.2]);
    panel('#ddf4ff',[0,-.07,.84],[0,0,.79],[0,.07,.84],[0,0,.81]);
    const braking=!lead && d.brake_pressed===true;
    for (const side of [-1,1]) {
      const lit=!lead && d.blinkers?.[side===1?1:0] && phase<.42;
      const [tx,ty]=p(0,side*.61,.76);
      if (contact) {
        panel('#273d55',[0,side*.89,.83],[0,side*.31,.75],[0,side*.25,.68],[0,side*.84,.71]);
        continue;
      }
      const red=braking?'#ff233e':'#ff506b';
      glow(tx,ty,unit*.58,unit*(braking ? .32 : .16),lit?'#ffac12':red,(braking || lit) ? .88 : .52);
      panel(red,[0,side*.89,.83],[0,side*.31,.75],[0,side*.25,.68],[0,side*.84,.71]);
      panel('#ffd6d8',[0,side*.83,.809],[0,side*.3,.737],[0,side*.31,.718],[0,side*.82,.78]);
      if (lit) panel('#ffbd32',[0,side*.88,.84],[0,side*.5,.79],[0,side*.5,.68],[0,side*.86,.7]);
    }
    if (braking) {
      panel('#ff2542',[.64,-.25,1.05],[.64,.25,1.05],[.64,.25,1.01],[.64,-.25,1.01]);
      glow(cx,cy-.03*unit,unit*1.4,.29*unit,'#ff2844',.52);
    }
  }
  // Street topology is measured along the matched road. Anchor branches to
  // the model path. Nothing in this layer is projected onto the camera.
  function streetCenter(d,x) {
    const path=d.road.path;
    let a=path[0];
    if (!a) return 0;
    for (const b of path) {
      if (b[0]>=x) return mix(a[1],b[1],clamp((x-a[0])/Math.max(.01,b[0]-a[0]),0,1));
      a=b;
    }
    return a[1];
  }
  function sideRoads(d) {
    const streets=d.streets;
    if (!streets) return;
    for (const [x,arms] of (streets.crossings || []).slice().reverse()) {
      if (!(x>=0 && x<=110)) continue;
      const center=streetCenter(d,x);
      const slope=Math.atan2(streetCenter(d,x+2)-streetCenter(d,Math.max(x-2,0)),4);
      for (const [degrees,lanes] of arms) {
        const a=degrees*Math.PI/180+slope, c=Math.cos(a), s=Math.sin(a);
        const width=clamp((lanes || 2)*1.62,2,8);
        const length=c<0?Math.min((x+5)/-c,48):48;
        const point=(u,v)=>project(Math.max(-6,x+3.7+c*u-s*v),center+s*u+c*v);
        function stripe(u,end,l,r,color,alpha=1) {
          shape(color,[point(u,l),point(end,l),point(end,r),point(u,r)],alpha);
        }
        stripe(0,length,-width-.35,width+.35,'#102137');
        stripe(0,length,-width,width,'#344c67');
        const start=Math.min(3,length);
        for(const side of [-1,1]) {
          const curb=side*width;
          stripe(start,length,curb,curb+side*.29,'#709ac3');
          stripe(start,length,curb,curb+side*.075,'#c4edff');
          if(lanes>=4) {
            for(let u=start;u<length;u+=4) stripe(u,Math.min(u+2,length),curb/2-.065,curb/2+.065,'#d3eaff',.8);
          }
        }
        if(lanes>=2) stripe(start,length,-.08,.08,'#ffce76',.78);
        const [px,py]=point(start,width);
        glow(px,py,clamp(460/(12+x),6,24),3,'#78cdff',.4);
      }
    }
  }

  const metric=()=>hud?.metric?.() ?? (document.body.dataset.cruiseUnits==='km/h');
  function label(value,x,y,size,color,weight=800) {
    ctx.save();
    ctx.translate(x,y);
    ctx.scale(size/50,size/50);
    ctx.fillStyle=color;
    ctx.textAlign='center';
    ctx.textBaseline='middle';
    ctx.font=weight+' 50px Inter,system-ui,sans-serif';
    ctx.fillText(value,0,0);
    ctx.restore();
  }
  function plate(kind,x,y,r,value) {
    ctx.save();
    ctx.translate(x,y);
    ctx.scale(r,r);
    function polygon(n,rad,phase,color) {
      shape(color,Array.from({length:n},(_,i)=>{
        const a=phase+i*2*Math.PI/n;
        return [Math.cos(a)*rad,Math.sin(a)*rad];
      }));
    }
    function circle(radius,color) {
      ctx.fillStyle=color;
      ctx.beginPath();ctx.arc(0,0,radius,0,2*Math.PI);ctx.fill();
    }
    if (kind==='stop') {
      glow(0,0,1.65,1.65,'#ff3550',.55);
      polygon(8,1.13,Math.PI/8,'#65192d');
      polygon(8,1.08,Math.PI/8,'white');
      polygon(8,.995,Math.PI/8,'#da1b35');
      label('STOP',0,.015,.58,'white',900);
    } else if (kind==='limit') {
      for (const [inset,ink] of [[0,'#f6fcff'],[.08,'#0f1823'],[.14,'#f6fcff']]) {
        ctx.fillStyle=ink;
        ctx.fillRect(-.84+inset,-1.08+inset,1.68-inset*2,2.16-inset*2);
      }
      label('SPEED',0,-.68,.33,'#121e2a');
      label('LIMIT',0,-.36,.34,'#121e2a');
      const n=Math.round(value*(metric()?3.6:2.236936));
      label(n,0,.41,n>=100 ? .68 : .96,'#040d16',900);
    } else if (kind==='yield') {
      polygon(3,1.33,Math.PI/2,'#ff2b42');
      polygon(3,.91,Math.PI/2,'#fff');
      label('YIELD',0,-.14,.32,'#be0a18');
    } else if (kind==='entry' || kind==='rightTurnBan') {
      circle(1.03,'#fff');circle(.96,'#e1203c');
      if (kind==='entry') {
        ctx.fillStyle='#fff';ctx.fillRect(-.67,-.15,1.34,.3);
      } else {
        circle(.78,'#fff');
        shape('#131e28',[[-.42,.52],[-.42,-.31],[.17,-.31],[.17,-.53],[.58,-.17],[.17,.19],[.17,-.03],[-.16,-.03],[-.16,.52]]);
        shape('#e1203c',[[-.72,-.56],[-.56,-.72],[.72,.56],[.56,.72]]);
      }
    }
    ctx.restore();
  }
  function furniture(d) {
    const streets=d.streets;
    if (!streets) return;
    const signs=[];
    if (streets.next) signs.push([streets.next[0],'limit',streets.next[1]]);
    if (streets.control) signs.push(streets.control);
    for (const [x,kind,value] of signs.sort((a,b)=>b[0]-a[0])) {
      if (!(x>=0 && x<=110)) continue;
      const center=streetCenter(d,x);
      const [cx,ground]=project(x+3.7,center);
      const unit=660/(x+12.7);
      const r=clamp(unit*.68,9,23);
      const side=kind==='limit' && streets.control && Math.abs(streets.control[0]-x)<20 ? -1:1;
      const boundary=d.road.edges?.[side===1?1:0];
      const edge=boundary?.strength>.55 && boundary.points.find(p=>p[0]>=x);
      const verge=edge?clamp(side*(edge[1]-center)+.45,3.1,11):4.2;
      const pole=cx+side*clamp(unit*verge,2.3*r,148);
      const signal=kind==='signal';
      const top=ground-Math.max(unit*(signal?5.1:2.35),r*2.45);
      const w=clamp(unit*.08,1.35,3);
      glow(pole,ground,w*5,w,'#8edaff',.62);
      ctx.fillStyle='#26374b';ctx.fillRect(pole-w,top,2*w,ground-top);
      ctx.fillStyle='#bdd9ec';ctx.fillRect(pole-w,top,w*.8,ground-top);
      if (signal) {
        // Location only. The directions service has no live phase.
        const u=clamp(unit*.46,6,13);
        ctx.fillStyle='#8ba8bb';ctx.fillRect(cx-u,top,pole-cx+u,w*2);
        ctx.fillStyle='#f3ba54';ctx.fillRect(cx-u*.78,top-u*.3,u*1.56,u*3.15);
        ctx.fillStyle='#172236';ctx.fillRect(cx-u*.65,top-u*.18,u*1.3,u*2.91);
        for (let i=0;i<3;i++) {
          ctx.fillStyle='#41526a';
          ctx.beginPath();ctx.arc(cx,top+u*(.34+i*.95),u*.38,0,2*Math.PI);ctx.fill();
        }
      } else plate(kind,pole,top,r,value);
    }
  }
  function streetHud(d) {
    const s=d.streets;
    if (!s) return;
    ctx.save();
    const fixed=(kind,x,src,value)=>{
      ctx.fillStyle='#070f20bf';
      ctx.fillRect(x-21,181,42,57);
      plate(kind,x,203,17,value);
      label(src,x,229,8,'#bce7ff');
    };
    if (s.limit && (replay || !document.body.classList.contains('road-open'))) {
      fixed('limit',174,s.source==='car'?'CAR':'MAP',s.limit);
    }
    if (s.rsa && s.rsa!==s.control?.[1]) fixed(s.rsa,466,'CAR');
    const junction=s.crossings?.[0];
    if (s.control || s.turn || junction) {
      const [x,kind]=s.control || s.turn || [junction[0],'junction'];
      const caption=kind==='signal'?'SIGNAL':kind==='stop'?'STOP':kind.toUpperCase();
      const amount=Math.round(x*(metric()?1:3.28084))+(metric()?' m':' ft');
      ctx.fillStyle='#071223ed';ctx.fillRect(397,253,94,38);
      ctx.fillStyle=kind==='stop'?'#ff5871':'#73e8ff';ctx.fillRect(397,253,2,38);
      label('MAP · '+caption,445,264,8.2,'#b6defb');
      label(amount,445,280,13,'#fff');
      if (kind==='signal' && ['moving','slowing','stopped'].includes(s.motion)) {
        const tint={slowing:'#ffcf64',stopped:'#ff7282',moving:'#67efba'}[s.motion];
        ctx.fillStyle='#071223ed';ctx.fillRect(397,292,94,18);
        ctx.fillStyle=tint;ctx.fillRect(397,292,2,18);
        label('EST. '+s.motion.toUpperCase(),445,301,9,tint);
      }
    }
    ctx.restore();
  }
  function movingStreets(a,b,t) {
    if (!a || !b) return b;
    const out={...b};
    const progress=(old,item)=>old && Math.abs(old[0]-item[0])<11 && old[0]>=item[0]-1.5 ?
      [mix(old[0],item[0],t),item[1]]:item;
    for (const k of ['next','control','turn']) {
      if (b[k] && b[k][1]===a[k]?.[1]) out[k]=progress(a[k],b[k]);
    }
    if (b.crossings) out.crossings=b.crossings.map(item=>{
      const old=a.crossings?.find(([x,arms])=>x>=item[0]-1.5 && arms.length===item[1].length &&
        arms.every(([deg],i)=>Math.abs(deg-item[1][i][0])<5));
      return progress(old,item);
    });
    return out;
  }
  function blend(a,b,t) {
    if (!a || t>=1) return b;
    const interpolate=(p,q)=>q.map(([x,y,z],i)=>p[i]?[mix(p[i][0],x,t),mix(p[i][1],y,t),z]:[x,y,z]);
    const out={...b,road:{...b.road,lines:b.road.lines.map((l,i)=>interpolate(a.road.lines[i],l)),path:interpolate(a.road.path,b.road.path)}};
    for (const k of ['offset','left','right','speed','angle','gap','lead_right']) {
      if ((k==='gap'||k==='lead_right') && (a.lead_track!==b.lead_track || Math.abs(a.gap-b.gap)>10)) continue;
      if (valid(a[k]) && valid(b[k])) out[k]=mix(a[k],b[k],t);
    }
    out.streets=movingStreets(a.streets,b.streets,t);
    // Never interpolate through an ID change or hang on to missing contacts.
    out.traffic=(b.traffic||[]).map(item=>{
      const old=a.traffic?.find(v=>v.id===item.id);
      if (!old || Math.abs(item.gap-old.gap)>8 || Math.abs(item.right-old.right)>1.5) return item;
      return {...item,gap:mix(old.gap,item.gap,t),right:mix(old.right,item.right,t)};
    });
    return out;
  }
  function roadSurface(d) {
    if (!layers.edges) return;
    const [left,right]=d.road.edges || [];
    if (!(left?.strength>=.55 && right?.strength>=.55)) return;
    const a=[],b=[];
    for(let i=0;i<Math.min(left.points.length,right.points.length);i++) {
      const [x,l]=left.points[i], [u,r]=right.points[i];
      if (!valid(x) || !valid(u) || !valid(l) || !valid(r) ||
          Math.abs(x-u)>.5 || x<0 || x>90 || r-l<2.5 || r-l>26) break;
      a.push(project(x+3.7,l)); b.push(project(u+3.7,r));
    }
    if (a.length>=3) shape(fade(80,245,'#324860','#15263c00'),a.concat(b.reverse()),.82);
  }
  function traffic(d) {
    if (!layers.lead) return;
    const cars=(d.traffic||[]).filter(c=>c.gap>0 && c.gap<=80 && valid(c.right) && Math.abs(c.right)<=10);
    if (d.gap>0 && d.gap<110 && valid(d.lead_right)) cars.push({gap:d.gap,right:d.lead_right,primary:true});
    for(const car of cars.sort((a,b)=>b.gap-a.gap)){
      const x=car.gap+4.5, y=car.right, u=660/(x+9);
      const [lx,ly]=project(x,y);
      if (car.primary) glow(lx,ly,u*2.15,u*.33,'#67dfff',.55);
      vehicle(x,y,true,car.primary?d:{contact:true});
      if (car.primary) {
        const [mx,my]=project(x,y,1.6), size=clamp(320/(car.gap+12),6,14);
        marker(mx,my-1.3*size,size,d);
      }
    }
  }
  function draw(d,dt) {
    const w=replay?canvas.width:canvas.clientWidth,h=replay?canvas.height:canvas.clientHeight;
    if (!w || !h) return;
    const ratio=replay?1:Math.min(devicePixelRatio,2,1400/w,1400/h);
    const width=Math.round(w*ratio), height=Math.round(h*ratio);
    if (canvas.width!==width || canvas.height!==height) { canvas.width=width; canvas.height=height; }
    const scale=Math.min(width/354,height/360);
    ctx.resetTransform();
    ctx.clearRect(0,0,width,height);
    ctx.setTransform(scale,0,0,scale,width/2-320*scale,(height-360*scale)*.45);
    cameraOffset=clamp((d.offset||0)*.65,-1,1);
    distance=(distance+dt*Math.max(0,d.speed||0))%6;
    phase=dt>0?(phase+dt)%.8:0;
    ctx.fillStyle=fade(0,76,'#0c162b00','#34527c');
    ctx.fillRect(-2000,0,4640,77);
    ctx.fillStyle=fade(76,360,'#22395b','#080e1d');
    ctx.fillRect(-2000,76,4640,1600);
    glow(320,75,305,45,'#58bcff',.34);
    for (let n=-10;n<=10;n++) {
      const y=n*3;
      shape('#9ecfff',[project(-8,y),project(110,y),project(110,y+.022),project(-8,y+.022)],.085);
    }
    for (let x=60-distance;x>-1;x-=6) {
      shape('#96c2f8',[project(x,-15),project(x,15),project(x+.075,15),project(x+.075,-15)],.17);
    }
    sideRoads(d);
    roadSurface(d);
    paintRoad(d,(x,y)=>project(x+3.7,y),360);
    furniture(d);
    traffic(d);
    vehicle(0,0,false,d);
    streetHud(d);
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

// The parked demo is the only source of synthetic traffic.
window.roadRenderer.demoSample=function(t) {
  const phase=t%32.8, offset=.25*Math.sin(t*.85), bend=.0023*Math.sin(.54*t+.7);
  const gap=19+6*Math.cos(t*.63);
  const center=x=>bend*x*x+offset*(1-Math.exp(-x/12));
  const line=side=>Array.from({length:24},(_,i)=>{
    const x=i*i*.15;
    return [x,center(x)+side];
  });
  const pair=(width,strength)=>[-width,width].map(y=>({points:line(y),strength}));
  const car=(id,x,y)=>({id,gap:x,right:center(x)+y});
  const signal=phase>3 && phase<10;
  const first=phase>=20, seconds=phase-20;
  const speed=first?Math.max(0,12-2*seconds,2*(seconds-9)):18+4*Math.sin(t*.63);
  const approach=first?15+Math.max(0,6-seconds)**2-Math.max(0,seconds-9)**2:85-(phase%10)*8.5;
  const streets={source:'car',limit:22.35,crossings:[[approach,[[-90,2],[90,4]]]],
    control:[approach,phase<10 || first?'signal':'stop']};
  if (!first) streets.next=[approach+14,15.6464];
  if (phase>5 && phase<8) streets.rsa='yield';
  if (first) {
    if (seconds<6) streets.motion='slowing';
    if (seconds>=7 && seconds<9) streets.motion='stopped';
    if (seconds>=9.5) streets.motion='moving';
  }
  return {road:{lines:[line(-1.8),line(1.8)],path:line(0),outer:pair(5.4,.78),edges:pair(6.4,.84)},
          streets,offset,angle:-2000*bend,cruise:24.59,limit:22.35,
          lane_change:signal?'preLaneChange':'off',lane_direction:signal?'left':'none',blinkers:[signal,false],blindspots:[phase>3 && phase<5,false],
          lane_change:signal?'preLaneChange':'off',lane_direction:signal?'left':'none',
          brake_pressed:first?seconds<9:Math.cos(t*.63)<-.74,speed,left:.92,right:.95,
          lateral:true,longitudinal:true,experimental:false,gap:first?null:gap,lead_right:first?null:center(gap),
          traffic:first?[]:[car(1,6+4*Math.sin(.29*t),-3.6),car(2,13+6*Math.sin(.24*t),3.6),car(3,37+7*Math.cos(.2*t),-3.6)]};
};
