'use strict';
const $=id=>document.getElementById(id),v=$('video'),stage=$('stage');
const b=$('boxes').getContext('2d'),c=$('world').getContext('2d');
const names={0:'Person',1:'Bike',2:'Car',3:'Moto',5:'Bus',7:'Truck',9:'Light',11:'Stop'};
const colors={R:'#ff706c',G:'#57f3a3',Y:'#ffcd69','?':'#abb6c4'},words={R:'Red',G:'Green',Y:'Amber','?':'Unknown'};
const mint='#71ebce',ice='#7bc6ff',gold='#ffc66c';
let data,index=0,confirmTwo=false,theta=0,tilt=.625,mode='follow',hover=null,locked=null,drag=null;
let smooth=true,streets=true,labels=true,lastIndex=1199,lightIDs=[],end=60;
const library={
 walk:['Pedestrian crossing','Two people cross as the car slows behind a sedan on a wet night',460,[[270,'Distant walkers'],[305,'Below 10 mph'],[330,'At the curb'],[390,'Crossing'],[460,'Side by side'],[485,'Pi detail'],[504,'Hidden by sedan'],[513,'Standstill'],[590,'Visible again']]],
 rider:['Daylight cyclist','A rider waits at the red light, then pedals away on the right',230,[[150,'Waiting'],[210,'Bike in view'],[230,'Rider'],[285,'Pi bike detail'],[300,'Passing'],[950,'Later slowdown'],[1140,'Stopped']]],
 night:['Night intersection','Approach, stop and departure in the rain',330,[[25,'Approach'],[330,'Traffic queue'],[557,'Mixed signals'],[655,'Crossing'],[836,'Light change'],[960,'Departure'],[1130,'Streetlamp']]],
 queue:['Following traffic','Waiting behind a sedan, then accelerating',127,[[0,'Stopped'],[205,'Window detection'],[330,'Pull away'],[640,'Traffic']]],
 traffic:['Lane traffic','Several vehicles through a busy junction',330,[[45,'Approach'],[291,'Traffic'],[330,'Adjacent lanes'],[480,'Oncoming'],[640,'Queue']]],
 rain:['Wet road','Roadside reflections and a traffic queue',647,[[117,'Reflections'],[330,'Wet pavement'],[647,'Queue']]],
 turn:['Turn and merge','A right turn, approaching headlights and a broadside minivan',600,[[185,'Approach'],[270,'Right turn'],[485,'Minivan door'],[498,'Person beside van'],[551,'Side view'],[600,'Minivan'],[687,'Parking lot']]],
 cross:['Cross traffic','Four short tracks across the camera in two directions',35,[[25,'Leftward'],[35,'Two cars'],[45,'Second car'],[335,'Rightward'],[431,'Short track']]]
};
const params=new URLSearchParams(location.search);
const key=window.clipName||params.get('clip')||'night';
const clip=Object.hasOwn(library,key)?key:'night';
const [title,subtitle,initial,markers]=library[clip];
$('title').textContent=title;$('subtitle').textContent=subtitle;
document.title='Apex Vision · '+title;
if(!window.embedded)for(const [k,[name]] of Object.entries(library)){
  const a=document.createElement('a');a.dataset.clip=k;a.textContent=name;a.className=clip===k?'selected':'';
  $('clips').append(a);
}
let boost=true;
const trackName=id=>id<0?(id%2?'R':'L')+Math.floor(-id/2):String(id);
const paired=(o,f)=>f.riders?.[o[0]]??(boost?f.study?.riders?.[o[0]]:null);
const isRider=(o,f)=>smooth && o[1]===0 && paired(o,f)!=null &&
  (!confirmTwo || paired(o,f)<0 || f.objects.some(b=>b[0]===paired(o,f)&&b[8]));
function source(f){
  const plus=boost&&f.study;
  if(!smooth)return plus?[...f.objects,...plus.raw].map(o=>{
    if(!plus.uncertain.includes(o[0]))return o;
    const item=o.slice();item[9]=null;return item;
  }):f.objects;
  const base=f.smooth.filter(o=>o[1]!==9&&(!plus||!plus.omit.includes(o[0])));
  return [...base,...(plus?plus.extra:[]),...f.objects.filter(o=>o[1]===9)];
}
const clamp=(n,l,h)=>Math.max(l,Math.min(h,n)),selected=()=>hover??locked;
const active=o=>!confirmTwo||o[8],tint=o=>o[0]===selected()?'#ffffff':o[1]===9?colors[o[7]]:o[1]===0?'#ffc671':o[1]===1?'#9fe6ff':o[9]?mint:ice;
function label(ctx,text,x,y,color,bg='#07111de8',size=22){
  ctx.font='600 '+size+'px system-ui';ctx.textBaseline='middle';
  const w=ctx.measureText(text).width+18;
  x=clamp(x,1,ctx.canvas.width-w-1);y=clamp(y,1,ctx.canvas.height-size-10);
  ctx.fillStyle=bg;ctx.beginPath();
  if(ctx.roundRect)ctx.roundRect(x,y,w,size+9,6);else ctx.rect(x,y,w,size+9);
  ctx.fill();ctx.fillStyle=color;ctx.fillText(text,x+9,y+size*.5+4);
}
function camera(objects,f){
  const W=b.canvas.width,H=b.canvas.height;
  b.clearRect(0,0,W,H);
  const used=[];
  const people=objects.filter(o=>!o[11]&&(o[1]===0||o[1]===1));
  for(const o of objects.filter(o=>!o[11]).sort((p,q)=>Number(q[1]===9)-Number(p[1]===9)||q[2]-p[2])){
    const [id,k,score,l,t,r,d,color]=o;
    const candidate=id===f.study?.car;
    b.setLineDash(id<0?[10,5]:[]);
    b.lineWidth=id===selected()?6:candidate?5:3;b.strokeStyle=tint(o);b.strokeRect(l*W,t*H,(r-l)*W,(d-t)*H);
    b.setLineDash([]);
    if((!labels||smooth&&k!==9&&k!==0&&k!==1&&!o[9])&&id!==selected())continue;
    const txt=(candidate?'Ahead?':k===9?words[color]:k===0&&f.study?.uncertain.includes(id)?'Person?':names[k])+' '+trackName(id);
    const width=txt.length*14+10,left=clamp(l*W,0,W-width);
    for(const y of [t*H-34,d*H+3,t*H-68,d*H+37,t*H+3]){
      if(people.some(o=>left<o[5]*W && left+width>o[3]*W && y<o[6]*H && y+31>o[4]*H))continue;
      if(y<0||y>H-34||used.some(([x0,y0,w0])=>Math.abs(y-y0)<34&&left<x0+w0&&left+width>x0))continue;
      used.push([left,y,width]);label(b,txt,left,y,'#081823',tint(o),21);break;
    }
  }
}
// Local road coordinates are forward, right and up. All body panels, wheels,
// markings and hit targets use the same perspective projection.
let project,eye,W=1280,H=802,zoom=1,hits=[];
const rad=Math.PI/180, tau=2*Math.PI, neutral='#a1afbf',violet='#d5afff';
function resize(){
  const canvas=$('world'),w=canvas.clientWidth,h=canvas.clientHeight;
  if(!h||!w)return;
  const scale=Math.min(2.5,2200/w,1440/h,Math.max(devicePixelRatio,850/h));
  canvas.width=W=Math.round(w*scale);canvas.height=H=Math.round(h*scale);
  if(data)draw(index);
}
function view(){
  const top=mode==='top',orbit=mode==='angle',cs=Math.cos(theta),sn=Math.sin(theta);
  const pitch=top?Math.PI/2:orbit?tilt:.448;
  const sin=Math.sin(pitch),cos=Math.cos(pitch),target=top?23:orbit?8:5.25;
  const range=top?64:orbit?23.5:16.3;
  const focal=(top?.92:orbit?1.13:1.04)*H*zoom*Math.min(1,orbit?.235+.66*W/H:.64+.37*W/H);
  eye=[target-range*cos*cs,-range*cos*sn,range*sin];
  project=(x,y,z=0)=>{
    const dx=x-target, ahead=cs*dx+sn*y,side=cs*y-sn*dx;
    const depth=range+cos*ahead-sin*z;
    return [W*.5+focal*side/depth,H*(top?.51:.49)-focal*(sin*ahead+cos*z)/depth,depth];
  };
}
function line(points,color,width=2,dash=[]){
  if(points.length<2)return;
  c.beginPath();c.strokeStyle=color;c.setLineDash(dash);c.lineWidth=width;
  let open=false;
  for(const point of points){
    const [u,v,d]=project(...point);
    if(d<1){open=false;continue}
    if(open)c.lineTo(u,v);else c.moveTo(u,v);open=true;
  }
  c.stroke();c.setLineDash([]);
}
function face(points,fill,edge){
  const pts=points.map(p=>project(...p));if(pts.some(p=>p[2]<1))return;
  c.beginPath();pts.forEach(([x,y])=>c.lineTo(x,y));c.closePath();c.fillStyle=fill;c.fill();
  if(edge){c.strokeStyle=edge;c.lineWidth=.85;c.stroke()}
}
function loop(n,fn){return Array.from({length:n},(_,i)=>fn(tau*i/n))}
function mix(a,b,t){return a.map((v,i)=>v+(b[i]-v)*t)}
function roundedBox(ax,bx,w,z,r){
  const a=[];
  for(const [u,v,start] of [[ax+r,-w+r,Math.PI],[bx-r,-w+r,1.5*Math.PI],[bx-r,w-r,0],[ax+r,w-r,Math.PI/2]]){
    for(let j=0;j<=3;j++)a.push([u+r*Math.cos(start+j*Math.PI/6),v+r*Math.sin(start+j*Math.PI/6),z]);
  }
  return a;
}
function vehicle(obj,pose,focus,rider){
  const [id,k]=obj,[x,y]=obj[9],ego=id===0,truck=k===5||k===7,person=k===0&&!rider,bike=rider||k===1||k===3;
  const signed=ego||!!pose&&pose[1]!=='axis',sideways=pose&&Math.abs(pose[0])===90;
  const L=truck?7.2:person?.63:bike?1.8:4.55,B=truck?2.44:person?.58:bike?.68:1.89;
  const a=(pose?.[0]||0)*rad,cs=Math.cos(a),sn=Math.sin(a);
  const cx=ego?-.65:x+.5*(L*Math.abs(cs)+B*Math.abs(sn));
  const camX=cs*(eye[0]-cx)+sn*(eye[1]-y),camY=cs*(eye[1]-y)-sn*(eye[0]-cx);
  const world=project;
  project=(u,v,z=0)=>world(cx+cs*u-sn*v,y+sn*u+cs*v,z);
  const extent=truck?3.05:person||bike?1.8:1.56;
  const corners=[0,extent].flatMap(h=>[-L/2,L/2].flatMap(u=>[-B/2,B/2].map(v=>project(u,v,h))));
  const bounds=n=>corners.map(p=>p[n]),low=n=>Math.min(...bounds(n)),high=n=>Math.max(...bounds(n));
  if(low(2)<1||high(0)<0||low(0)>W||high(1)<0||low(1)>H){project=world;return}
  if(!ego)hits.push({obj,left:low(0),top:low(1),right:high(0),bottom:high(1),projected:project(0,0,extent),signed});
  const shadow=(size,color)=>face(roundedBox(-.5*L-size,.5*L+size,B/2+size,.02,.27+size),color);
  shadow(.33,'#01071330');shadow(.19,'#0107135a');shadow(.06,'#00050cc7');
  if(focus||obj[11]){
    const ring=roundedBox(-L/2-.42,L/2+.42,B/2+.42,.04,.6);
    line([...ring,ring[0]],focus?'#eaffff':'#b9d8e5',focus?3:2,obj[11]?[6,5]:[]);
  }
  const span=high(0)-low(0),thin=clamp(span*.012,.8,4);
  function wheel(u,v,r){
    const disc=(radius,color)=>face(loop(20,t=>[u+Math.cos(t)*radius,v,r+Math.sin(t)*radius]),color);
    disc(r,'#080e15');disc(.69*r,'#293a4b');disc(.57*r,'#adc0cd');disc(.45*r,'#283a4b');
    if(span>65)for(let j=0;j<5;j++){
      const t=j*tau/5;
      line([[u,v,r],[u+Math.cos(t)*r*.47,v,r+Math.sin(t)*r*.47]],'#869da8',thin);
    }
    disc(.16*r,'#d3dde4');
  }
  if(person||bike){
    const joint=(u,v,z,r,color)=>{
      const [x,y]=project(u,v,z),size=Math.hypot(...project(u+r,v,z).slice(0,2).map((x,i)=>x-project(u,v,z)[i]));
      c.fillStyle=color;c.beginPath();c.arc(x,y,Math.max(1,size,r*(high(1)-low(1))*.48),0,tau);c.fill();
    };
    if(bike){
      wheel(-.58,0,.31);wheel(.58,0,.31);
      line([[-.58,0,.31],[.28,0,.92],[.58,0,.31],[0,0,.31],[-.58,0,.31]],mint,3);
    }
    const w=clamp((high(1)-low(1))*.077,2,22);
    c.lineCap='round';
    for(const sign of [-1,1]){
      line([[0,sign*.09,.85],[sign*.1,sign*.12,.46],[sign*.19,sign*.15,.08]],'#e5ae67',w);
      line([[0,sign*.17,1.29],[0,sign*.26,1.04],[sign*.12,sign*.25,.81]],'#ffc57c',.72*w);
    }
    line([[0,0,.92],[0,0,1.25]],'#ffda97',w*2.5);
    joint(.015,0,1.59,.165,'#fff0d9');c.lineCap='butt';
    project=world;return;
  }
  const roof=focus?'#fff':ego?'#ebf3ff':signed?'#c5fff3':'#d6dee7';
  const paint=ego?'#739ffa':signed?'#6acac3':'#899aaa';
  const base=ego?'#3f68bc':signed?'#3b929c':'#657789';
  const shade=ego?'#263f76':signed?'#225268':'#344659';
  // The unsigned mesh is invariant to a half turn, including glass and trim.
  const h=truck?1.48:1;
  // A screen-space highlight follows the curvature of the main panels.
  const coat=c.createLinearGradient(low(0),low(1),high(0),high(1));
  coat.addColorStop(0,roof);coat.addColorStop(.37,paint);coat.addColorStop(.82,base);coat.addColorStop(1,paint);
  const canopy=c.createLinearGradient(low(0),low(1),low(0),high(1));
  canopy.addColorStop(0,'#486c87');canopy.addColorStop(.58,'#14293b');canopy.addColorStop(1,'#071321');
  function level(rear,front,w,z,curve){
    if(!signed){rear=(rear+1-front)/2;front=1-rear}
    return roundedBox((rear-.5)*L,(front-.5)*L,w*B,z*h,curve);
  }
  const rings=[
    level(.015,.984,.45,.18,.24),level(0,1,.486,.35,.25),
    level(.008,.995,.50,.69,.29),level(.025,.97,.493,.84,.30),
    level(.055,.94,.481,.95,.31),level(.105,.77,.466,1.00,.29),
    level(.212,.58,.395,1.49,.27),level(.245,.553,.365,1.54,.25)
  ];
  // Cull hidden panels using the camera in the vehicle's own coordinate frame.
  function visible(p,q,r){
    const a=q.map((v,i)=>v-p[i]),b=r.map((v,i)=>v-p[i]);
    return (a[1]*b[2]-a[2]*b[1])*(camX-p[0])+(a[2]*b[0]-a[0]*b[2])*(camY-p[1])+
           (a[0]*b[1]-a[1]*b[0])*(eye[2]-p[2])>0;
  }
  for(let i=1;i<rings.length;i++){
    const lo=rings[i-1],up=rings[i];
    for(let j=0;j<16;j++){
      const next=(j+1)%16;
      if(!visible(lo[j],lo[next],up[j]))continue;
      const side=j===3||j===11,back=j===15,front=j===7,corner=!(side||front||back);
      const material=[null,'#162538',side?base:corner?base:shade,side?paint:base,
        corner?coat:side?roof:paint,coat,corner?coat:canopy,roof][i];
      face([lo[j],lo[next],up[next],up[j]],material,material);
      if(i===6&&!corner){
        face([mix(lo[j],up[j],.7),mix(lo[next],up[next],.42),up[next],up[j]],'#8CCCE329');
        if(side)line([mix(lo[j],lo[next],.5),mix(up[j],up[next],.5)],shade,thin*1.3);
      }
    }
  }
  face(rings[7],roof,roof);
  if(ego){
    face(roundedBox(-.88,.11,.58,1.548,.14),canopy);
    line([[-.72,-.5,1.556],[-.13,.37,1.556],[.03,.56,1.556]],'#91b7ce3d',thin*.77);
  }
  if(Math.abs(camY)>B*.52){
    const flank=Math.sign(camY)*B*.504;
    for(const u of [-.302,.302])wheel(u*L,flank,truck?.48:.344);
    if(truck)wheel(-.14*L,flank,.48);
    if(signed)for(const sign of [-1,1]){
      const color=sign===1?'#e7fbff':'#ff7367';
      line([[sign*L*.422,flank,.79*h],[sign*L*.47,flank*.94,.76*h]],color,thin*2.3);
    }
    line([[-.41*L,flank,.26*h],[.41*L,flank,.26*h]],shade,thin);
    for(const u of [-.16,.13])line([[L*u-.09,flank,.815*h],[L*u+.09,flank,.815*h]],roof,thin);
  }
  if(truck){
    const offset=signed?-.135*L:0;
    const floor=roundedBox(offset-L*.32,offset+L*.32,.485*B,.95,.1);
    const top=floor.map(([u,v])=>[u,v,3.05]);
    floor.forEach((p,j)=>{
      const next=(j+1)%16;
      if(visible(p,floor[next],top[j]))face([p,floor[next],top[next],top[j]],base,paint);
    });
    face(top,roof);
  }
  if(signed){
    const front=camX>0,sign=front?1:-1,tip=L*.487*sign;
    if(Math.abs(camX)>L*.48){
      const lamp=front?'#ebfaff':'#ff675e';
      for(const side of [-1,1]){
        const strip=[[tip,B*side*.226,h*.772],[tip,B*side*.366,h*.772],[tip*.959,B*side*.432,h*.745]];
        c.shadowBlur=thin*4;c.shadowColor=lamp;
        line(strip,front?'#b0d9ff':'#a32944',thin*3.3);line(strip,lamp,thin*1.9);c.shadowBlur=0;
      }
      face([[tip,-.205,.41*h],[tip,.205,.41*h],[tip,.205,.551*h],[tip,-.205,.551*h]],'#d2dde4');
      if(!front)line([[tip,-.44,.696*h],[tip,.44,.696*h]],'#5c2843',thin);
    }
    if(!ego&&(labels||sideways||focus))line([[.5*L+.15,-.47,.07],[.5*L+.59,0,.07],[.5*L+.15,.47,.07]],focus?'white':mint,thin*1.7);
  }
  if(ego){
    for(const [side,k] of [[-1,0],[1,1]]){
      if(data.frames[index].blinkers?.[k]){
        const u=-L*.474;
        line([[u,side*.67,.89],[u,side*.9,.89]],'#ffb042',thin*3);
      }
      if(data.frames[index].blindspots?.[k])line([[-2.15,side*1.6],[-1,side*1.7],[0,side*1.6]],gold,thin*2);
    }
  }
  project=world;
}
function ribbon(path,w,color,height=0){
  if(path.length<2)return;
  const sides=sign=>path.map(([x,y],i)=>{
    const a=path[Math.max(0,i-1)],b=path[Math.min(path.length-1,i+1)],dx=b[0]-a[0],dy=b[1]-a[1];
    const t=w*sign/Math.max(.01,Math.hypot(dx,dy));
    return [x-dy*t,y+dx*t,height];
  });
  face([...sides(1),...sides(-1).reverse()],color);
}
function margin(path,travel,alpha,edge){
  c.save();c.globalAlpha=alpha;
  if(edge){
    ribbon(path,.24,'#6c93a859');
    for(let j=1;j<path.length;j++){
      const [x,y]=path[j-1],[u,v]=path[j];
      face([[x,y],[u,v],[u,v,.21],[x,y,.21]],'#6485a2');
    }
    line(path.map(([x,y])=>[x,y,.21]),'#add3e3',2.1);
  }else{
    for(let i=1;i<path.length;i++){
      const a=path[i-1],b=path[i],dx=b[0]-a[0];
      if(dx<=0)continue;
      for(let x=Math.floor((a[0]+travel)/7)*7-travel;x<b[0];x+=7){
        const lo=Math.max(x,a[0]),hi=Math.min(x+3.6,b[0]);
        if(hi>lo)ribbon([mix(a,b,(lo-a[0])/dx),mix(a,b,(hi-a[0])/dx)],.092,'#ddf0ff');
      }
    }
  }
  c.restore();
}
function roadway(f){
  const gradient=c.createLinearGradient(0,0,0,H);
  gradient.addColorStop(0,'#102031');gradient.addColorStop(.145,'#233e54');
  gradient.addColorStop(.45,'#142739');gradient.addColorStop(1,'#0b1520');
  c.fillStyle=gradient;c.fillRect(0,0,W,H);
  const d=f.travel||0;
  // Reference grid, independent of road markings. Subdivide for near-plane clipping in orbit.
  for(let i=-44;i<=44;i+=2){
    const pts=[];
    for(let x=-30;x<=94;x+=4)pts.push([x,i]);
    line(pts,'#aac2db1c',1.1);
  }
  for(let x=-32-d%2;x<94;x+=2){
    const pts=[];
    for(let i=-44;i<=44;i+=4)pts.push([x,i]);
    line(pts,'#aac2db1c',1.1);
  }
  streetLayer(f);
  const lanes=(smooth?f.lines:f.lanes)||[[],[]];
  const outer=(smooth?f.outerFit:f.outer)||[],edges=(smooth?f.edgesFit:f.edges)||[];
  const supported=entry=>entry&&entry[0]>.24&&entry[1].length>1;
  if(lanes[0].length&&lanes[1].length){
    face([...lanes[0],...lanes[1].slice().reverse()],'#3443579c');
    for(let i=0;i<2;i++)if(supported(outer[i])){
      face([...lanes[i],...outer[i][1].slice().reverse()],'#34465976');
    }
  }
  for(const [k,set] of [outer,edges].entries())for(const item of set){
    if(supported(item))margin(item[1],d,clamp((item[0]-.24)*3.8,.1,.95),k===1);
  }
  for(const path of lanes){
    if(path.length<2)continue;
    ribbon(path,.135,'#a0e6ff22');ribbon(path,.067,'#d7e9fa');
    line(path,'#e3f0fa',1.25);
  }
  if(f.path?.at(-1)?.[0]>1){
    const path=f.path.filter(p=>p[0]<55);
    ribbon(path,.945,'#4da7ff35');ribbon(path,.8,'#248dff6b');
    ribbon(path,.12,'#74d4ff6b');line(path,'#93e7ff',2);
  }
  const haze=c.createLinearGradient(0,0,0,H*.29);
  haze.addColorStop(0,'#0c1c2dfb');haze.addColorStop(.41,'#1e364cbd');haze.addColorStop(1,'#19354900');
  c.fillStyle=haze;c.fillRect(0,0,W,H*.29);
}
function world(f,objects){
  hits=[];view();roadway(f);
  const cars=objects.filter(o=>o[9]);
  const lead=recorded(f);
  if(lead?.gap>0&&lead.gap<65&&Number.isFinite(lead.right)){
    const x=lead.gap,y=lead.right;
    line([[x-.35,y-1.1,.06],[x,y-1.1,.06],[x,y+1.1,.06],[x-.35,y+1.1,.06]],gold,5);
  }
  if(!smooth)for(const o of cars){
    const [x,y,near,far]=o[9];line([[near,y],[far,y]],'#6be8cbab',6);
  }
  const shapes=[...cars,[0,2,1,0,0,0,0,'',true,[-.65,0]]];
  const depth=o=>project(...o[9].slice(0,2))[2];
  for(const o of shapes.sort((a,b)=>depth(b)-depth(a))){
    c.globalAlpha=(o[10]??1)*(o[11]?.52:1);
    // A missing fit can mark a short gap, but never fabricate a signed heading.
    let pose=f.headings[o[0]];
    if(!pose&&o[1]===2&&(o[5]-o[3])*1928>2.15*(o[6]-o[4])*1208)pose=[90,'axis'];
    vehicle(o,pose,o[0]===selected(),isRider(o,f));c.globalAlpha=1;
  }
  for(const [id,x,y] of f.contacts||[]){
    const [a,b,z]=project(x,y,.24);
    if(z<2)continue;
    const r=clamp(H*.012,7,16);
    c.beginPath();c.moveTo(a,b-r);c.lineTo(a+r,b);c.lineTo(a,b+r);c.lineTo(a-r,b);c.closePath();
    c.strokeStyle='#211831';c.lineWidth=6;c.stroke();c.strokeStyle=violet;c.lineWidth=3;c.stroke();
  }
  const slots=[],font=clamp(H*.026,18,29);
  for(const hit of hits.slice().reverse().sort((a,b)=>Number(b.obj[0]===selected())-Number(a.obj[0]===selected()))){
    const o=hit.obj,id=o[0],focus=id===selected(),[x,y]=hit.projected;
    if((!labels&&!focus)||x<0||x>W||y<0||y>H||o[11]||(o[10]??1)<.55)continue;
    const title=(id===f.study?.car?'Ahead? ':isRider(o,f)?'Rider? ':o[1]===0?'Person? ':o[1]===1?'Bike? ':o[1]===7?'Truck ':'#')+trackName(id)+(f.headings[id]?.[0]===90&&hit.signed?' →':f.headings[id]?.[0]===-90?' ←':'');
    const w=font*(.62*title.length+1);
    let px=clamp(x-w/2,3,W-w-4);
    let py=hit.top-font-16;
    while(slots.some(([u,v,width])=>px<u+width&&px+w>u&&Math.abs(py-v)<font+12))py-=font+13;
    if(py<4||py<H*.14&&x>W*.25&&x<W*.75&&f.objects.some(o=>o[1]===9)){
      if(![0,1].includes(o[1]))continue;
      px=x>W*.5?Math.min(W-w-5,hit.right+.035*W):Math.max(5,hit.left-w-.035*W);
      py=Math.max(.15*H,hit.top);
      while(slots.some(([u,v,width])=>px<u+width&&px+w>u&&Math.abs(py-v)<font+12))py+=font+13;
      if(py>H-font-12)continue;
    }
    slots.push([px,py,w]);hit.tag=[px,py,w,font+10];
    if(py>=hit.top)line2D(px<x?px+w:px,py+font*.5+4,x,hit.top);
    else if(py<hit.top-font-18)line2D(px+w/2,py+font+8,x,hit.top);
    label(c,title,px,py,focus?'#061920':o[1]===0?gold:hit.signed?mint:'#c8d6e3',focus?'#f0faff':'#08131ee0',font);
  }
  distanceMarks(slots);
}
function line2D(x,y,u,v){
  c.beginPath();c.strokeStyle='#b4cad575';c.lineWidth=1;c.moveTo(x,y);c.lineTo(u,v);c.stroke();
}
// Map branches come from the recorded road graph. Width is illustrative.
// Keep these quiet and distinct from camera-derived lane paint.
function streetLayer(f){
  if(!streets||!f.junctions)return;
  const center=x=>{
    const path=f.path||[];
    for(let i=1;i<path.length;i++){
      const a=path[i-1],b=path[i];
      if(x<=b[0])return a[1]+(b[1]-a[1])*clamp((x-a[0])/Math.max(.01,b[0]-a[0]),0,1);
    }
    return path.at(-1)?.[1]||0;
  };
  for(const [x,arms] of f.junctions){
    if(x<0||x>85)continue;
    const y=center(x),slope=Math.atan2(center(x+2)-center(Math.max(0,x-2)),4);
    for(const [angle,lanes] of arms){
      const a=angle*rad+slope,dx=Math.cos(a),dy=Math.sin(a),w=clamp((lanes||2)*1.63,2.7,10);
      const at=(u,v)=>[x+u*dx-v*dy,y+u*dy+v*dx];
      for(let i=0;i<45;i+=3){
        face([at(i,-w),at(i,w),at(i+3,w),at(i+3,-w)],'#42596e92');
        if(i<3)continue;
        for(const side of [1,-1]){
          line([at(i,w*side),at(i+3,w*side)],'#94c8dc92',2);
          if(lanes>=4&&i%6)line([at(i,w*.5*side),at(i+3,w*.5*side)],'#a3c9dc96',1.6);
        }
        if(lanes>=2)line([at(i,0),at(i+3,0)],'#ffce7970',2);
      }
    }
  }
}
function distanceMarks(slots){
  if(!labels)return;
  const size=clamp(H*.0195,17,26),w=3.75*size;
  let last=Infinity;
  for(let i=10;i<=50;i+=10){
    const [a,b,z]=project(i,-9.6),x=a-w,y=b-size/2;
    if(z<3||x<8||x+w>W||y<H*.155||y>H*.88||Math.abs(y-last)<size*1.65)continue;
    if(hits.some(h=>x+w+7>h.left&&x<h.right+7&&y+size+10>h.top&&y<h.bottom+7))continue;
    if(slots.some(([u,v,width])=>x+w+5>u&&x<u+width+5&&Math.abs(y-v)<1.8*size))continue;
    last=y;label(c,i+' m',x,y,'#95aebe','#10223485',size);
  }
}
const timelines={};
function buildLines(){
  for(const id of lightIDs){
    const line=document.createElement('canvas');line.width=lastIndex+1;line.height=15;
    const ctx=line.getContext('2d');ctx.fillStyle='#263645';ctx.fillRect(0,0,line.width,15);
    data.frames.forEach((f,i)=>{const light=source(f).find(o=>o[0]===id&&o[1]===9&&active(o));
      if(light){ctx.fillStyle=colors[light[7]];ctx.fillRect(i,0,1,15)}});
    timelines[id]=line;
  }
}
const evidence={sweep:'both box edges moved',axis:'shape only',cross:'lateral motion',head:'paired white lights',tail:'paired red lights',end:'red at one end',motion:'track motion'};
// Compare unfiltered detector evidence with motion captured during the drive.
const reviewPlots=[];
function prepareReview(){
  if(!['walk','rider','turn'].includes(clip))return;
  $('review').hidden=false;
  const hasPlan=data.frames.some(f=>f.plan);
  $('requestKey').hidden=!hasPlan;$('holdNote').hidden=!hasPlan;
  $('reviewNote').textContent={
    walk:'The sedan hides the walkers before they reappear on its left. The recorded planner was already slowing for traffic.',
    rider:'The rider and bike can produce two boxes for one road user. A paired estimate uses the person track while the bike is visible.',
    turn:'Watch the right edge beside the open minivan door. The person stays beside the van.'
  }[clip];
  const plots=[$('observations'),$('acceleration')];
  for(const el of plots){
    el.width=lastIndex+1;
    const copy=document.createElement('canvas');copy.width=el.width;copy.height=el.height;
    const ctx=copy.getContext('2d');
    ctx.fillStyle='#1f2d3b';ctx.fillRect(0,0,copy.width,copy.height);
    reviewPlots.push([el.getContext('2d'),copy]);
  }
  const boxes=reviewPlots[0][1].getContext('2d'),motion=reviewPlots[1][1].getContext('2d');
  data.frames.forEach((f,i)=>{
    const n=f.objects.filter(o=>o[1]===0).length;
    if(n){
      boxes.fillStyle=gold;const h=Math.min(2,n)*8;boxes.fillRect(i,16-h,1,h);
    }
    if(f.objects.some(o=>o[1]===1)){boxes.fillStyle=ice;boxes.fillRect(i,17,1,6)}
  });
  // Measured acceleration and the recorded request share the same scale.
  const limit=Math.ceil(Math.max(1,...data.frames.flatMap(f=>[Math.abs(f.accel??0),Math.abs(f.plan?.request??0)])));
  const h=motion.canvas.height/2;
  motion.fillStyle='#53687d';motion.fillRect(0,h,motion.canvas.width,1);
  $('scale').textContent='±'+limit+' m/s²';
  function trace(read,color){
    let last=null;
    motion.beginPath();motion.lineWidth=2.5;motion.strokeStyle=color;
    for(const f of data.frames){
      const y=read(f);
      if(y==null||f.sample==null||last===f.sample)continue;
      if(last===null||f.sample-last>6)motion.moveTo(f.sample,h-y*(h-2)/limit);
      else motion.lineTo(f.sample,h-y*(h-2)/limit);
      last=f.sample;
    }
    motion.stroke();
  }
  if(hasPlan)trace(f=>f.plan?.request,'#cca6ff');
  trace(f=>f.accel,mint);
}
function drawReview(f){
  if(!reviewPlots.length)return;
  for(const [ctx,plot] of reviewPlots){
    ctx.drawImage(plot,0,0);
    ctx.fillStyle='#fff';ctx.fillRect(index,0,2,plot.height);
  }
  const count=k=>f.objects.filter(o=>o[1]===k).length;
  $('counts').textContent='Person × '+count(0)+'   ·   Bike × '+count(1);
  $('measured').textContent='Measured '+(f.accel==null?'—':f.accel.toFixed(2)+' m/s²');
  $('requestKey').textContent='Requested '+(f.plan?f.plan.request.toFixed(2)+' m/s²':'—');
  $('pedals').textContent=f.brake==null?'Brake pedal unknown':'Brake pedal '+(f.brake?'down':'released');
  $('assist').textContent=f.assist==null?'Speed control unknown':'Speed control '+(f.assist?'on':'off');
  $('plan').textContent=f.plan?'Plan '+f.plan.source+(f.plan.stop?' · Stop flag':'')+(f.plan.standstill?' · Standstill':''):'';
}

function detail(obj,f){
  if(!obj)return 'Select a 3D figure or a camera box to inspect it.';
  const [id,kind]=obj,p=f.headings[id];
  let s=names[kind]+' #'+trackName(id)+' · '+obj[2].toFixed(2);
  if(isRider(obj,f))s='Possible rider · person #'+trackName(id)+' + bike #'+trackName(paired(obj,f));
  if(!obj[9])return s+' · camera only';
  s+=' · ~'+obj[9][0].toFixed(1)+' m ahead';
  if(obj[11])return s+' · interpolated position';
  if(isRider(obj,f))return s;
  if(!p)return s+([2,5,7].includes(kind)?' · facing unknown':' · candidate');
  const [a,cue,ratio]=p;
  const face=cue==='axis'?(a===90?'side-on':'aligned')+', front unknown':
    Math.abs(a)===90?(a>0?'faces right':'faces left'):Math.cos(a*rad)<0?'faces us':'faces away';
  return s+' · '+face+' · '+evidence[cue]+' · '+ratio.toFixed(1)+'∶1';
}
// The camera estimate is independent of the recorded lead. Report both
// even when one is missing. Never interpret an empty image as clearance.
const recorded=f=>f.study?f.study.lead:f;
const timing=i=>i===index?'This frame':((index-i)*50)+' ms earlier';
const comparePlots=[];
function prepareContext(){
  if(!data.frames.some(f=>f.study))return;
  for(const id of ['contextBar','comparisons','boost'])$(id).hidden=false;
  for(const id of ['imageLine','logLine','addedLine']){
    const el=$(id),copy=document.createElement('canvas');
    el.width=copy.width=data.frames.length;copy.height=el.height;
    const ink=copy.getContext('2d');
    ink.fillStyle='#23303e';ink.fillRect(0,0,copy.width,copy.height);
    comparePlots.push([el.getContext('2d'),copy,ink]);
  }
  const [cam,log,added]=comparePlots.map(p=>p[2]);
  data.frames.forEach(({study:s},i)=>{
    if(!s)return;
    if(s.car){cam.fillStyle=mint;cam.fillRect(i,0,1,14)}
    if(s.lead?.gap>0){log.fillStyle=s.lead.source==='model'?ice:gold;log.fillRect(i,0,1,14)}
    if(!s.lead){log.fillStyle='#7d8596';log.fillRect(i,5,1,4)}
    if(s.raw.length){added.fillStyle=violet;added.fillRect(i,0,1,14)}
  });
}
function peopleSummary(observation,s){
  const p=observation.people;
  const close=p.some(o=>o.order==='closer'), overlaps=p.some(o=>o.side==='overlap');
  const beyond=p.length&&p.every(o=>o.order==='beyond');
  const sameSide=p.length&&p.every(o=>o.side===p[0].side&&o.cue===p[0].cue);
  const side=sameSide&&['left','right'].includes(p[0].side)?
    (p[0].side==='right'?'Right':'Left')+' of '+p[0].cue:'';
  const sight=p.some(o=>o.toward)?'Moving toward car edge in image':'';
  const nearest=Math.min(...p.map(o=>o.x??Infinity));
  const range=Number.isFinite(nearest)?'~'+nearest.toFixed(1)+' m ahead':'Depth uncertain';
  if(close)return ['Closer than the car',overlaps?'Possible path overlap':side||'Lateral position uncertain'];
  if(overlaps)return ['Possible '+p.find(o=>o.side==='overlap').cue+' overlap',beyond?'Beyond the vehicle':range];
  if(observation.lost)return ['Lost at vehicle edge','Last seen '+(observation.lost/20).toFixed(1)+' s ago · position unknown'];
  if(!p.length)return ['No stable person box','Visibility unknown'];
  if(p.every(o=>s.uncertain.includes(o.id)))return ['Uncertain person box','Overlaps a vehicle · depth unknown'];
  if(beyond)return [p.length+' beyond vehicle'+(side?' · '+side.toLowerCase():''),sight||range];
  if(p.some(o=>o.order==='hidden'))return ['View partly blocked','Depth order uncertain'];
  return [side||'Position uncertain',range+(s.car?' · order uncertain':'')];
}
function showContext(f){
  const s=f.study;
  if(!s)return;
  const q=s.lead;
  $('visual').textContent=s.car?'#'+s.car+' · ~'+s.distance.toFixed(1)+' m':'No candidate';
  $('vehicleCue').textContent={path:'On model path',lane:'Near lane center',center:'Centered in image'}[s.cue]||
    (s.reference==null?'Road data unavailable':'No reliable car match');
  $('logged').textContent=!q?'Unknown':q.source==='none'?'No primary lead':
    (q.source==='radar'?'Radar':'Model')+' · '+q.gap.toFixed(2)+' m';
  const note={both:'Approx. match',different:'Positions differ',record:'Log only',camera:'Image only',
              empty:'No target reported',unknown:'No paired sample'}[s.agreement];
  $('leadCue').textContent=note+(s.sample==null?'':' · '+timing(s.sample));
  const [main,detail]=peopleSummary(boost?s.detail:s.full,s);
  $('relation').textContent=main;$('relationCue').textContent=detail;
  for(const [ctx,copy] of comparePlots){
    ctx.drawImage(copy,0,0);
    ctx.fillStyle='white';ctx.fillRect(index,0,2,copy.height);
  }
}
$('boost').onclick=()=>{
  boost=!boost;pressed('boost',boost);
  $('boost').textContent=boost?'Pi detail ✓':'Pi detail';
  if(locked<0)locked=null;
  hover=null;draw(index);
};

function draw(i){
  if(!data||v.seeking)return;
  index=clamp(i,0,lastIndex);const f=data.frames[index],objects=source(f).filter(active);
  if(stage.dataset.layout!=='solo'&&!b.canvas.hidden)camera(objects,f);
  world(f,objects);
  $('status').textContent='';
  $('speed').textContent=f.speed==null?'—':Math.max(0,f.speed).toFixed(1);
  $('limit').hidden=!f.limit;$('limit').textContent=f.limit||'';
  const lead=recorded(f);
  $('gap').textContent=lead?.gap>0?'LEAD '+lead.gap.toFixed(1)+' m':'';
  $('state').textContent=smooth?'3D · REPLAY':'RAW · REPLAY';
  $('geo').textContent=objects.filter(o=>o[9]).length+' estimates  ·  '+(f.sample==null?'Road sample unavailable':'Road sample '+(f.sample-index>=0?'+':'')+(f.sample-index)*50+' ms');
  $('frame').textContent='FRAME '+String(index).padStart(4,'0')+' / '+lastIndex;
  $('time').textContent=(index/20).toFixed(2)+' / '+end.toFixed(2)+' s';
  $('seek').value=index;
  $('source').textContent=objects.filter(o=>!o[11]).length+' boxes  ·  '+(confirmTwo?'Consecutive matches only':smooth?'Stable tracks':'Detector score ≥ 0.25')+'  ·  Source frame '+(data.base+index);
  for(const id in timelines){
    const ctx=$('tl'+lightIDs.indexOf(Number(id))).getContext('2d');
    ctx.drawImage(timelines[id],0,0);ctx.fillStyle='white';ctx.fillRect(index,0,3,15);
  }
  const lights=$('lights'),signals=$('signals');
  lights.replaceChildren();signals.replaceChildren();
  for(const o of objects.filter(o=>o[1]===9).sort((a,b)=>a[3]-b[3])){
    const span=document.createElement('span');span.style.color=colors[o[7]];
    span.textContent='#'+o[0]+' '+words[o[7]];lights.append(span);
    const dot=document.createElement('span');dot.style.color=colors[o[7]];
    dot.append(document.createElement('i'),labels?'#'+o[0]:words[o[7]][0]);
    dot.setAttribute('aria-label',span.textContent);signals.append(dot);
  }
  if(!lights.children.length)lights.textContent='No light observation';
  $('explain').textContent=confirmTwo?'Two consecutive frames must agree on ID, class and color. Missing evidence clears the result.':clip!=='night'?'Colors are sampled independently.':'The camera shows a green left arrow beside red lights at 27.85 s.';
  const obj=objects.find(o=>o[0]===selected());
  $('inspect').textContent=detail(obj||objects.find(o=>o[1]===0&&o[9])||objects.find(o=>f.headings[o[0]]&&o[9]),f);
  showContext(f);drawReview(f);
  $('probe').hidden=!obj;
  if(obj)$('probe').textContent=detail(obj,f);
}
function go(i){
  if(!data||!v.readyState)return;
  v.pause();v.currentTime=(clamp(i,0,lastIndex)+.05)/20;
}
const pressed=(id,value)=>$(id).setAttribute('aria-pressed',String(value));
const layouts=['solo','split','inset'],views=['follow','top','angle'];
function layout(id){
  stage.dataset.layout=id;
  for(const name of layouts)pressed(name,name===id);
  for(const a of $('clips').children)a.href='?clip='+a.dataset.clip+'&view='+id;
  if(!window.embedded){
    const url=new URL(location.href);url.searchParams.set('view',id);history.replaceState(null,'',url);
  }
  resize();
}
for(const id of layouts)$(id).onclick=()=>layout(id);
function modeSet(id){
  mode=id;theta=id==='angle'?-.56:0;tilt=.625;zoom=1;
  for(const name of views)pressed(name,name===id);
  draw(index);
}
for(const id of views)$(id).onclick=()=>modeSet(id);
function expand(on){
  stage.classList.toggle('expanded',on);pressed('expand',on);
  $('expand').textContent=on?'Exit full screen':'Full screen';
  resize();
}
$('expand').onclick=async()=>{
  const on=!stage.classList.contains('expanded');
  expand(on);
  try{
    if(on&&stage.requestFullscreen)await stage.requestFullscreen();
    if(!on&&document.fullscreenElement)await document.exitFullscreen();
  }catch{ /* Keep the fixed viewport when native fullscreen is unavailable. */ }
};
document.addEventListener('fullscreenchange',()=>expand(document.fullscreenElement===stage));
$('smooth').onclick=()=>{
  smooth=!smooth;pressed('smooth',smooth);$('smooth').textContent=smooth?'Smooth ✓':'Smooth off';
  buildLines();draw(index);
};
$('streets').onclick=()=>{streets=!streets;pressed('streets',streets);draw(index)};
$('overlay').onclick=()=>{
  b.canvas.hidden=!b.canvas.hidden;
  b.canvas.style.display=b.canvas.hidden?'none':'block';
  $('overlay').textContent=b.canvas.hidden?'Show boxes':'Hide boxes';
  pressed('overlay',!b.canvas.hidden);hover=null;draw(index);
};
$('labels').onclick=()=>{labels=!labels;pressed('labels',labels);draw(index)};
for(const id of ['raw','two'])$(id).onclick=()=>{
  confirmTwo=id==='two';pressed('raw',!confirmTwo);pressed('two',confirmTwo);buildLines();draw(index);
};
function zoomBy(scale){zoom=clamp(zoom*scale,.65,2.35);draw(index)}
$('plus').onclick=()=>zoomBy(1.15);$('minus').onclick=()=>zoomBy(1/1.15);
function at(e){
  if(!data)return null;
  const rect=e.target.getBoundingClientRect(),x=(e.clientX-rect.left)/rect.width,y=(e.clientY-rect.top)/rect.height;
  if(e.target===b.canvas){
    return source(data.frames[index]).filter(o=>!o[11]&&active(o)&&o[3]<=x&&o[5]>=x&&o[4]<=y&&o[6]>=y)
      .sort((a,b)=>(a[5]-a[3])-(b[5]-b[3]))[0]?.[0]??null;
  }
  return hits.slice().reverse().find(h=>{
    const [a,b,w,t]=h.tag||[];
    return x*W>a&&x*W<a+w&&y*H>b&&y*H<b+t||x*W>h.left-5&&x*W<h.right+5&&y*H>h.top-5&&y*H<h.bottom+5;
  })?.obj[0]??null;
}
c.canvas.onpointerdown=e=>{
  drag={x:e.clientX,y:e.clientY,a:theta,p:tilt,moved:false};c.canvas.setPointerCapture(e.pointerId);
};
for(const canvas of [b.canvas,c.canvas]){
  canvas.onpointermove=e=>{
    if(drag){
      const dx=e.clientX-drag.x,dy=e.clientY-drag.y;
      if(Math.hypot(dx,dy)<5&&!drag.moved)return;
      drag.moved=true;hover=null;mode='angle';
      for(const name of views)pressed(name,name===mode);
      theta=drag.a+dx*.006;tilt=clamp(drag.p+dy*.004,.28,1.48);draw(index);
    }else if(e.pointerType!=='touch'){
      const id=at(e);
      if(hover!==id){hover=id;draw(index)}
    }
  };
  canvas.onpointerup=e=>{
    if(!drag?.moved){const id=at(e);locked=locked===id?null:id;hover=null;draw(index)}
    drag=null;
  };
  canvas.onlostpointercapture=()=>drag=null;
  canvas.onpointerleave=()=>{if(hover!=null){hover=null;draw(index)}};
}
$('seek').oninput=e=>go(Number(e.target.value));
for(const el of document.querySelectorAll('.timeline canvas'))el.onclick=e=>go(Math.floor((lastIndex+1)*e.offsetX/el.clientWidth));
$('prev').onclick=()=>go(index-1);$('next').onclick=()=>go(index+1);
$('play').onclick=()=>v.paused?v.play():v.pause();
// Labels stay on the presented camera frame. Only 3D display coordinates
// interpolate toward the next observation. The video is the playback clock.
let animation;
function animate(){
  if(v.paused)return;
  if(data&&!v.seeking){
    const frame=v.currentTime*20;
    if(stage.dataset.layout==='solo'||!v.requestVideoFrameCallback){
      const nextIndex=clamp(Math.floor(frame),0,lastIndex);
      if(nextIndex!==index)draw(nextIndex);
    }
    if(smooth&&index<lastIndex){
      const t=clamp(frame-index,0,1);
      const f=data.frames[index],next=data.frames[index+1];
      const targets=source(next);
      const objects=source(f).filter(active).map(o=>{
        if(!o[9])return o;
        const other=targets.find(n=>n[0]===o[0]&&n[1]===o[1]&&n[9]);
        if(!other)return o;
        const item=o.slice();item[9]=mix(o[9],other[9],t);
        item[10]=o[10]+t*(other[10]-o[10]);return item;
      });
      const scene={...f,travel:f.travel+(next.travel-f.travel)*t};
      scene.contacts=(f.contacts||[]).map(p=>{
        const q=next.contacts?.find(o=>o[0]===p[0]);
        return q&&Math.hypot(q[1]-p[1],q[2]-p[2])<6?mix(p,q,t):p;
      });
      world(scene,objects);
    }
  }
  animation=requestAnimationFrame(animate);
}
v.onplay=()=>{$('play').textContent='Ⅱ Pause';cancelAnimationFrame(animation);animation=requestAnimationFrame(animate)};
v.onpause=()=>{
  $('play').textContent='▶ Play';cancelAnimationFrame(animation);
  if(!v.seeking)draw(Math.floor(v.currentTime*20+.001));
};
$('rate').onchange=e=>v.playbackRate=Number(e.target.value);
v.onseeking=()=>{b.clearRect(0,0,b.canvas.width,b.canvas.height);c.clearRect(0,0,W,H)};
v.onseeked=()=>draw(Math.floor(v.currentTime*20+.001));
v.onerror=()=>$('status').textContent='Camera recording could not be loaded.';
document.addEventListener('keydown',e=>{
  if(e.key==='Escape'&&stage.classList.contains('expanded')&&!document.fullscreenElement)expand(false);
  if(e.target.matches('input,button,select'))return;
  if(e.code==='Space'){e.preventDefault();$('play').click()}
  if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();go(index+(e.key==='ArrowLeft'?-1:1))}
});
function ready(d){
  data=d;lastIndex=d.frames.length-1;end=(lastIndex+1)/20;
  prepareContext();prepareReview();
  $('seek').max=lastIndex;$('count').textContent=lastIndex+1;
  const counts={};
  for(const f of d.frames)for(const o of f.objects)if(o[1]===9)counts[o[0]]=(counts[o[0]]||0)+1;
  lightIDs=clip==='night'?[150,106,231]:Object.keys(counts).sort((a,b)=>counts[b]-counts[a]).slice(0,3).map(Number);
  for(let i=0;i<3;i++){
    const el=$('tl'+i);el.width=lastIndex+1;
    if(i>=lightIDs.length)el.parentElement.style.display='none';
    else el.previousElementSibling.textContent='Light '+lightIDs[i];
  }
  document.querySelector('.markers').replaceChildren();
  for(const [t,name] of markers){
    const btn=document.createElement('button'),stamp=document.createElement('b');
    stamp.textContent=(t/20).toFixed(2)+' s';btn.dataset.go=t;btn.append(stamp,name);
    $('jump').add(new Option(name,t));
    btn.onclick=()=>go(t);document.querySelector('.markers').append(btn);
  }
  $('jump').onchange=e=>{if(e.target.value)go(+e.target.value);e.target.selectedIndex=0};
  buildLines();
  for(const band of ['0–10','10–30','30+']){
    const st=d.stats[band];if(!st)continue;
    const row=$('bins').insertRow();
    for(const cell of [band+' mph',st.frames,st.projected,st.lights,st.color,st.confirmed])row.insertCell().textContent=cell;
  }
  const start=params.has('frame')&&Number.isInteger(+params.get('frame'))?+params.get('frame'):initial;
  if(v.readyState)go(start);else v.onloadedmetadata=()=>go(start);
  if(v.requestVideoFrameCallback){
    function tick(t,meta){
      if(!v.paused&&stage.dataset.layout!=='solo')draw(Math.round(meta.mediaTime*20));
      v.requestVideoFrameCallback(tick);
    }
    v.requestVideoFrameCallback(tick);
  }
}
new ResizeObserver(resize).observe($('model'));
layout(layouts.includes(params.get('view'))?params.get('view'):'split');
if(views.includes(params.get('pose')))modeSet(params.get('pose'));
if(window.embedded){$('download').hidden=true;ready(window.embedded)}
else{
  const base='/'+clip+'/';
  v.src=base+'view.mp4';$('download').href=base+'replay.html';$('download').download='Apex-'+clip+'.html';
  fetch(base+'drive.json').then(r=>r.json()).then(ready).catch(()=>$('status').textContent='Could not load replay data.');
}
