'use strict';
// WebGL2 scene for the recorded drive. Vehicle poses are in world coordinates.
const $=n=>document.getElementById(n),v=$('cam'),canvas=$('world'),stage=$('stage');
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x)),blend=(a,b,t)=>a+(b-a)*t,wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
let W,H,zoom=1,theta=0,tilt=.427,overhead=false,driver=false,drag;
let showSurvey=true;
let frames=[],index=0,playing=false,clip='',from=0,until=0,clock=0;
const data={frames};
const gl=canvas.getContext('webgl2',{antialias:true,alpha:false});
if(!gl)$('message').textContent='This browser cannot show 3D. WebGL 2 is needed.';
const VS=`#version 300 es
in vec3 p;in vec3 n;in vec4 c;in float g;uniform mat4 vp;uniform mat4 m;uniform vec3 tint;uniform float lamp;
out vec3 P,N;out vec4 C;out float K;
void main(){vec4 w=m*vec4(p,1.);P=w.xyz;N=mat3(m)*n;K=g;
 C=g<.5?c:g<1.5?vec4(c.rgb*tint,c.a):vec4(mix(vec3(.16,.2,.25),c.rgb,lamp),c.a);gl_Position=vp*w;}`;
const FS=`#version 300 es
precision highp float;in vec3 P,N;in vec4 C;in float K;uniform vec3 eye;uniform float alpha,flat_,lamp;out vec4 o;
const vec3 fog=vec3(.058,.1,.145);
void main(){vec3 k=C.rgb;float a=C.a;
 if(flat_<.5){vec3 n=normalize(N),e=normalize(eye-P),l=normalize(vec3(-.45,-.35,.9));if(dot(n,e)<0.)n=-n;
  float d=max(dot(n,l),0.),s=pow(max(dot(n,normalize(l+e)),0.),K<.5?90.:46.),f=pow(1.-max(dot(n,e),0.),3.);
  vec3 sky=mix(vec3(.30,.35,.42),vec3(.80,.90,1.),n.z*.5+.5);
  k=k*(sky*.62+d*.62)+s*(K<.5?.5:.32)+f*vec3(.20,.28,.36);if(K>1.5)k=mix(k,C.rgb*1.25,lamp);}
 float q=length(P.xy-eye.xy);float h=smoothstep(46.,88.,q);if(flat_>.5)a*=1.-h;else k=mix(k,fog,h*.85);
 o=vec4(k,a*alpha);}`;
function program(a,b){const p=gl.createProgram();for(const [t,s] of [[gl.VERTEX_SHADER,a],[gl.FRAGMENT_SHADER,b]]){const q=gl.createShader(t);gl.shaderSource(q,s);gl.compileShader(q);if(!gl.getShaderParameter(q,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(q));gl.attachShader(p,q)}
 ['p','n','c','g'].forEach((x,i)=>gl.bindAttribLocation(p,i,x));gl.linkProgram(p);return p}
const prog=program(VS,FS),U={};for(const k of ['vp','m','tint','lamp','eye','alpha','flat_'])U[k]=gl.getUniformLocation(prog,k);
// Road surface: world-fixed cells labelled by the camera models, with memory. R surface, G paint, B pavement or verge.
const TILE=224,CELL=.25;
const SV=`#version 300 es
in vec3 p;uniform mat4 vp;uniform vec3 ego;out vec2 w;out vec3 P;
void main(){P=p;float c=cos(ego.z),s=sin(ego.z);w=ego.xy+vec2(p.x*c-p.y*s,p.x*s+p.y*c);gl_Position=vp*vec4(p,1.);}`;
const SF=`#version 300 es
precision highp float;in vec2 w;in vec3 P;uniform sampler2D a,b;uniform vec2 oa,ob;uniform float t,day;uniform vec3 eye;out vec4 o;
vec3 tap(sampler2D s,vec2 c,vec2 d){vec2 q=(c+d-.0)/${TILE}.;if(min(q.x,q.y)<.004||max(q.x,q.y)>.996)return vec3(0.,0.,0.);vec3 v=texture(s,q.yx).rgb;return vec3(v.r*2.-1.,v.g,v.b*2.-1.);}
vec3 both(vec2 d){vec2 c=w/${CELL}+d;vec3 x=tap(a,c-oa,vec2(0.)),y=tap(b,c-ob,vec2(0.));return mix(x,y,t);}
void main(){vec3 m=both(vec2(0.)),n=both(vec2(1.3,0.)),e=both(vec2(-1.3,0.)),f=both(vec2(0.,1.3)),g=both(vec2(0.,-1.3));
 vec3 s=m*.36+(n+e+f+g)*.16;vec4 z=vec4(n.r,e.r,f.r,g.r);if(day>.5)z=max(z,vec4(n.b,e.b,f.b,g.b));float mid=day>.5?max(s.r,s.b):s.r,hi=max(max(z.x,z.y),max(z.z,z.w)),lo=min(min(z.x,z.y),min(z.z,z.w));
 float road=smoothstep(.04,.34,s.r),other=day*smoothstep(.1,.5,s.b)*(1.-road),verge=day*smoothstep(.1,.5,-s.b)*(1.-road);
 float edge=smoothstep(.10,.34,hi)*smoothstep(.10,.34,-lo)*(1.-smoothstep(.08,.42,abs(mid)));
 float paint=smoothstep(.30,.62,m.g*.6+s.g*.4)*max(road,other);
 vec3 k=vec3(0.);float al=0.;
 k=mix(k,vec3(.085,.17,.135),verge);al=max(al,verge*.8);
 k=mix(k,vec3(.13,.175,.22),other);al=max(al,other*.9);
 k=mix(k,vec3(.165,.262,.315),road);al=max(al,road*.96);
 k=mix(k,vec3(.72,.82,.88),paint*.62);
 k=mix(k,vec3(.43,.93,.82),edge*.85);al=max(al,edge*.9);
 float q=length(P.xy-eye.xy);o=vec4(k,al*(1.-smoothstep(40.,64.,q))*smoothstep(-15.,-9.,P.x)*(1.-smoothstep(33.,42.,P.x)));}`;
const surf=(()=>{const p=gl.createProgram();for(const [t,c] of [[gl.VERTEX_SHADER,SV],[gl.FRAGMENT_SHADER,SF]]){const q=gl.createShader(t);gl.shaderSource(q,c);gl.compileShader(q);if(!gl.getShaderParameter(q,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(q));gl.attachShader(p,q)}
 gl.bindAttribLocation(p,0,'p');gl.linkProgram(p);const u={};for(const k of ['vp','ego','a','b','oa','ob','t','day','eye'])u[k]=gl.getUniformLocation(p,k);
 const vao=gl.createVertexArray(),buf=gl.createBuffer();gl.bindVertexArray(vao);gl.bindBuffer(gl.ARRAY_BUFFER,buf);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array([-16,-30,.003,50,-30,.003,50,30,.003,-16,-30,.003,50,30,.003,-16,30,.003]),gl.STATIC_DRAW);gl.enableVertexAttribArray(0);gl.vertexAttribPointer(0,3,gl.FLOAT,false,0,0);
 const tex=[0,1].map(()=>{const x=gl.createTexture();gl.bindTexture(gl.TEXTURE_2D,x);for(const [k,v] of [[gl.TEXTURE_MIN_FILTER,gl.LINEAR],[gl.TEXTURE_MAG_FILTER,gl.LINEAR],[gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE],[gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE]])gl.texParameteri(gl.TEXTURE_2D,k,v);return{x,f:null}});return{p,u,vao,tex}})();
const surfBuf=new Uint8Array(TILE*TILE*3);
function surfaceTexture(f,keep){ // reuse a texture that already holds this update
 let s=surf.tex.find(x=>x.f===f);if(s)return s;s=surf.tex.find(x=>x.f!==keep);const n=TILE*TILE,b=f.sb;
 for(let i=0;i<n;i++){const v=b[i];surfBuf[i*3]=((v&15)-1)*255/14;surfBuf[i*3+1]=(v>>4)*17;surfBuf[i*3+2]=b.length>n?((b[n+i]&15)-1)*255/14:127}
 gl.bindTexture(gl.TEXTURE_2D,s.x);gl.pixelStorei(gl.UNPACK_ALIGNMENT,1);gl.texImage2D(gl.TEXTURE_2D,0,gl.RGB8,TILE,TILE,0,gl.RGB,gl.UNSIGNED_BYTE,surfBuf);s.f=f;return s}
function drawSurface(f,n,t,ego,vp){if(!f.sb||!n.sb)return;const A=surfaceTexture(f,n),B=surfaceTexture(n,f),u=surf.u;gl.useProgram(surf.p);gl.uniformMatrix4fv(u.vp,false,vp);gl.uniform3fv(u.ego,ego);gl.uniform3fv(u.eye,eye);
 gl.uniform2f(u.oa,f.s[0],f.s[1]);gl.uniform2f(u.ob,n.s[0],n.s[1]);gl.uniform1f(u.t,t);gl.uniform1f(u.day,f.sb.length>TILE*TILE?1:0);[A,B].forEach((x,i)=>{gl.activeTexture(gl.TEXTURE0+i);gl.bindTexture(gl.TEXTURE_2D,x.x);gl.uniform1i(u[i?'b':'a'],i)});gl.activeTexture(gl.TEXTURE0);gl.bindVertexArray(surf.vao);gl.drawArrays(gl.TRIANGLES,0,6);gl.useProgram(prog)}
async function unpackSurface(rows){if(!rows.some(r=>r.s)||!('DecompressionStream' in window))return;
 await Promise.all(rows.map(async r=>{if(r.s)r.sb=new Uint8Array(await new Response(new Blob([Uint8Array.from(atob(r.s[2]),c=>c.charCodeAt(0))]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer())}))}
// Geometry builder. Vertex: position, normal, colour, material (0 fixed, 1 body paint, 2 lamp).
class Mesh{
 constructor(){this.a=[]}
 v(p,n,c,g){this.a.push(p[0],p[1],p[2],n[0],n[1],n[2],c[0],c[1],c[2],c[3]??1,g)}
 tri(a,b,c,k,g=0,n){if(!n){const u=b.map((x,i)=>x-a[i]),w=c.map((x,i)=>x-a[i]);n=[u[1]*w[2]-u[2]*w[1],u[2]*w[0]-u[0]*w[2],u[0]*w[1]-u[1]*w[0]];const l=Math.hypot(...n)||1;n=n.map(x=>x/l)}
  const N=Array.isArray(n[0])?n:[n,n,n];this.v(a,N[0],k,g);this.v(b,N[1],k,g);this.v(c,N[2],k,g)}
 quad(a,b,c,d,k,g=0,n){this.tri(a,b,c,k,g,n);this.tri(a,c,d,k,g,n)}
 // Smooth surface through a grid of points, shade(i,j) picks colour and material per cell.
 sheet(rows,shade){const R=rows.length,Q=rows[0].length,nn=rows.map((r,i)=>r.map((p,j)=>{
   const a=rows[Math.max(0,i-1)][j],b=rows[Math.min(R-1,i+1)][j],c=r[Math.max(0,j-1)],d=r[Math.min(Q-1,j+1)],u=b.map((x,k)=>x-a[k]),w=d.map((x,k)=>x-c[k]);
   const n=[u[1]*w[2]-u[2]*w[1],u[2]*w[0]-u[0]*w[2],u[0]*w[1]-u[1]*w[0]],l=Math.hypot(...n)||1;return n.map(x=>x/l)}));
  for(let i=0;i<R-1;i++)for(let j=0;j<Q-1;j++){const s=shade(i,j);if(!s)continue;const [k,g]=s,P=[[i,j],[i+1,j],[i+1,j+1],[i,j+1]].map(([a,b])=>[rows[a][b],nn[a][b]]);
   this.v(...P[0],k,g);this.v(...P[1],k,g);this.v(...P[2],k,g);this.v(...P[0],k,g);this.v(...P[2],k,g);this.v(...P[3],k,g)}}
 box(x0,x1,y0,y1,z0,z1,k,g=0){const c=(x,y,z)=>[x?x1:x0,y?y1:y0,z?z1:z0];
  for(const f of [[[0,0,1],[1,0,1],[1,1,1],[0,1,1]],[[0,0,0],[1,0,0],[1,0,1],[0,0,1]],[[0,1,0],[1,1,0],[1,1,1],[0,1,1]],[[0,0,0],[0,1,0],[0,1,1],[0,0,1]],[[1,0,0],[1,1,0],[1,1,1],[1,0,1]]])this.quad(...f.map(q=>c(...q)),k,g)}
 disc(x,y,r,w,k,rim){const n=24,s=Math.sign(y),P=(a,q,yy)=>[x+Math.cos(a)*q,yy,r+Math.sin(a)*q];
  for(let i=0;i<n;i++){const a=i/n*6.2832,b=(i+1)/n*6.2832;this.quad(P(a,r,y),P(b,r,y),P(b,r,y-s*w),P(a,r,y-s*w),k);this.tri([x,y,r],P(a,r,y),P(b,r,y),k,0,[0,s,0]);
   const t=i%5<3?rim:[.14,.17,.2];this.tri([x,y+s*.012,r],P(a,r*.66,y+s*.012),P(b,r*.66,y+s*.012),t,0,[0,s,0])}}
 capsule(a,b,r,k,r2=r){const d=b.map((x,i)=>x-a[i]),l=Math.hypot(...d)||1,w=d.map(x=>x/l),u=Math.abs(w[2])<.9?[w[1],-w[0],0]:[1,0,0],q=Math.hypot(...u),e=u.map(x=>x/q),f=[w[1]*e[2]-w[2]*e[1],w[2]*e[0]-w[0]*e[2],w[0]*e[1]-w[1]*e[0]],rows=[];
  for(let i=0;i<=10;i++){const t=i<5?-Math.PI/2+i/4*Math.PI/2:(i-5)/5*Math.PI/2,base=i<5?a:b,rr=i<5?r:r2;rows.push(Array.from({length:13},(_,j)=>{const g=j/12*6.2832;return base.map((x,m)=>x+w[m]*Math.sin(t)*rr+(e[m]*Math.cos(g)+f[m]*Math.sin(g))*Math.cos(t)*rr)}))}this.sheet(rows,()=>[k,0])}
 done(){const o=gl.createVertexArray(),b=gl.createBuffer();gl.bindVertexArray(o);gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(this.a),gl.STATIC_DRAW);attrs();return{o,n:this.a.length/11}}
}
function attrs(){[[3,0],[3,12],[4,24],[1,40]].forEach(([s,o],i)=>{gl.enableVertexAttribArray(i);gl.vertexAttribPointer(i,s,gl.FLOAT,false,44,o)})}
const PAINT=[1,1,1],GLASS=[.055,.09,.13],DARK=[.05,.065,.085],RIM=[.6,.66,.72],RED=[1,.16,.16],WHITE=[1,.97,.86];
const curve=pts=>x=>{let i=1;while(i<pts.length-1&&pts[i][0]<x)i++;const [a,b]=pts[i-1],[c,d]=pts[i];let t=clamp((x-a)/(c-a),0,1);t=t*t*(3-2*t);return b+(d-b)*t};
// Body is a loft along the car. belt: shoulder height, roof: cabin height, plan: half width.
function carMesh(s){const m=new Mesh(),{L,B}=s,h=L/2,N=44,rows=[],xs=Array.from({length:N+1},(_,i)=>-h+L*(.5-.5*Math.cos(Math.PI*i/N))*.35+L*.65*i/N),belt=curve(s.belt),plan=curve(s.plan),low=curve(s.low);
 for(const x of xs){const w=B/2*plan(x/h),z=belt(x/h),q=low(x/h),R=[];   // section from sill, round the shoulder, over the deck
  const S=[[.90,q],[.985,q+.10],[1,q+(z-q)*.45],[.985,z-.16],[.95,z-.055],[.86,z-.005],[.55,z+.018],[0,z+.028]];
  for(const [a,b] of S)R.push([x,-w*a,b]);for(const [a,b] of S.slice(0,-1).reverse())R.push([x,w*a,b]);rows.push(R)}
 m.sheet(rows,(i,j)=>[j<1||j>12?DARK:PAINT,j<1||j>12?0:1]);
 // Ends: horizontal bands so bumper, lamps and plate sit flush with the body.
 for(const [r,e] of [[rows[0],-1],[rows[N],1]]){const P=(j,t)=>{const a=r[j],b=r[14-j],q=1-(2*t-1)**2,z=blend(a[2],b[2],t);return[a[0]+e*(.09*q*(j>5?.2:1)+(j>0&&j<4?.035:0)),blend(a[1],b[1],t),z]},T=[0,.07,.30,.5,.70,.93,1];
  for(let j=0;j<7;j++)for(let k=0;k<6;k++){const lampy=j===3&&(k<2||k>3),plate=j===2&&(k===2||k===3)&&e<0,grille=j===1&&e>0&&k>0&&k<5,q=[P(j,T[k]),P(j,T[k+1]),P(j+1,T[k+1]),P(j+1,T[k])];
   m.quad(...q,lampy?(e<0?RED:WHITE):plate?[.62,.67,.72]:j<1||grille?DARK:PAINT,lampy?2:plate||j<1||grille?0:1,[[e*.95,-.3,.1],[e*.95,.3,.1],[e*.95,0,.3]][k<2?0:k>3?1:2])}}
 // Cabin: glass band with pillars, painted roof.
 const top=curve(s.roof),[c0,c1]=s.cabin,M=26,cab=[];
 for(let i=0;i<=M;i++){const x=(c0+(c1-c0)*i/M),zb=belt(x)-.03,zt=Math.max(zb+.01,top(x)),w=B/2*plan(x)*.93,k=(zt-zb)/(s.top-.9),wt=w*(1-.20*clamp(k,0,1)),R=[];
  for(const [a,b] of [[w,0],[w-(w-wt)*.5,.5],[wt+.02,.86],[wt-.05,.955],[wt*.62,.995],[0,1.01]])R.push([x*h,-a,zb+(zt-zb)*b]);for(const r of [...R].slice(0,-1).reverse())R.push([r[0],-r[1],r[2]]);cab.push(R)}
 const pillar=i=>s.pillars.some(p=>Math.abs(c0+(c1-c0)*(i+.5)/M-p)<(c1-c0)/M*.62);
 m.sheet(cab,(i,j)=>{const x=c0+(c1-c0)*(i+.5)/M,side=j<2||j>7,roof=x>s.flat[0]&&x<s.flat[1];return side?(pillar(i)?[PAINT,1]:[GLASS,0]):roof?[PAINT,1]:[GLASS,0]});
 const r=s.wheel;for(const x of s.axles)for(const y of [-1,1]){m.disc(x*h,y*(B/2+.004),r,.22,DARK,RIM);
  const A=18;for(let i=0;i<A;i++){const a=Math.PI*i/A,b=Math.PI*(i+1)/A,q=(t,k)=>[x*h+Math.cos(t)*k,y*(B/2+.006),r+Math.sin(t)*k];m.quad(q(a,r*1.0),q(b,r*1.0),q(b,r*1.16),q(a,r*1.16),DARK,0,[0,y,0])}}
 for(const y of [-1,1])m.capsule([.27*h,y*(B*.475),s.mirror],[.27*h-.03,y*(B*.53),s.mirror+.02],.055,DARK,.05);
 if(s.van)for(const sign of [-1,1]){
  const y=sign*B*.497;
  m.box(-1.92,1.68,y-.012,y+.012,.47,.51,DARK);
  m.box(-.38,-.08,y-.022,y+.022,.91,.943,RIM);
  m.box(.06,.32,y-.022,y+.022,.91,.943,RIM);
  m.box(-2.48,-2.04,y*.96-.02,y*.96+.02,.89,.99,RED,2);
  m.capsule([-2.05,y*.61,1.74],[.27,y*.61,1.775],.025,DARK)
 }
 if(s.rails){
  for(const t of [-1,1]){
   const y=t*B*.305;
   m.capsule([-.72*h,y,s.top-.014],[.12*h,y,s.top+.01],.03,DARK);
   m.box(-.8*h,.83*h,t*B*.49-.012,t*B*.49+.012,.27,.36,DARK);
  }
 }
 if(s.bed){m.box(-.96*h,-.17*h,-B*.41,B*.41,s.bedz-.02,s.bedz+.04,DARK)}
 return m.done()}
const SEDAN={L:4.6,B:1.85,top:1.56,mirror:1.02,wheel:.35,axles:[-.60,.62],low:[[-1,.36],[-.88,.25],[.86,.24],[1,.3]],plan:[[-1,.80],[-.88,.95],[-.5,1],[.5,1],[.82,.95],[1,.70]],belt:[[-1,.93],[-.9,1.02],[-.3,.99],[.3,.95],[.45,.93],[.85,.82],[1,.66]],roof:[[-.95,.98],[-.72,1.43],[-.2,1.56],[.06,1.53],[.48,.92]],cabin:[-.95,.48],flat:[-.70,.09],pillars:[-.66,-.24,.12]};
const VAN={...SEDAN,L:5.12,B:1.96,top:1.76,wheel:.36,mirror:1.17,axles:[-.57,.59],
 low:[[-1,.33],[-.85,.23],[.86,.23],[1,.32]],plan:[[-1,.91],[-.87,.99],[.52,1],[.88,.96],[1,.76]],
 belt:[[-1,1.13],[-.75,1.12],[.19,1.07],[.48,.98],[.76,.94],[1,.77]],
 roof:[[-1,1.18],[-.91,1.67],[-.68,1.76],[-.03,1.75],[.25,1.68],[.64,.99]],
 cabin:[-.996,.64],flat:[-.88,.25],pillars:[-.91,-.46,-.04,.35],van:true};
// Separate roof lines keep the profile legible in the parked row.
const COMPACT={...SEDAN,L:4.24,B:1.79,top:1.51,wheel:.326,
 roof:[[-.99,1.03],[-.77,1.46],[-.4,1.51],[.01,1.5],[.53,.9]],
 cabin:[-.99,.53],flat:[-.77,.04],pillars:[-.8,-.43,-.06,.31]};
const SUV={...SEDAN,L:4.77,B:1.92,top:1.73,mirror:1.16,wheel:.372,rails:true,
 plan:[[-1,.87],[-.88,.98],[-.31,1],[.57,1],[.86,.96],[1,.79]],
 belt:[[-1,1.15],[-.72,1.13],[.2,1.01],[.8,.98],[1,.89]],
 roof:[[-.993,1.16],[-.78,1.67],[-.49,1.73],[.12,1.7],[.62,.96]],
 cabin:[-.993,.62],flat:[-.78,.1],pillars:[-.81,-.48,-.03,.34]};
const LARGE={...SUV,L:5.0,B:1.99,top:1.79,wheel:.395,
 roof:[[-.995,1.16],[-.84,1.71],[-.49,1.79],[.15,1.75],[.62,.96]]};
const PICKUP={...SEDAN,L:5.7,B:2,top:1.88,wheel:.40,axles:[-.58,.63],low:[[-1,.48],[1,.4]],plan:[[-1,.95],[-.9,.99],[.8,.98],[1,.84]],belt:[[-1,1.14],[-.2,1.15],[.35,1.14],[.48,1.14],[.9,1.05],[1,.88]],roof:[[-.19,1.15],[-.13,1.82],[.1,1.9],[.24,1.85],[.47,1.14]],cabin:[-.2,.47],flat:[-.1,.25],pillars:[-.17,.05,.25],mirror:1.28,bed:true,bedz:1.17};
const BUS={...SEDAN,L:11,B:2.5,top:3.1,wheel:.48,axles:[-.58,.68],low:[[-1,.4],[1,.4]],plan:[[-1,.97],[1,.95]],belt:[[-1,1.35],[1,1.35]],roof:[[-1,3],[-.9,3.1],[.9,3.1],[1,2.9]],cabin:[-.995,.995],flat:[-.95,.95],pillars:[-.9,-.5,-.1,.3,.7],mirror:1.7};
function personMesh(bike){const m=new Mesh(),S=[1,.80,.52],Q=[.86,.60,.30],z=bike?.18:0;
 if(bike){for(const x of [-.55,.55])for(let i=0;i<28;i++){const a=i/28*6.2832,b=(i+1)/28*6.2832;m.capsule([x+Math.cos(a)*.33,0,.34+Math.sin(a)*.33],[x+Math.cos(b)*.33,0,.34+Math.sin(b)*.33],.022,DARK)}
  for(const [a,b] of [[[-.55,0,.34],[-.18,0,.84]],[[-.18,0,.84],[.38,0,.88]],[[.38,0,.88],[.55,0,.34]],[[-.05,0,.32],[.38,0,.84]],[[-.05,0,.32],[-.55,0,.34]],[[-.05,0,.32],[-.18,0,.84]]])m.capsule(a,b,.025,[.45,.85,.8]);
  m.capsule([.36,-.22,1],[.36,.22,1],.02,DARK);for(const y of [-.1,.1]){m.capsule([-.16,y,.95],[.12,y,.66],.075,Q,.06);m.capsule([.12,y,.66],[-.02,y,.3],.06,Q,.045);m.capsule([.02,y*1.8,1.4],[.34,y*1.9,1.03],.045,S)}
  m.capsule([-.16,0,1],[.02,0,1.38],.145,S,.16);m.capsule([.08,0,1.66],[.09,0,1.72],.1,[1,.9,.78])}
 else{for(const y of [-1,1]){m.capsule([0,y*.09,.9],[y*.10,y*.10,.48],.085,Q,.065);m.capsule([y*.10,y*.10,.48],[y*.06,y*.11,.08],.062,Q,.05);m.capsule([0,y*.21,1.38],[-y*.07,y*.25,1.08],.05,S);m.capsule([-y*.07,y*.25,1.08],[-y*.01+.06,y*.24,.84],.043,S)}
  m.capsule([0,0,.94],[0,0,1.36],.145,S,.17);m.capsule([.01,0,1.6],[.01,0,1.66],.098,[1,.9,.78])}
 return m.done()}
function shadowMesh(L,B){const m=new Mesh(),n=32,out=k=>Array.from({length:n+1},(_,i)=>{const a=i/n*6.2832,c=Math.cos(a),s=Math.sin(a),q=(Math.abs(c)**5+Math.abs(s)**5)**-.2;return[c*q*(L/2+k),s*q*(B/2+k),0]}),R=[[0,.62],[.12,.44],[.34,.15],[.6,0]].map(([k,a])=>[out(k),a]);
 for(let i=0;i<n;i++){const [o,a]=R[0];for(const p of [[0,0,0],o[i],o[i+1]])m.v(p,[0,0,1],[0,.01,.02,a],0);for(let k=1;k<R.length;k++){const [u,x]=R[k-1],[w,y]=R[k];for(const [p,q] of [[u[i],x],[w[i],y],[w[i+1],y],[u[i],x],[w[i+1],y],[u[i+1],x]])m.v(p,[0,0,1],[0,.01,.02,q],0)}}return m.done()}
const KIND=k=>k===7?'truck':k===5?'bus':k===0?'person':k===1||k===3?'bike':'car';
const mesh={van:carMesh(VAN),car:carMesh(SEDAN),truck:carMesh(PICKUP),bus:carMesh(BUS),person:personMesh(false),bike:personMesh(true)};
const shade={van:shadowMesh(5.1,1.92),car:shadowMesh(4.5,1.75),truck:shadowMesh(5.6,1.9),bus:shadowMesh(10.8,2.4),person:shadowMesh(.35,.35),bike:shadowMesh(1.5,.3)};
for(const [key,s] of Object.entries({compact:COMPACT,suv:SUV,large:LARGE})){
 mesh[key]=carMesh(s);shade[key]=shadowMesh(s.L-.1,s.B-.05)
}
const dyn=gl.createBuffer(),dynV=gl.createVertexArray();gl.bindVertexArray(dynV);gl.bindBuffer(gl.ARRAY_BUFFER,dyn);attrs();
function size(){const s=Math.min(2,Math.max(1,devicePixelRatio||1),2200/canvas.clientWidth);W=canvas.width=Math.round(canvas.clientWidth*s);H=canvas.height=Math.round(canvas.clientHeight*s);draw()}
const mul=(a,b)=>{const r=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let k=0;k<4;k++)r[i*4+j]+=b[i*4+k]*a[k*4+j];return r};
let eye;
// Normalized camera model shared with the recorded road-frame projection in place.py.
// Left/right and up/down limits in the two panes represent the same camera rays.
function driverMatrix([roll,pitch,yaw,h]){
 const cr=Math.cos(roll),sr=Math.sin(roll),cp=Math.cos(pitch),sp=Math.sin(pitch);
 const cy=Math.cos(yaw),sy=Math.sin(yaw),near=.24,far=160;
 const f=[cp*cy,-cr*sy+sr*sp*cy,sr*sy+cr*sp*cy];
 const r=[cp*sy,cr*cy+sr*sp*sy,-sr*cy+cr*sp*sy],d=[-sp,sr*cp,cr*cp];
 const vp=new Float32Array(16);
 for(let j=0;j<4;j++){
  const k=Math.min(2,j),scale=[1,1,-1,h][j],w=scale*f[k];
  vp[4*j]=scale*r[k]*2648/964;
  vp[4*j+1]=-scale*d[k]*2648/604;
  vp[4*j+2]=w*(far+near)/(far-near)-(j===3?2*far*near/(far-near):0);
  vp[4*j+3]=w;
 }
 return vp
}
function driverCamera(pose){
 const scale=Math.min(W/964,H/604),w=Math.round(scale*964),h=Math.round(scale*604);
 gl.viewport(Math.round((W-w)/2),Math.round((H-h)/2),w,h);
 eye=[0,0,pose[3]];
 return driverMatrix(pose)
}
function camera(){ // x forward, y right, z up. Right on screen is +y.
 const orbit=Math.abs(theta)>.01,pitch=overhead?1.5:tilt*.86,target=overhead?17:orbit?8:8.5,range=(overhead?50:orbit?24:20.5)/zoom*(W/H<.86?1.18:1),cs=Math.cos(theta),sn=Math.sin(theta),sp=Math.sin(pitch),cp=Math.cos(pitch);
 eye=[target-range*cp*cs,-range*cp*sn,range*sp+.6];const f=[cp*cs,cp*sn,-sp],r=[-sn,cs,0],u=[sp*cs,sp*sn,cp],d=a=>-(a[0]*eye[0]+a[1]*eye[1]+a[2]*eye[2]);
 const view=new Float32Array([r[0],u[0],-f[0],0,r[1],u[1],-f[1],0,r[2],u[2],-f[2],0,d(r),d(u),-d(f),1]),k=1/Math.tan(overhead?.42:.40),n=.5,z=160,tall=W/H<.86?.82:1;
 return mul(new Float32Array([k*tall*H/W,0,0,0,0,k*tall,0,0,0,overhead?0:-.07,(z+n)/(n-z),-1,0,0,2*z*n/(n-z),0]),view)}
// Road layer, rebuilt every draw in the car's own frame.
function ribbon(m,p,w,k,z=.01,dash){for(let i=1;i<p.length;i++){const a=p[i-1],b=p[i],A=(p[Math.max(0,i-2)]),C=(p[Math.min(p.length-1,i+1)]);
  const nrm=(u,q)=>{const x=q[0]-u[0],y=q[1]-u[1],l=Math.hypot(x,y)||1;return[-y/l*w,x/l*w]},na=nrm(A,b),nb=nrm(a,C);
  const put=(s,e,ka,kb)=>{const P=t=>[blend(a[0],b[0],t),blend(a[1],b[1],t)],s0=P(s),s1=P(e);for(const [q,n,sg,c] of [[s0,na,-1,ka],[s1,nb,-1,kb],[s1,nb,1,kb],[s0,na,-1,ka],[s1,nb,1,kb],[s0,na,1,ka]])m.v([q[0]+sg*n[0],q[1]+sg*n[1],z],[0,0,1],c,0)};
  const c=t=>[k[0],k[1],k[2],k[3]*fade(blend(a[0],b[0],t))];
  if(!dash)put(0,1,c(0),c(1));else{const [per,on,off]=dash,d=b[0]-a[0];if(d<=0)continue;for(let x=Math.floor((a[0]+off)/per)*per-off;x<b[0];x+=per){const l=Math.max(x,a[0]),r=Math.min(x+on,b[0]);if(r>l)put((l-a[0])/d,(r-a[0])/d,c((l-a[0])/d),c((r-a[0])/d))}}}}
const fade=x=>clamp((x+13)/7,0,1)*clamp((66-x)/26,0,1);
// Recorded course and triangulated reference marks for the parking-lot study.
// The blue strip ends at the last observed position. It is never projected
// through the crossing or used by the independent replay cue.
// Subdued stall dividers are inferred from the surveyed bumper spacing.
// Leave driveways open. These are display guides, separate from detected paint.
function parkingSpaces(m,loc,lot) {
 if(!lot||!showSurvey)return;
 const c=Math.cos(lot.axis),s=Math.sin(lot.axis);
 const edge=(p,x,y)=>loc(p[0]+c*x-s*y*lot.side,p[1]+s*x+c*y*lot.side);
 for(const row of lot.rows) {
  const line=(p,t)=>[edge(p,t,-2.86),edge(p,t,2.78)];
  const marks=[line(row[0],-1.26)];
  for(let j=1;j<row.length;j++){
   const p=row[j-1].map((v,k)=>(v+row[j][k])/2);
   marks.push(line(p,0))
  }
  marks.push(line(row.at(-1),1.26));
  for(let i=0;i<marks.length;i++){
   const [a,b]=marks[i],f=fade(a[0]);
   if(i>0){
    const [u,v]=marks[i-1],flat=P=>[...P,.007];
    m.quad(flat(u),flat(a),flat(b),flat(v),[.127,.19,.241,.66*f]);
   }
   ribbon(m,[a,b],.046,[.75,.84,.88,.55],.021);
   ribbon(m,[a,a.map((v,j)=>blend(v,b[j],.095))],.062,[.89,.91,.91,.68],.022)
  }
  const back=marks.map(m=>m[1]);
  ribbon(m,back,.16,[.29,.38,.43,.60],.022);
  ribbon(m,back,.045,[.72,.81,.85,.65],.026)
 }
}
function parkingLot(m,loc,progress) {
 parkingSpaces(m,loc,frames[0].parking);
 const landmark=frames[0].landmarks;
 const at=k=>loc(...landmark[k]),edge=[.88,.29,.24,.76],concrete=[.6,.7,.75,.32];
 const span=(a,b,w,c,z)=>ribbon(m,[a,b],w,c,z);
 const L=at('stripeLeft'),R=at('stripeRight'),S=at('sign'),C=at('curb');
 span(L,R,.235,[.89,.92,.92,.85],.022);
 const A=at('islandNear'),B=at('islandFar');
 const dx=B[0]-A[0],dy=B[1]-A[1],len=Math.hypot(dx,dy);
 // A small raised curb and planting strip between measured island corners.
 const P=(t,h,z)=>[A[0]+t*dx+dy/len*h,A[1]+t*dy-dx/len*h,z];
 const alpha=fade((A[0]+B[0])*.5);
 // Rounded ends, red curb face and recessed planting bed between the observed ends.
 for(const [u,d] of [[0,-1],[1,1]]){
  const rim=a=>P(u+d*.54*Math.sin(a)/len,.55-.55*Math.cos(a),.18);
  for(let j=0;j<12;j++){
   const a=rim(j*Math.PI/12),b=rim((j+1)*Math.PI/12);
   m.tri(P(u,.55,.18),a,b,[.16,.30,.27,.84*alpha]);
   m.quad([a[0],a[1],0],[b[0],b[1],0],b,a,[.76,.21,.18,.82*alpha]);
  }
 }
 m.quad(P(0,0,0),P(1,0,0),P(1,0,.18),P(0,0,.18),[.77,.19,.17,.8*alpha]);
 m.quad(P(0,0,.18),P(1,0,.18),P(1,1.1,.18),P(0,1.1,.18),[.16,.30,.27,.86*alpha]);
 span(A,B,.079,edge,.19);
 span(P(.025,.14,.20),P(.975,.14,.20),.055,[.43,.57,.53,.68],.20);
 span(P(.025,.62,.20),P(.975,.62,.20),.37,[.13,.26,.22,.8],.20);
 span(C,R,.09,edge,.04);
 span(C,S,.09,concrete,.04);
 const sign=fade(S[0]);
 if(sign>.05){
  m.box(S[0]-.055,S[0]+.055,S[1]-.055,S[1]+.055,0,2.17,[.38,.45,.49,sign]);
  m.box(S[0]-.03,S[0]+.03,S[1]-.22,S[1]+.22,1.66,2.22,[.72,.78,.8,sign]);
 }
 const path=[[0,0]];
 for(let j=Math.floor(progress)+1;j<frames.length;j++){
  const p=loc(...frames[j].e);
  if(Math.hypot(...p)>36)break;
  const last=path.at(-1);
  if(Math.hypot(p[0]-last[0],p[1]-last[1])>.26)path.push(p);
 }
 if(path.length>1){
  ribbon(m,path,.83,[.14,.46,.95,.42],.012);
  ribbon(m,path,.04,[.31,.65,1,.6],.014)
 }
}
const finish={obsidian:[.114,.142,.19],slate:[.34,.40,.47],mist:[.43,.55,.67],van:[.96,.973,.98],charcoal:[.21,.26,.32],silver:[.52,.59,.68],pearl:[.8,.84,.87]};
function vehicleBand(){
 const m=new Mesh();
 for(const [d,w,alpha] of [[.16,.21,.10],[.12,.09,.29],[.12,.046,1]]){
  const points=[];
  for(let j=0;j<4;j++){
   const x=(j===0||j===3?1:-1)*2.38,y=j<2?.83:-.83;
   for(let k=0;k<=8;k++){
    const theta=(j+k/8)*Math.PI/2;
    points.push([x+(.18+d)*Math.cos(theta),y+(.18+d)*Math.sin(theta)]);
   }
  }
  for(let i=0;i<points.length;i++){
   const a=points[i],b=points[(i+1)%points.length],dx=b[0]-a[0],dy=b[1]-a[1],z=Math.hypot(dx,dy);
   const p=(q,s)=>[q[0]+dy/z*w*s,q[1]-dx/z*w*s,.019];
   m.quad(p(a,1),p(a,-1),p(b,-1),p(b,1),[1,.63,.14,alpha])
  }
 }
 return m.done()
}
const amberBand=vehicleBand();
const mark=$('mark'),cue=$('cue'),pedal=$('pedal');
const review=$('review'),prediction=$('prediction'),explain=$('explain');
let plotPrediction=true;
const metres=value=>Number.isFinite(value)?value.toFixed(1)+' m':'—';
function evidence(f,key){
 if(!review||review.hidden)return;
 const x=f.evidence?.[key];
 $('readings').hidden=!x;
 $('jumps').hidden=!!x;
 review.dataset.tone=!x?'calm':x.rangeMatch?'close':'caution';
 if(!x){
  $('judgment').textContent='Night turn';
  $('detail').textContent='No current crossing cue. Select a moment to inspect the evidence.';
  prediction.textContent='Model path';
  return
 }
 $('judgment').textContent=x.joint?'Path overlap':x.rangeMatch?'Ranges agree':x.distance==='unknown'?'Range unavailable':
    x.distance==='close'?'Checking range':'Ranges differ';
 $('depth').textContent=metres(x.depth);
 $('contact').textContent=metres(x.contact);
 $('surface').textContent=({supported:'Visible',mixed:'Mixed',unknown:'Unknown'})[x.road];
 prediction.textContent=({short:'Path too short',outside:'Outside path',mixed:'Partial overlap',unknown:'Path unknown',overlap:'Path overlaps'})[x.path];
 $('detail').textContent='Frame '+f.i+'. '+(x.pathEnd==null?'No fresh path. ':'Prediction ends at '+metres(x.pathEnd)+'. ')+
  (x.lo==null?'':'The test covers '+metres(x.lo)+' to '+metres(x.hi)+', including uncertainty in vehicle length. ')+
  (x.joint?'Observed footprint overlaps the path across that interval.':'Path overlap remains unconfirmed.')
}
function modelTrace(m,f,loc){
 if(!plotPrediction||!f.forecast?.length)return;
 const [X,Y,yaw]=f.e,c=Math.cos(yaw),s=Math.sin(yaw);
 const p=f.forecast.map(([x,y])=>loc(X+x*c-y*s,Y+x*s+y*c));
 const violet=[.80,.72,1,.96];
 ribbon(m,p,.084,violet,.032,[1.45,.83,0]);
 const [a,b]=p.at(-1),[x,y]=p.at(-2),scale=.48/(Math.hypot(a-x,b-y)||1);
 const dx=(a-x)*scale,dy=(b-y)*scale;
 ribbon(m,[[a-dy,b+dx],[a+dy,b-dx]],.058,violet,.034)
}
function reviewCue(f,n,t){
 if(pedal){
  const state=f.pedal?.[t>=.5-.000025?1:0];
  pedal.hidden=!state;
  if(pedal.dataset.state!==(state||'')){
   pedal.dataset.state=state||'';
   pedal.textContent=({gas:'Driver on gas',brake:'Driver braking',off:'Pedals released'})[state]||''
  }
 }
 if(!cue||!mark)return;
 const key=Object.keys(f.across||{})[0],box=f.across?.[key];
 evidence(f,key);
 cue.hidden=!box;
 mark.hidden=!box||stage.dataset.view==='solo';
 if(mark.hidden)return;
 const other=n.across?.[key]||box,[l,a,r,b]=box.map((u,i)=>blend(u,other[i],t));
 const scale=Math.min(v.clientWidth/964,v.clientHeight/604),w=964*scale,h=604*scale;
 const x=v.offsetLeft+v.clientLeft+(v.clientWidth-w)*.5,y=v.offsetTop+v.clientTop+(v.clientHeight-h)*.5;
 Object.assign(mark.style,{left:(x+w*l-3)+'px',top:(y+h*a-3)+'px',width:(w*(r-l)+6)+'px',height:(h*(b-a)+6)+'px'})
}

function roadLayer(f,n,t,ego){const m=new Mesh(),G=i=>-12+3*i,d=blend(f.travel,n.travel,t),mid=f.road.map((y,k)=>[k*2-8,blend(y,n.road[k],t)]),L=f.L.map((l,j)=>{const q=n.L[j];if(!l)return null;const same=q&&q[1].length===l[1].length;return[same?blend(l[0],q[0],t):l[0],l[1].map((y,i)=>[G(i),same?blend(y,q[1][i],t):y])]});
 // World-fixed ground grid: shows motion where there is no paint.
 const cs=Math.cos(ego[2]),sn=Math.sin(ego[2]),loc=(x,y)=>[(x-ego[0])*cs+(y-ego[1])*sn,-(x-ego[0])*sn+(y-ego[1])*cs],S=6,cx=Math.round((ego[0]+22*cs)/S),cy=Math.round((ego[1]+22*sn)/S),near=p=>clamp(1-Math.hypot(p[0]-18,p[1])/46,0,1)*.42;
 for(let i=-9;i<=9;i++)for(let j=-9;j<9;j++)for(const [a,b] of [[[cx+i,cy+j],[cx+i,cy+j+1]],[[cx+j,cy+i],[cx+j+1,cy+i]]]){const p=loc(a[0]*S,a[1]*S),q=loc(b[0]*S,b[1]*S),x=q[0]-p[0],y=q[1]-p[1],l=Math.hypot(x,y),u=-y/l*.022,w=x/l*.022,ka=[.36,.48,.58,near(p)],kb=[.36,.48,.58,near(q)];
  for(const [r,sg,k] of [[p,-1,ka],[q,-1,kb],[q,1,kb],[p,-1,ka],[q,1,kb],[p,1,ka]])m.v([r[0]+sg*u,r[1]+sg*w,.002],[0,0,1],k,0)}
 // Pavement spans the outermost paint or edge we have evidence for.
 const known=[L[4],L[0],L[1],L[2],L[3],L[5]].filter(l=>l&&l[0]>.2);
 if(known.length){const own=s=>[1,known[0][1].map(([x])=>{let i=1;while(i<mid.length-1&&mid[i][0]<x)i++;const a=mid[i-1],b=mid[i];return[x,blend(a[1],b[1],clamp((x-a[0])/(b[0]-a[0]),0,1))+s*1.6]})];
  if(known[0][1][5][1]>-1.3)known.unshift(own(-1));if(known.at(-1)[1][5][1]<1.3)known.push(own(1));
  const lo=known[0][1],hi=known.at(-1)[1],k=(f.sb?.38:.9)*Math.min(1,Math.min(known[0][0],known.at(-1)[0])*1.6);for(let i=1;i<lo.length;i++){const P=(q,o)=>[q[0],q[1]+o,.004],c=x=>[.155,.21,.265,k*fade(x)];const a=P(lo[i-1],-.35),b=P(lo[i],-.35),e=P(hi[i],.35),g=P(hi[i-1],.35);for(const p of [a,b,e,a,e,g])m.v(p,[0,0,1],c(p[0]),0)}}
 for(const j of [4,5])if(L[j]){const k=clamp(L[j][0]*1.3,0,1);ribbon(m,L[j][1],.11,[.46,.58,.66,k*.9],.02)}
 const shift=((d%9)+9)%9;
 for(const j of [0,3])if(L[j])ribbon(m,L[j][1],.07,[.82,.89,.94,clamp(.3+L[j][0]*1.1,0,.95)*clamp(L[j][0]*6,0,1)],.016,[9,3.2,shift]);
 for(const j of [1,2])if(L[j])ribbon(m,L[j][1],.075,[.93,.97,1,clamp(.3+L[j][0]*1.1,0,.95)*clamp(L[j][0]*6,0,1)],.018);
 if(frames[0].landmarks)parkingLot(m,loc,index+t);
 else {const route=mid.filter(p=>p[0]>=2&&p[0]<46);for(let i=1;i<route.length;i++){const a=route[i-1],b=route[i],k=x=>[.14,.52,1,.50*clamp((46-x)/30,0,1)];for(const [q,s] of [[a,-1],[b,-1],[b,1],[a,-1],[b,1],[a,1]])m.v([q[0],q[1]+s*.82,.012],[0,0,1],k(q[0]),0)}
 }
 modelTrace(m,f,loc);
 // Roadside: low, soft barrier along surfaces the depth map supports.
 for(const w of f.w)for(let i=1;i<w.length;i++){const a=w[i-1],b=w[i],e=Math.min(i-1,w.length-1-i)/2,k=x=>.34*clamp(e+.3,0,1)*fade(x);for(const [q,z,o] of [[a,0,1],[b,0,1],[b,1,0],[a,0,1],[b,1,0],[a,1,0]])m.v([q[0],q[1],z*Math.min(q[2],.9)],[0,0,1],[.42,.60,.70,o*k(q[0])],0)}
 return m}
function model(x,y,a,z=0){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,s,0,0,-s,c,0,0,0,0,1,0,x,y,z,1])}
// HTML video can report a seek a microsecond either side of the requested
// time. Snap only at update boundaries. Keep interpolation between them.
function trackPosition(time,start,count){
 const tick=(time-start)*10,nearest=Math.round(tick);
 return clamp(Math.abs(tick-nearest)<.000025?nearest:tick,0,count-1);
}
function draw(){
 if(!gl||!W||!H)return;gl.viewport(0,0,W,H);gl.clearColor(.058,.1,.145,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);if(!frames.length)return;
 const progress=trackPosition(clock,from,frames.length);index=Math.floor(progress);const t=progress-index,f=frames[index],n=frames[Math.min(index+1,frames.length-1)];
 // Ego pose is recorded at 20 Hz, twice as often as the objects.
 const [p,q,s]=t<.5?[f.e,f.e1,t*2]:[f.e1,n.e,t*2-1],ego=[blend(p[0],q[0],s),blend(p[1],q[1],s),p[2]+wrap(q[2]-p[2])*s],cs=Math.cos(ego[2]),sn=Math.sin(ego[2]);
 const fromRoad=driver&&!!f.camera;
 const vp=fromRoad?driverCamera(f.camera):camera();gl.useProgram(prog);gl.uniformMatrix4fv(U.vp,false,vp);gl.uniform3fv(U.eye,eye);gl.enable(gl.BLEND);gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA,gl.ONE,gl.ONE);
 gl.disable(gl.DEPTH_TEST);drawSurface(f,n,t,ego,vp);const I=model(0,0,0);gl.uniformMatrix4fv(U.m,false,I);gl.uniform1f(U.flat_,1);gl.uniform1f(U.alpha,1);gl.uniform1f(U.lamp,1);gl.uniform3f(U.tint,1,1,1);gl.disable(gl.DEPTH_TEST);
 reviewCue(f,n,t);
 const R=roadLayer(f,n,t,ego);gl.bindVertexArray(dynV);gl.bindBuffer(gl.ARRAY_BUFFER,dyn);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(R.a),gl.DYNAMIC_DRAW);gl.drawArrays(gl.TRIANGLES,0,R.a.length/11);
 const A=[];for(const o of f.a){if(o[0]<0&&!showSurvey)continue;let [u,k,x,y,a,mv,sg,op,rider,body,dimensions,profile]=o;const m=n.a.find(z=>z[0]===u);if(m&&Math.hypot(m[2]-x,m[3]-y)<5){x=blend(x,m[2],t);y=blend(y,m[3],t);const turn=wrap(m[4]-a);a+=Math.abs(turn)<1?turn*t:0;op=blend(op,m[7],t)}else if(!m)op*=1-t;
  if(!(index&&frames[index-1].a.some(z=>z[0]===u)))op*=.35+.65*t;const dx=x-ego[0],dy=y-ego[1];A.push({body,marked:!!f.across?.[u],survey:u<0,k:mesh[profile]?profile:body==='van'?'van':KIND(k===0&&rider?1:k),x:dx*cs+dy*sn,y:-dx*sn+dy*cs,a:a-ego[2],mv,sg,op})}
 if(!fromRoad)A.push({k:'car',x:-.75,y:0,a:0,mv:1,sg:1,op:1,me:true});for(const o of A)o.d=Math.hypot(o.x-eye[0],o.y-eye[1]);A.sort((a,b)=>b.d-a.d);
 gl.depthMask(false);for(const o of A){const s=shade[o.k];gl.uniform1f(U.alpha,o.op);gl.uniformMatrix4fv(U.m,false,model(o.x,o.y,o.a,.014));gl.bindVertexArray(s.o);gl.drawArrays(gl.TRIANGLES,0,s.n);if(o.marked){gl.bindVertexArray(amberBand.o);gl.drawArrays(gl.TRIANGLES,0,amberBand.n)}}gl.depthMask(true);
 gl.enable(gl.DEPTH_TEST);gl.uniform1f(U.flat_,0);
 for(const o of A){const m=mesh[o.k];gl.uniformMatrix4fv(U.m,false,model(o.x,o.y,o.a));gl.uniform1f(U.lamp,o.me?(f.pedal&&f.pedal[t>=.5-.000025?1:0]!=='brake' ? .38 : 1):o.survey ? .29 : o.sg?(o.mv?1:.5):0);gl.uniform3fv(U.tint,o.me?[.17,.45,.95]:finish[o.body]|| (o.mv?[.36,.76,.72]:[.36,.41,.47]));gl.bindVertexArray(m.o);
  if(o.op<.99){gl.colorMask(false,false,false,false);gl.drawArrays(gl.TRIANGLES,0,m.n);gl.colorMask(true,true,true,true);gl.depthFunc(gl.EQUAL)}gl.uniform1f(U.alpha,o.op);gl.drawArrays(gl.TRIANGLES,0,m.n);gl.depthFunc(gl.LESS)}
 const speed=f.v==null?'–':Math.round(Math.max(0,blend(f.v,n.v??f.v,t)));$('velocity').textContent=speed;
 const palette={G:'green',Y:'amber',R:'red'},sig=f.signal.join('');if($('lights').dataset.s!==sig){$('lights').dataset.s=sig;$('lights').replaceChildren(...f.signal.map(k=>{const e=document.createElement('span');e.className=palette[k];e.title=palette[k]+' light in view';return e}))}
}
