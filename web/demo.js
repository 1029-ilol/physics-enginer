import {World} from './engine.js';
const $=id=>document.getElementById(id),cv=$('c'),c=cv.getContext('2d');
const COLORS=['#e07a5f','#f2b84b','#81b29a','#6d9dc5','#c08bb4','#d9d2c3'];
let w,name,shapes=[],soft=[],cam={x:0,y:8,h:22},car=null,tool='tut',grab=null,ground=0,paused=false,ms=0,sparks=[],follow=false;
const add=(id,color)=>{const s=w.shape(id);shapes[id]={...s,color:color??COLORS[id%COLORS.length]};return id;};
const box=(x,y,ww,h,o={})=>add(w.box({x,y,w:ww,h,...o}),o.color);
const ball=(x,y,r,o={})=>add(w.circle({x,y,r,...o}),o.color);
const wall=(x,y,ww,h,o={})=>box(x,y,ww,h,{type:'static',color:'#3b4652',...o});

function makeCar(x,y){
  const body=add(w.body({x,y,points:[[-1.6,-.35],[1.6,-.35],[1.6,.1],[.7,.25],[.2,.75],[-1,.75],[-1.5,.2]],density:.8,group:-7}),'#e07a5f');
  const wheels=[-1,1].map(s=>{const p=[x+s*1.05,y-.5],k=ball(...p,.42,{density:2.5,friction:1.4,group:-7,color:'#20262d'});return w.joint('wheel',body,k,{at:p,axis:[0,1],spring:[4,.7],limits:[-.3,.3],motor:[0,30]});});
  return{body,wheels};
}
function ragdoll(x,y,g){
  const part=(px,py,l,r,color)=>add(w.capsule({x:x+px,y:y+py,length:l,r,group:g,density:1,friction:.7}),color);
  const torso=part(0,0,.7,.24,'#6d9dc5'),head=ball(x,y+.88,.25,{group:g,color:'#f0c9a0'});
  const pin=(a,b,px,py,lo,hi)=>w.joint('hinge',a,b,{at:[x+px,y+py],limits:[lo,hi],motor:[0,.6]});
  pin(torso,head,0,.62,-.5,.5);
  for(const s of [-1,1]){
    const up=part(s*.38,.12,.4,.1,'#f0c9a0'),low=part(s*.38,-.42,.4,.09,'#f0c9a0'),thigh=part(s*.15,-.88,.45,.13,'#445566'),shin=part(s*.15,-1.5,.5,.11,'#445566');
    pin(torso,up,s*.34,.36,-2.4,2.4);pin(up,low,s*.38,-.14,s>0?0:-2.2,s>0?2.2:0);pin(torso,thigh,s*.15,-.6,-.9,.9);pin(thigh,shin,s*.15,-1.18,s>0?-1.8:0,s>0?0:1.8);
  }
}
const SCENES={
  'Piramida'(){wall(0,-1,80,2);const n=22;for(let r=0;r<n;r++)for(let i=0;i<n-r;i++)box((i-(n-r-1)/2)*.84,.4+r*.8,.8,.8);cam={x:0,y:8.5,h:22};},
  'Domino'(){wall(0,-1,80,2);for(let i=0;i<34;i++)box(-13+i*.8,1,.2,2,{density:1.2});wall(-16,4.2,5,.25,{angle:-.3});ball(-17.5,5.8,.45,{density:4});for(let i=0;i<8;i++)box(15.6,.35+i*.7,.7,.7);cam={x:0,y:7,h:19};},
  'Maşın və körpü'(){
    const left=wall(-13,-3,30,6),n=18,right=wall(35,-3,30,6);let prev=left; // the gap runs from x=2 to x=20
    for(let i=0;i<n;i++){const b=box(2.5+i,-.15,1,.22,{density:1.5,friction:.9,color:'#a9825a'});w.joint('hinge',prev,b,{at:[2+i,-.15],breakForce:1500});prev=b;}
    w.joint('hinge',prev,right,{at:[20,-.15],breakForce:1500});
    wall(-6,.1,4,.3,{angle:.16});wall(-16,.05,3,.3,{angle:.12});for(let i=0;i<4;i++)for(let k=0;k<3;k++)box(30+k*.82,.4+i*.8,.8,.8,{density:.3});
    wall(-26,2,1,12);wall(48,2,1,12);car=makeCar(-21,1.1);cam={x:-14,y:3,h:16};follow=true;},
  'Adamcıqlar'(){wall(0,-1,60,2);for(let i=0;i<7;i++)wall(i%2?3.5:-3.5,2.5+i*2.6,6,.3,{angle:i%2?.5:-.5,friction:.15});wall(-12,10,1,24);wall(12,10,1,24);for(let i=0;i<8;i++)ragdoll((i%2?1:-1)*(3+i*.2),20.5+i*2.8,-10-i);cam={x:0,y:11,h:27};},
  'Yumşaq cisimlər'(){wall(0,-1,60,2);wall(-9,8,1,20);wall(9,8,1,20);for(let i=0;i<7;i++){const r=1+(i%3)*.3,s=w.soft({x:(i%3-1)*4,y:3+Math.floor(i/3)*4,r});for(const id of [s.centre,...s.ring])shapes[id]=null;soft.push({...s,color:COLORS[i%5]});}for(let i=0;i<14;i++)box((i%7-3)*2,16+Math.floor(i/7)*2,.8,.8);cam={x:0,y:8,h:21};},
  'Güllə divarı'(){wall(0,-1,80,2);wall(16,5,.06,12);for(let k=0;k<4;k++)for(let i=0;i<10;i++)box(1+k*2.6,.5+i,.35,1,{density:.6});tool='güllə';cam={x:0,y:7,h:20};},
  '3000 cisim'(){wall(0,-1,64,2);wall(-31,20,1,44);wall(31,20,1,44);for(let i=0;i<3000;i++){const x=(i%75)*.8-29.6,y=.6+Math.floor(i/75)*.82,k=i%4;if(k===0)ball(x,y,.34);else if(k===1)box(x,y,.62,.62);else if(k===2)add(w.capsule({x,y,length:.3,r:.2,angle:1}));else add(w.body({x,y,points:[[0,.4],[-.36,-.24],[.36,-.24]]}));}cam={x:0,y:17,h:40};},
};
async function start(n){
  name=n;w=await World.load('physics.wasm');shapes=[];soft=[];car=null;follow=false;grab=null;sparks=[];ms=0;tool=tool==='güllə'?'tut':tool;
  SCENES[n]();ground=0;$('gas').hidden=!car;buttons();
}
function buttons(){
  const nav=$('nav');nav.replaceChildren();
  const b=(t,on,f)=>{const e=document.createElement('button');e.textContent=t;if(on!==null)e.setAttribute('aria-pressed',on);e.onclick=()=>{f();e.blur();};nav.append(e);};
  for(const n of Object.keys(SCENES))b(n,n===name,()=>start(n));
  for(const t of ['tut','partlat','güllə'])b(t[0].toLocaleUpperCase('az')+t.slice(1),t===tool,()=>{tool=t;buttons();});
  b(paused?'Davam':'Dayandır',null,()=>{paused=!paused;buttons();});b('Yenidən',null,()=>start(name));
}
const size=()=>{const d=Math.min(devicePixelRatio||1,2);cv.width=innerWidth*d;cv.height=innerHeight*d;};addEventListener('resize',size);size();
const scale=()=>Math.min(cv.height/cam.h,cv.width/(cam.h*1.05));
const toWorld=e=>{const d=cv.width/innerWidth,s=scale();return[(e.clientX*d-cv.width/2)/s+cam.x,(cv.height/2-e.clientY*d)/s+cam.y];};
cv.onpointerdown=e=>{
  const[x,y]=toWorld(e);cv.setPointerCapture(e.pointerId);
  if(tool==='partlat'){w.explode(x,y,7,45);sparks.push({x,y,t:0,r:7});return;}
  if(tool==='güllə'){const x0=cam.x-cam.h*.7,y0=cam.y,d=Math.hypot(x-x0,y-y0)||1,id=ball(x0,y0,.18,{density:14,bullet:true,color:'#fff'});w.velocity(id,(x-x0)/d*220,(y-y0)/d*220);return;}
  const id=w.pick(x,y);if(id>=0)grab={j:w.joint('drag',ground,id,{at:[x,y]}),x,y};
};
cv.onpointermove=e=>{if(grab){[grab.x,grab.y]=toWorld(e);w.drag(grab.j,grab.x,grab.y);}};
cv.onpointerup=cv.onpointercancel=()=>{if(grab){w.unjoin(grab.j);grab=null;}};
const held=new Set();addEventListener('keydown',e=>{held.add(e.code);if(e.code==='Space'){e.preventDefault();if(!e.repeat){paused=!paused;buttons();}}});addEventListener('keyup',e=>held.delete(e.code));addEventListener('blur',()=>held.clear());
for(const[id,k]of[['go','ArrowRight'],['back','ArrowLeft']]){$(id).onpointerdown=()=>held.add(k);$(id).onpointerup=$(id).onpointerleave=()=>held.delete(k);}
function outline(s){const p=s.points;if(p.length===1){c.moveTo(s.radius,0);c.arc(0,0,s.radius,0,7);c.moveTo(0,0);c.lineTo(s.radius,0);return;}
  if(p.length===2){const[a,b]=p,t=Math.atan2(b[1]-a[1],b[0]-a[0]);c.arc(...a,s.radius,t+Math.PI/2,t+Math.PI*1.5);c.arc(...b,s.radius,t-Math.PI/2,t+Math.PI/2);c.closePath();return;}
  p.forEach((q,i)=>i?c.lineTo(...q):c.moveTo(...q));c.closePath();}
function draw(){
  const s=scale(),v=w.view(),W=cv.width,H=cv.height;c.setTransform(1,0,0,1,0,0);c.fillStyle='#14181d';c.fillRect(0,0,W,H);
  const X=x=>W/2+(x-cam.x)*s,Y=y=>H/2-(y-cam.y)*s;c.lineWidth=1.2/s;c.strokeStyle='#14181d';
  for(let i=0;i<shapes.length;i++){const q=shapes[i],o=i*8;if(!q||!v[o+7])continue;const px=X(v[o]),py=Y(v[o+1]);if(q.points.length&&q.color!=='#3b4652'&&(px<-99||px>W+99||py<-99||py>H+99))continue;
    c.setTransform(v[o+2]*s,-v[o+3]*s,-v[o+3]*s,-v[o+2]*s,px,py);c.globalAlpha=v[o+7]===2?.62:1;c.fillStyle=q.color;c.beginPath();outline(q);c.fill();c.stroke();}
  c.globalAlpha=1;c.setTransform(1,0,0,1,0,0);
  for(const b of soft){c.beginPath();const n=b.ring.length,p=i=>{const o=b.ring[(i+n)%n]*8;return[X(v[o]),Y(v[o+1])];};
    for(let i=0;i<n;i++){const a=p(i),d=p(i+1);const m=[(a[0]+d[0])/2,(a[1]+d[1])/2];if(!i)c.moveTo(...m);const e=p(i+2);c.quadraticCurveTo(...d,(d[0]+e[0])/2,(d[1]+e[1])/2);}
    c.closePath();c.lineJoin='round';c.fillStyle=c.strokeStyle=b.color;c.lineWidth=b.size*2*s;c.stroke();c.fill();}
  sparks=sparks.filter(k=>(k.t+=.05)<1);for(const k of sparks){c.beginPath();c.arc(X(k.x),Y(k.y),k.r*Math.sqrt(k.t)*s,0,7);c.strokeStyle=`rgba(242,184,75,${1-k.t})`;c.lineWidth=5;c.stroke();}
  if(grab){c.beginPath();c.arc(X(grab.x),Y(grab.y),6,0,7);c.fillStyle='#f2b84b';c.fill();}
  let alive=0,awake=0;for(let i=7;i<v.length;i+=8){if(v[i]&&v[i]<3)alive++;if(v[i]===1)awake++;}
  $('info').innerHTML=`<b>${ms.toFixed(2)} ms</b> / addım · ${alive} cisim · ${awake} oyaq · ${w.contacts} toxunma${car?' · ← → ilə sür':''}`;
}
let last=0,acc=0;
function frame(t){
  requestAnimationFrame(frame);if(!w)return;acc=Math.min(acc+(t-last)/1000,.05);last=t;
  if(paused)acc=0;
  for(;acc>=1/60;acc-=1/60){
    if(car){const d=(held.has('ArrowRight')||held.has('KeyD')?1:0)-(held.has('ArrowLeft')||held.has('KeyA')?1:0);for(const j of car.wheels)w.motor(j,-d*22,d?8:4);
      const v=w.view(),o=car.body*8;w.force(car.body,0,0,-Math.atan2(v[o+3],v[o+2])*30-v[o+6]*9);
    }
    const a=performance.now();w.step(1/60);ms+=(performance.now()-a-ms)*.08;
  }
  if(follow){const v=w.view(),o=car.body*8;cam.x+=(v[o]+3-cam.x)*.08;cam.y+=(v[o+1]+2-cam.y)*.05;}
  draw();
}
await start('Piramida');requestAnimationFrame(frame);
window.demo={start,get w(){return w;},get ms(){return ms;},held,get car(){return car;},scenes:Object.keys(SCENES)};
