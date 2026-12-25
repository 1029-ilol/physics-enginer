// Small wrapper over physics.wasm. Units: metres, kilograms, seconds; y points up.
// const world = await World.load('physics.wasm'); const b = world.box({x:0,y:5,w:1,h:1}); world.step(1/60);
const KIND={static:0,kinematic:1,dynamic:2};
const JOINT={distance:0,rope:1,hinge:2,weld:3,wheel:4,drag:5};
let modules=new Map();
export class World{
  static async load(url='physics.wasm',gravity=[0,-10]){
    if(!modules.has(url))modules.set(url,(async()=>{const r=await fetch(url);if(!r.ok)throw new Error(`${url}: ${r.status}`);return WebAssembly.compile(await r.arrayBuffer());})());
    return World.from(await modules.get(url),gravity);
  }
  static async from(module,gravity=[0,-10]){const i=await WebAssembly.instantiate(module,{});return new World(i.exports,gravity);}
  constructor(x,gravity){this.x=x;this.at=x.px_buf();x.px_reset(...gravity);}
  #buf(n=64){return new Float32Array(this.x.memory.buffer,this.at,n);}
  // points: [[x,y],...] 1 = circle, 2 = capsule, 3-8 = convex polygon; radius rounds the corners.
  body({points=[[0,0]],radius=0,x=0,y=0,angle=0,type='dynamic',density=1,friction=.6,bounce=0,group=0,bullet=false,sensor=false,gravity=1,damping=0}){
    if(points.length>8)throw new Error('A shape has at most 8 points');
    this.#buf().set(points.flat());
    const id=this.x.px_body(KIND[type],points.length,radius,x,y,angle,density,friction,bounce);
    if(id<0)throw new Error('Bad body: check the shape, density and position');
    if(group||bullet||sensor||gravity!==1||damping)this.x.px_flags(id,group,bullet,sensor,gravity,damping);
    return id;
  }
  box({w=1,h=1,...o}){return this.body({...o,points:[[-w/2,-h/2],[w/2,-h/2],[w/2,h/2],[-w/2,h/2]]});}
  circle({r=.5,...o}){return this.body({...o,points:[[0,0]],radius:r});}
  capsule({length=1,r=.25,...o}){return this.body({...o,points:[[0,-length/2],[0,length/2]],radius:r});}
  remove(id){this.x.px_remove(id);}
  shape(id){const n=this.x.px_shape(id),b=this.#buf();return{points:Array.from({length:n},(_,i)=>[b[i*2],b[i*2+1]]),radius:b[60]};}
  joint(type,a,b,{at,from=at,to=at,axis=[1,0],spring,limits,motor,breakForce,collide,length}){
    const j=this.x.px_joint(JOINT[type],a,b,...from,...to,...axis);if(j<0)throw new Error('Bad joint');
    const t=(what,v)=>v!==undefined&&this.x.px_tune(j,what,...v);
    t(0,spring);t(1,limits);t(2,motor);if(breakForce)t(3,[breakForce,0]);if(collide)t(4,[1,0]);if(length)t(6,[length,0]);
    return j;
  }
  motor(j,speed,torque){this.x.px_tune(j,2,speed,torque);}
  drag(j,x,y){this.x.px_tune(j,5,x,y);}
  breakForce(j,f){this.x.px_tune(j,3,f,0);}
  unjoin(j){this.x.px_unjoin(j);}
  joined(j){return this.x.px_joined(j)===1;}
  // A soft blob: a ring of small circles held by springs to each other and to a centre.
  soft({x,y,r=1,parts=14,spring=[7,.5],density=.6}){
    const s=r*Math.sin(Math.PI/parts)*.95,centre=this.circle({x,y,r:r*.35,density:density*.5}),ring=[];
    for(let i=0;i<parts;i++){const a=i/parts*2*Math.PI;ring.push(this.circle({x:x+Math.cos(a)*r,y:y+Math.sin(a)*r,r:s,density,friction:.8}));}
    const p=i=>{const a=i/parts*2*Math.PI;return[x+Math.cos(a)*r,y+Math.sin(a)*r];};
    for(let i=0;i<parts;i++){
      this.joint('distance',ring[i],ring[(i+1)%parts],{from:p(i),to:p(i+1),spring:[20,1]});
      this.joint('distance',ring[i],ring[(i+2)%parts],{from:p(i),to:p(i+2),spring:[12,1]});
      this.joint('distance',centre,ring[i],{from:[x,y],to:p(i),spring});
    }
    return{centre,ring,size:s};
  }
  step(dt=1/60,sub=4){this.x.px_step(dt,sub);}
  velocity(id,x,y,w=0){this.x.px_velocity(id,x,y,w);}
  force(id,x,y,torque=0){this.x.px_force(id,x,y,torque);}
  impulse(id,x,y,px,py){this.x.px_impulse(id,x,y,px,py);}
  explode(x,y,radius,power){this.x.px_explode(x,y,radius,power);}
  gravity(x,y){this.x.px_gravity(x,y);}
  pick(x,y){return this.x.px_at(x,y);}
  ray(x,y,dx,dy,skip=-1){const id=this.x.px_ray(x,y,dx,dy,skip);if(id<0)return null;const b=this.#buf();return{id,x:x+dx*b[0],y:y+dy*b[0],nx:b[1],ny:b[2]};}
  get count(){return this.x.px_count();}
  get contacts(){return this.x.px_contacts();}
  // Eight numbers per body: x, y, cos, sin, vx, vy, spin, state (0 gone, 1 awake, 2 asleep, 3 static). Read it before the next call.
  view(){const p=this.x.px_view();return new Float32Array(this.x.memory.buffer,p,this.count*8);}
  hits(){const p=this.x.px_events(),n=this.#buf()[0],v=new Float32Array(this.x.memory.buffer,p,n*5);return Array.from({length:n},(_,i)=>({x:v[i*5],y:v[i*5+1],speed:v[i*5+2],a:v[i*5+3],b:v[i*5+4]}));}
}
