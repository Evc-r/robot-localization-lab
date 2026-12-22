'use strict';
const Lab=((M,E,S)=>{
const {wrap,solve,dot,add}=M;
const names=['GPS','Odometry','KF','EKF','UKF'];
const defaults=()=>({seed:42,dt:.05,base:.48,speed:1.3,turn:1.7,path:'Figure eight',q:1,r:1,p:1,initial:.35,
 Wheels:true,IMU:true,GPS:true,Beacon:true,WheelsHz:20,IMUHz:20,GPSHz:2,BeaconHz:2,
 enc:.035,drift:.012,slip:.02,bias:.015,walk:.0004,gyro:.025,acc:.08,gps:.55,outlier:0,range:7,distance:.14,bearing:.04,fov:360,dropout:0,gate:true,threshold:9.21,loss:false,blocks:false});
const cases={
 'Complementary sensors':{},'High GPS noise':{gps:2,Beacon:false},'GPS blackout':{loss:true,Beacon:false},
 'Encoder drift':{drift:.09},'Gyro bias':{bias:.15,walk:.004,Wheels:false,Beacon:false},
 'Underestimated Q':{q:.01},'Underestimated R':{r:.02},'Poor starting pose':{initial:4,p:8},
 'Sharp turns':{path:'Random',speed:2.3,turn:3},'GPS outliers':{outlier:.25,gate:true}
};
const beacons=()=>[[-6,-3],[5,4],[6,-3],[-4,4],[0,-4]];
const obstacles=[[-3,1,.65],[3,-1,.7]];
function route(path,seed){
 const rand=S.generator(seed+77);
 if(path==='Random')return M.range(12).map(()=>[rand()*12-6,rand()*8-4]);
 if(['Manual','Waypoints'].includes(path))return [];
 return M.range(100).map(i=>{const t=i*Math.PI/50;return path==='Circle'?[3.6*Math.sin(t),3.6*Math.cos(t)]:[5.8*Math.sin(t),3.3*Math.sin(2*t)]});
}
function drive(x,left,right,b,dt){
 const v=(left+right)/2,w=(right-left)/b,a=w*dt/2,l=v*dt*(Math.abs(a)<1e-9?1:Math.sin(a)/a);
 return [x[0]+l*Math.cos(x[2]+a),x[1]+l*Math.sin(x[2]+a),wrap(x[2]+2*a),v,w];
}
function controller(sim){
 const {o,path,truth:x,keys}=sim;
 if(o.path==='Manual')return [o.speed*(+keys.has('w')-keys.has('s')),o.turn*(+keys.has('a')-keys.has('d'))];
 if(!path.length)return [0,0];
 let p=path[sim.index];
 if(Math.hypot(p[0]-x[0],p[1]-x[1])<.46){
  if(o.path==='Waypoints'&&sim.index===path.length-1)return [0,0];
  sim.index=(sim.index+1)%path.length;p=path[sim.index];
 }
 const e=wrap(Math.atan2(p[1]-x[1],p[0]-x[0])-x[2]);
 return [o.speed*Math.max(0,Math.cos(e)),Math.max(-o.turn,Math.min(o.turn,3*e))];
}
class Simulation{
 constructor(o){
  this.o=o;this.t=0;this.truth=[0,0,0,0,0];this.dead=[0,0,0,0,0];this.sensor=new S.Suite(o.seed);
  this.keys=new Set();this.marks=beacons();this.setPath();this.queue=[];this.latest={};this.history=[];this.gps=[];this.acc=0;
  this.filters=names.slice(2).map(n=>new E.Filter(n,o));
  this.stats=names.map(()=>({n:0,sum:0,angle:0,max:0,nees:0,ms:0,recovery:null}));
  this.event='Ready';this.lossEnd=null;this.wheels=[0,0];
 }
 setPath(){this.path=route(this.o.path,this.o.seed);this.index=0}
 outage(i,duration){
  this.sensor.until[i]=this.t+duration;
  if(i===2){this.lossEnd=this.t+duration;this.stats.forEach(a=>a.recovery=null)}
 }
 begin(){
  const {o}=this,dt=o.dt;
  if(o.loss&&this.t+dt>=8&&!this.autoLoss){this.autoLoss=true;this.outage(2,10)}
  const [v,w]=controller(this),l=v-w*o.base/2,r=v+w*o.base/2;
  const prev=this.truth;
  let x=drive(prev,l,r,o.base,dt);
  if(Math.abs(x[0])>8.8||Math.abs(x[1])>5.8||(o.blocks&&obstacles.some(([a,b,R])=>Math.hypot(x[0]-a,x[1]-b)<R+.18))){
   x=drive(prev,-w*o.base/2,w*o.base/2,o.base,dt);
  }
  this.truth=x;this.t+=dt;
  this.queue=this.sensor.sample(this.t,x,o,this.marks);
  const imu=this.queue.find(m=>m.type==='IMU');
  if(imu){this.acc=imu.acc;this.accTime=this.t}
  const a=o.IMU&&this.t-this.accTime<1.5/o.IMUHz?this.acc:0;
  const wheel=this.queue.find(m=>m.type==='Wheels');
  if(wheel){
   wheel.z[0]+=o.slip*Math.abs(v)*Math.sin(this.t*1.7);
   this.wheels=wheel.z;this.wheelTime=this.t;
  }
  const start=performance.now();
  if(o.Wheels&&this.t-this.wheelTime<1.5/o.WheelsHz)this.dead=drive(this.dead,...this.wheels,o.base,dt);
  this.stats[1].ms+=performance.now()-start;
  this.filters.forEach(f=>{const t=performance.now();f.predict(dt,a,o);f.ms+=performance.now()-t});
  this.event='Prediction';
 }
 advance(){
  if(!this.queue.length)this.begin();
  else{
   const m=this.queue.shift();this.latest[m.type]=m;this.event=m.type+' measurement';
   if(m.type==='GPS'){this.gps.push(m.z);if(this.gps.length>300)this.gps.shift()}
   this.filters.forEach(f=>{const start=performance.now();f.correct(m,this.o);f.ms+=performance.now()-start});
  }
  if(!this.queue.length)this.record();
 }
 tick(){do{this.advance()}while(this.queue.length)}
 record(){
  const x=this.truth,row={t:this.t,truth:x,prior:this.filters.map(f=>Math.sqrt(f.prior[0][0]+f.prior[1][1])),points:[],errors:[],sigma:[]};
  const points=[this.gps.at(-1),this.dead,...this.filters.map(f=>f.x)];
  points.forEach((p,i)=>{
   row.points.push(p);
   if(!p){row.errors.push(null);return}
   const f=this.filters[i-2],a=this.stats[i],v=f?.linear?[x[0],x[1],x[3]*Math.cos(x[2]),x[3]*Math.sin(x[2])]:[...x,this.o.bias+this.o.walk*this.t];
   const d=E.diff(p,v,f?.linear||i===0?-1:2),err=Math.hypot(d[0],d[1]);
   row.errors.push(err);a.n++;a.sum+=err**2;a.max=Math.max(a.max,err);
   if(i!==0&&!f?.linear)a.angle+=d[2]**2;
   if(f){a.nees+=dot(d,solve(f.P,d));row.sigma[i]=Math.sqrt(f.P[0][0]+f.P[1][1])}
   if(this.lossEnd!==null&&this.t>=this.lossEnd&&err<.5&&a.recovery===null)a.recovery=this.t-this.lossEnd;
  });
  this.history.push(row);
 }
 metrics(){
  return this.stats.map((a,i)=>{
   const f=this.filters[i-2];
   return [Math.sqrt(a.sum/a.n),i===0||i===2?NaN:Math.sqrt(a.angle/a.n)*180/Math.PI,a.max,
    f?Math.sqrt(f.P[0][0]+f.P[1][1]):NaN,f?.ms??(i===1?a.ms:NaN),a.recovery??NaN,
    f?a.nees/a.n:NaN,f?f.nis/f.count:NaN];
  });
 }
}
return {Simulation,drive,defaults,cases,names,obstacles};
})(...(typeof module==='undefined'?[Mat,Est,Sensors]:[require('./math'),require('./filters'),require('./sensors')]));
if(typeof module!=='undefined')module.exports=Lab;
