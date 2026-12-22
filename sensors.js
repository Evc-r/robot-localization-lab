'use strict';
const Sensors=(M=>{
const types=['Wheels','IMU','GPS','Beacon'];
function generator(seed){
 let state=seed>>>0;
 return ()=>{state=(Math.imul(1664525,state)+1013904223)>>>0;return state/4294967296};
}
class Suite{
 constructor(seed){
  this.rng=types.map((_,i)=>generator(seed+317*i));
  this.next=[0,0,0,0];this.until=[0,0,0,0];this.lastV=0;this.lastT=0;
 }
 sample(t,x,o,beacons){
  const out=[],[px,py,h,v,w]=x;
  types.forEach((type,i)=>{
   if(t+1e-9<this.next[i])return;
   const period=1/o[type+'Hz'];
   this.next[i]=this.next[i]===0?t+period:Math.max(t+1e-10,this.next[i]+period);
   const rand=this.rng[i],g=()=>Math.sqrt(-2*Math.log(1-rand()))*Math.cos(2*Math.PI*rand());
   if(!o[type]||this.until[i]>t||rand()<o.dropout)return;
   switch(type){
    case 'Wheels':{
     const l=v-w*o.base/2,r=v+w*o.base/2;
     out.push({type,z:[l+g()*o.enc,r*(1+o.drift)+g()*o.enc],sd:[o.enc,o.enc]});break;
    }
    case 'IMU':{
     const acc=(v-this.lastV)/Math.max(.001,t-this.lastT)+g()*o.acc;
     this.lastV=v;this.lastT=t;
     out.push({type,z:[w+o.bias+t*o.walk+g()*o.gyro],acc,sd:[o.gyro]});break;
    }
    case 'GPS':{
     const noise=o.gps+(rand()<o.outlier?5:0);
     out.push({type,z:[px+noise*g(),py+noise*g()],sd:[o.gps,o.gps]});break;
    }
    case 'Beacon':
     beacons.forEach(at=>{
      const dx=at[0]-px,dy=at[1]-py,r=Math.hypot(dx,dy),b=M.wrap(Math.atan2(dy,dx)-h);
      if(r<=o.range&&r>.1&&Math.abs(b)<=o.fov*Math.PI/360)
       out.push({type,at:at.slice(),z:[Math.max(0,r+g()*o.distance),M.wrap(b+g()*o.bearing)],sd:[o.distance,o.bearing]});
     });
   }
  });return out;
 }
}
return {types,generator,Suite};
})(typeof module==='undefined'?Mat:require('./math'));
if(typeof module!=='undefined')module.exports=Sensors;
