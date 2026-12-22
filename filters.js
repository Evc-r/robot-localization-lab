'use strict';
const Est=(M=>{
const {zero,I,diag,add,scale,dot,mv,T,mul,plus,sand,outer,wrap,chol,solve,stable}=M;
function diff(a,b,index){const d=add(a,b,-1);if(index>=0)d[index]=wrap(d[index]);return d}
function sigma(x,P){
 const n=x.length,points=[x],columns=T(chol(P));
 for(const c of columns)for(const sign of [-1,1])points.push(add(x,c,sign*Math.sqrt(n+1)));
 return points;
}
// Scaled unscented transform: alpha=1, beta=2, kappa=1.
function transform(x,P,fn,angle){
 const n=x.length,X=sigma(x,P),Y=X.map(fn);
 const weight=i=>(i===0?1:.5)/(n+1);
 const mean=Y.reduce((a,y,i)=>add(a,diff(y,Y[0],angle),weight(i)),Y[0].slice());
 if(angle>=0)mean[angle]=wrap(mean[angle]);
 let cov=diag(zero(mean.length)),cross=x.map(()=>zero(mean.length));
 Y.forEach((y,i)=>{
  const d=diff(y,mean,angle),w=weight(i)+(i===0?2:0);
  cov=plus(cov,outer(d,d),w);cross=plus(cross,outer(diff(X[i],x,2),d),w);
 });
 return {mean,cov,cross,X};
}
// Midpoint integration with forward acceleration as a measured input.
function motion(x,dt,a){
 const [px,py,h,v,w,b]=x,r=h+w*dt/2,c=Math.cos(r),s=Math.sin(r),l=(v+a*dt/2)*dt;
 const next=[px+l*c,py+l*s,wrap(h+w*dt),v+a*dt,w,b];
 const F=I(6);
 F[0][2]=-l*s;F[1][2]=l*c;F[0][3]=dt*c;F[1][3]=dt*s;
 F[0][4]=-l*s*dt/2;F[1][4]=l*c*dt/2;F[2][4]=dt;
 return {next,F,B:[[dt*dt*c/2],[dt*dt*s/2],[0],[dt],[0],[0]]};
}
function observe(x,m,base){
 const H=[zero(x.length),zero(x.length)];
 if(m.type==='GPS'){H[0][0]=H[1][1]=1}
 if(m.type==='Wheels'){H[0][3]=H[1][3]=1;H[0][4]=-base/2;H[1][4]=base/2}
 if(m.type==='IMU'){H[0][4]=H[0][5]=1;H.pop()}
 if(m.type==='Beacon'){
  const dx=m.at[0]-x[0],dy=m.at[1]-x[1],q=Math.max(1e-10,dx*dx+dy*dy),r=Math.sqrt(q);
  H[0][0]=-dx/r;H[0][1]=-dy/r;H[1][0]=dy/q;H[1][1]=-dx/q;H[1][2]=-1;
  return {H,z:[r,wrap(Math.atan2(dy,dx)-x[2])]};
 }
 return {H,z:mv(H,x)};
}
class Filter{
 constructor(kind,o){
  this.kind=kind;this.linear=kind==='KF';this.uk=kind==='UKF';
  this.x=this.linear?[o.initial,0,0,0]:[o.initial,0,0,0,0,0];
  this.P=diag((this.linear?[1,1,1,1]:[1,1,.05,1,.5,.01]).map(v=>v*o.p));
  this.ms=this.nis=this.count=this.rejected=0;this.phase='Initial';
 }
 predict(dt,a,o){
  let {F,B,next}=this.linear?{F:I(4),B:[[dt*dt/2,0],[0,dt*dt/2],[dt,0],[0,dt]]}:motion(this.x,dt,a);
  this.u=this.linear?[0,0]:[a];
  if(this.linear){F[0][2]=F[1][3]=dt;next=add(mv(F,this.x),mv(B,this.u))}
  const Q=diag(scale(this.linear?[.002,.002,.65,.65]:[.0005,.0005,.001,.04,.32,.00002],dt*o.q));
  const ut=this.uk?transform(this.x,this.P,x=>motion(x,dt,a).next,2):null;
  this.x=ut?ut.mean:next;
  this.P=stable(plus(ut?ut.cov:sand(F,this.P),Q));
  Object.assign(this,{F,B,Q,pred:this.x,prior:this.P,points:ut?.X,phase:'Predict',update:null});
 }
 correct(m,o){
  if(this.linear&&m.type!=='GPS')return;
  const {H,z}=observe(this.x,m,o.base),angle=m.type==='Beacon'?1:-1;
  const R=diag(m.sd.map(v=>v*v*o.r));
  const ut=this.uk?transform(this.x,this.P,x=>observe(x,m,o.base).z,angle):null;
  const S=stable(plus(ut?ut.cov:sand(H,this.P),R)),C=ut?ut.cross:mul(this.P,T(H));
  const K=C.map(row=>solve(S,row)),y=diff(m.z,ut?ut.mean:z,angle);
  const nis=dot(y,solve(S,y)),reject=o.gate&&m.type==='GPS'&&nis>o.threshold;
  this.nis+=nis;this.count++;
  this.lastUpdate=this.update={H,R,y,S,K,nis,reject,z:m.z,before:this.P};
  this.phase=m.type+(reject?' rejected':' update');
  if(reject){this.rejected++;return}
  this.x=add(this.x,mv(K,y));if(!this.linear)this.x[2]=wrap(this.x[2]);
  const A=plus(I(this.x.length),mul(K,H),-1);
  this.P=stable(this.uk?plus(this.P,sand(K,S),-1):plus(sand(A,this.P),sand(K,R)));
 }
}
return {Filter,motion,observe,sigma,transform,diff};
})(typeof module==='undefined'?Mat:require('./math'));
if(typeof module!=='undefined')module.exports=Est;
