const test=require('node:test'),assert=require('node:assert/strict');
const M=require('./math'),E=require('./filters'),Lab=require('./simulation');
const o=Lab.defaults(),close=(a,b,t=1e-7)=>assert.ok(Math.abs(a-b)<t,a+' vs '+b);
test('Cholesky solves a correlated system',()=>{
 const A=[[4,2],[2,3]],L=M.chol(A);
 close(M.mul(L,M.T(L))[1][1],3);
 close(M.solve(A,[6,5])[0],1);
});
test('angle crosses the cut',()=>close(M.wrap(2*Math.PI-.1),-.1));
test('differential drive exact quarter circle',()=>{
 const p=Lab.drive([0,0,0],.5,1.5,1,Math.PI/2);
 close(p[0],1);close(p[1],1);close(p[2],Math.PI/2);
});
test('linear FPF transpose and additive Q',()=>{
 const f=new E.Filter('KF',o);f.x=[1,2,3,4];f.predict(.5,0,o);
 close(f.x[0],2.5);close(f.P[0][0],1.251);close(f.P[0][2],.5);
});
const gps={type:'GPS',z:[2,0],sd:[1,1]};
for(const kind of ['KF','EKF','UKF'])test(kind+' equal variance halves uncertainty',()=>{
 const f=new E.Filter(kind,{...o,initial:0});
 f.correct(gps,o);close(f.x[0],1);close(f.P[0][0],.5);close(f.update.nis,2);
});
test('GPS innovation gate leaves posterior unchanged',()=>{
 const f=new E.Filter('EKF',o);f.correct({...gps,z:[100,3]},o);
 close(f.x[0],o.initial);assert.equal(f.rejected,1);
});
const x=[1,2,.4,1.1,.7,.05];
function jacobian(fn,J){
 M.I(6).forEach((e,i)=>{
 const a=fn(M.add(x,e,1e-6)),b=fn(M.add(x,e,-1e-6));
 a.forEach((v,j)=>close((v-b[j])/2e-6,J[j][i]));
 });
}
test('motion derivative',()=>jacobian(p=>E.motion(p,.1,.4).next,E.motion(x,.1,.4).F));
for(const type of ['GPS','IMU','Beacon','Wheels'])test(type+' derivative',()=>{
 const fn=p=>E.observe(p,{type,at:[3,4]},o.base);jacobian(p=>fn(p).z,fn(x).H);
});
test('unscented identity preserves moments',()=>{
 const u=E.transform(x,M.I(6),p=>p,2);
 x.forEach((v,i)=>{close(u.mean[i],v);close(u.cov[i][i],1)});
});
test('individual events equal one complete tick',()=>{
 const a=new Lab.Simulation(o),b=new Lab.Simulation(o);a.tick();b.advance();assert.equal(b.event,'Prediction');
 while(b.queue.length)b.advance();
 assert.deepEqual(a.history,b.history);
});
test('identical seeds reproduce trajectory and sensor sequence',()=>{
 const a=new Lab.Simulation(o),b=new Lab.Simulation(o);
 for(let i=0;i<60;i++){a.tick();b.tick()}
 assert.deepEqual(a.history,b.history);assert.deepEqual(a.latest,b.latest);
});
test('outage suppresses GPS then restores it',()=>{
 const a=new Lab.Simulation(o);a.outage(2,1);
 for(let i=0;i<19;i++)a.tick();assert.equal(a.gps.length,0);
 for(let i=0;i<12;i++)a.tick();assert.ok(a.gps.length>0);
});
test('all sensors off allows prediction only',()=>{
 const a=new Lab.Simulation({...o,Wheels:false,IMU:false,GPS:false,Beacon:false});a.tick();
 assert.ok(a.filters.every(f=>f.count===0&&f.P[0][0]>1));
});
test('straight noiseless run matches analytical position',()=>{
 const a=new Lab.Simulation({...o,path:'Manual',speed:1,slip:0,drift:0,enc:0,WheelsHz:20});
 a.keys.add('w');for(let i=0;i<40;i++)a.tick();close(a.truth[0],2);close(a.dead[0],2);
});
test('posterior stays symmetric positive definite across all presets',()=>{
 for(const config of Object.values(Lab.cases)){
  const a=new Lab.Simulation({...o,...config});
  for(let i=0;i<600;i++){
   a.tick();
   for(const f of a.filters){
    M.chol(f.P);assert.ok(f.x.every(Number.isFinite));close(f.P[0][1],f.P[1][0]);
   }
  }
 }
});
