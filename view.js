'use strict';
const Plot=(()=>{
 const colors=['#cc651b','#9262bb','#007b82','#1166dc','#bd3469'],truth='#182432';
 function open(el){
  const w=el.clientWidth,h=el.clientHeight,d=devicePixelRatio;
  el.width=w*d;el.height=h*d;
  const c=el.getContext('2d');c.scale(d,d);c.font='12px Arial';return {c,w,h};
 }
 let world;
 function map(el,s,opt){
  const {c,w,h}=open(el),k=Math.min((w-30)/18,(h-32)/12),at=([x,y])=>[w/2+x*k,h/2-y*k];
  world=([x,y])=>[Math.max(-8.7,Math.min(8.7,(x-w/2)/k)),Math.max(-5.7,Math.min(5.7,(h/2-y)/k))];
  function line(P,color,width=1,dash=[]){
   c.strokeStyle=color;c.lineWidth=width;c.setLineDash(dash);c.beginPath();
   for(const p of P)if(p)c.lineTo(...at(p));c.stroke();c.setLineDash([]);
  }
  function circle(p,r,color,fill){
   c.beginPath();c.arc(...at(p),r,0,Math.PI*2);c.strokeStyle=color;c.lineWidth=1.5;
   if(fill){c.fillStyle=fill;c.fill()}c.stroke();
  }
  c.fillStyle='#768598';
  for(let j=-9;j<=9;j++){
   const col=j===0?'#b2bfcc':'#e7edf2';
   line([[j,-6],[j,6]],col);
   if(!(j%2))c.fillText(j,at([j,0])[0]-4,at([0,-6])[1]+13);
   if(Math.abs(j)<=6){line([[-9,j],[9,j]],col);if(!(j%2))c.fillText(j,at([-9,0])[0]-15,at([0,j])[1]+4)}
  }
  c.fillText('x (m)',w-36,h-5);c.fillText('y (m)',8,12);
  if(s.o.blocks)Lab.obstacles.forEach(([x,y,r])=>circle([x,y],k*r,'#8998ab','#e2e7ed'));
  line(s.o.path==='Waypoints'?s.path:[...s.path,s.path[0]],'#98a5b3',1.6,[5,5]);
  if(s.o.path==='Waypoints')s.path.forEach((p,i)=>circle(p,4,'#697888',i===s.index?'#697888':'white'));
  for(const [i,p] of s.marks.entries()){
   const [x,y]=at(p);c.save();c.translate(x,y);c.rotate(Math.PI/4);c.fillStyle='#496177';c.fillRect(-5,-5,10,10);c.restore();
   c.fillStyle='#51657c';c.fillText('L'+(i+1),x+9,y-6);
  }
  const history=s.history.slice(-1600);
  if(opt.visible[0])for(const p of s.gps.slice(-65))circle(p,2.3,'#d36d2690','#ffb36e56');
  if(opt.truth)line(history.map(r=>r.truth),truth,2);
  for(let i=1;i<5;i++)if(opt.visible[i]){
   line(history.map(r=>r.points[i]),colors[i],i===opt.index?2.3:1.6,i===1?[6,4]:[]);
   circle(i===1?s.dead:s.filters[i-2].x,4,colors[i],'white');
  }
  const f=s.filters[opt.index-2],p=f.x;

  if(opt.ellipse){
   const [a,b]=f.ellipse.radii;
   c.beginPath();c.ellipse(...at(p),a*k,b*k,-f.ellipse.angle,0,2*Math.PI);
   c.fillStyle=colors[opt.index]+'20';c.strokeStyle=colors[opt.index];c.fill();c.stroke();
  }
  if(opt.rays&&s.o.Beacon&&s.latest.Beacon&&s.sensor.until[3]<=s.t){
   const [range,bearing]=s.latest.Beacon.z,h=(f.linear?s.dead[2]:f.x[2])+bearing;
   const hit=[p[0]+range*Math.cos(h),p[1]+range*Math.sin(h)];
   line([p,hit],'#138574',1.5,[4,3]);circle(hit,4,'#138574');
  }
  if(opt.truth){
   const [x,y]=at(s.truth),h=s.truth[2];
   circle(s.truth,10,truth,'white');c.beginPath();c.moveTo(x,y);
   c.lineTo(x+16*Math.cos(h),y-16*Math.sin(h));c.strokeStyle=truth;c.lineWidth=3;c.stroke();
  }
 }
 function graph(el,rows,indices,hover,spread){
  const {c,w,h}=open(el),W=w-64,H=h-40;
  if(!rows.length||W<=0||H<=0)return;
  const curves=indices.map(i=>({color:colors[i],values:rows.map(r=>spread?r.sigma[i]:r.errors[i])}));
  if(spread)curves.unshift({color:'#9aaaba',values:rows.map(r=>r.prior[indices[0]-2])});
  const max=Math.max(.01,...curves.map(t=>t.values.reduce((a,b)=>Math.max(a,b||0),0)));
  const X=i=>46+W*i/Math.max(1,rows.length-1),Y=v=>14+H*(1-v/max);
  c.fillStyle='#647688';c.strokeStyle='#e2e7ed';
  for(let i=0;i<=3;i++){
   const v=max*i/3,y=Y(v);
   c.fillText(v.toFixed(2),3,y+4);c.beginPath();c.moveTo(46,y);c.lineTo(w-18,y);c.stroke();
  }
  c.fillText(rows[0].t.toFixed(1)+' s',45,h-5);c.fillText(rows.at(-1).t.toFixed(1)+' s',w-54,h-5);
  if(spread){
   c.beginPath();rows.forEach((r,i)=>{c.moveTo(X(i),Y(curves[0].values[i]));c.lineTo(X(i),Y(curves[1].values[i]))});c.stroke();
  }
  for(const {color,values} of curves){
   c.strokeStyle=color;c.lineWidth=1.6;c.beginPath();
   values.forEach((v,i)=>{if(v!=null)c.lineTo(X(i),Y(v))});c.stroke();
  }
  if(Number.isFinite(hover)){
   const i=Math.round(Math.max(0,Math.min(1,(hover-46)/W))*(rows.length-1));
   c.strokeStyle='#607184';c.beginPath();c.moveTo(X(i),10);c.lineTo(X(i),h-25);c.stroke();
   const x=X(i)>w/2?X(i)-110:X(i)+6;
   c.fillStyle='#fffffff0';c.fillRect(x,5,104,18*(curves.length+1));
   c.fillStyle=truth;c.fillText(rows[i].t.toFixed(2)+' s',x+4,19);
   curves.forEach(({values,color},j)=>{c.fillStyle=color;c.fillText((spread?['Prior','Post'][j]:Lab.names[indices[j]])+' '+(values[i]?.toFixed(3)??'-'),x+4,36+17*j)});
  }
 }
 return {map,graph,colors,world:p=>world(p)};
})();
