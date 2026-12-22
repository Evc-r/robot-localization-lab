'use strict';
const $=id=>document.getElementById(id),fmt=(v,n=3)=>Number.isFinite(v)?v.toFixed(n):'—';
const Lab={...config,defaults:()=>structuredClone(config.o)},Sensors={types:['Wheels','IMU','GPS','Beacon']};
const keys=new Set();
let generation=0,busy=false,editing=0;
async function send(action='tick',steps=0,extra={}){
 const id=generation,version=editing;
 const data=await request({action,steps,o,keys:[...keys],...extra});
 if(generation!==id)return;
 const history=action==='reset'?[]:s.history;
 history.push(...data.history);
 if((version!==editing||drag>=0)&&s){data.path=s.path;data.marks=s.marks}
 s={...data,history,o};dirty=true;
}
function edit(extra={}){
 editing++;
 return send('edit',0,{marks:s.marks,path:o.path==='Waypoints'?s.path:undefined,...extra});
}
let o=Lab.defaults(),s,running=true,selected=3,dirty=true,comparison=null,solo=-1;
const fields=[],visible=[true,true,false,true,false];
function input(parent,key,name,min,max,step){
 const row=document.createElement('label');
 row.innerHTML=name+'<input type="range"><input type="number">';$(parent).append(row);
 for(const el of row.children){
  Object.assign(el,{min,max,step});el.setAttribute('aria-label',name);
  el[el.type==='number'?'onchange':'oninput']=()=>{
   o[key]=Math.max(min,Math.min(max,+el.value||0));
   if(key==='p'||key==='initial')restart(true);
   sync();dirty=true;
  };
 }
 fields.push(()=>{for(const el of row.children)el.value=o[key]});
}
for(const spec of [['speed','Speed m/s',0,3,.1],['turn','Turn rad/s',.1,4,.1],['base','Wheelbase m',.2,1,.01],['dt','Step s',.01,.2,.01]])input('drive',...spec);
for(const spec of [['gps','GPS σ m',.02,5,.01],['outlier','Outlier prob.',0,.8,.01],['enc','Wheel σ m/s',.001,.5,.001],['drift','Right drift',-.2,.2,.001],['slip','Slip fraction',0,.5,.01],['gyro','Gyro σ rad/s',.001,.3,.001],['bias','Bias rad/s',-.5,.5,.005],['walk','Drift rad/s²',-.02,.02,.0001],['acc','Accel σ m/s²',.001,2,.01],['distance','Range σ m',.01,2,.01],['bearing','Bearing σ rad',.001,.5,.001],['range','Detection m',1,25,.5],['fov','FOV °',10,360,5],['dropout','Drop prob.',0,1,.01]])input('noise',...spec);
for(const spec of [['q','Q scale',.01,10,.01],['r','R scale',.01,10,.01],['p','Initial P ×',.01,12,.01],['initial','Initial x m',-6,6,.1],['threshold','NIS limit',1,50,.1]])input('assume',...spec);
Sensors.types.forEach((type,i)=>{
 const row=document.createElement('div');
 row.innerHTML='<label><input type="checkbox">'+type+'</label><input type="number" min="0.2" max="100" step=".2" aria-label="'+type+' Hz"><button>Off 5 s</button>';
 $('sensors').append(row);
 const [enabled,hz]=row.querySelectorAll('input'),button=row.lastChild;
 enabled.onchange=()=>{o[type]=enabled.checked;dirty=true};
 hz.onchange=()=>{o[type+'Hz']=Math.max(.2,Math.min(100,+hz.value));edit();sync()};
 button.onclick=()=>{send("edit",0,{outages:[i]});dirty=true};
 fields.push(()=>{enabled.checked=o[type];hz.value=o[type+'Hz']});
});
const options=Object.keys(Lab.cases);
$('experiment').innerHTML=options.map(x=>'<option>'+x+'</option>').join('');
function sync(){
 fields.forEach(fn=>fn());for(const key of ['gate','blocks'])$(key).checked=o[key];
 $('seed').value=o.seed;$('path').value=o.path;
}
async function restart(keep=false){
 generation++;bank=0;keys.clear();comparison=null;solo=-1;sync();
 await send('reset',0,keep&&s?{marks:s.marks,path:o.path==='Waypoints'?s.path:undefined}:{});
}
$('experiment').onchange=()=>{o={...Lab.defaults(),seed:o.seed,...Lab.cases[$('experiment').value]};restart()};
$('reset').onclick=$('reseed').onclick=()=>{o.seed=+$('seed').value>>>0;restart(true)};
$('play').onclick=()=>{running=!running;dirty=true};
$('next').onclick=$('step').onclick=()=>{running=false;send('advance');dirty=true};
$('path').onchange=()=>{o.path=$('path').value;s.path=[];edit({clear:true});dirty=true};
for(const id of ['blocks','gate','ellipse','rays'])$(id).onchange=()=>{o[id]=$(id).checked;dirty=true};
const checkboxes=[];
[...Lab.names,'Truth'].forEach((name,i)=>{
 const l=document.createElement('label');l.style.color=Plot.colors[i]||'#162232';
 l.innerHTML='<input type="checkbox">'+name;$('legend').append(l);
 const b=l.firstChild;checkboxes.push(b);b.checked=i===5||visible[i];b.style.accentColor=l.style.color;
 b.onchange=()=>{if(i<5)visible[i]=b.checked;dirty=true};
});
$('filter').onchange=()=>{
 visible[selected]=checkboxes[selected].checked=false;
 selected=$('filter').selectedIndex+2;
 visible[selected]=checkboxes[selected].checked=true;dirty=true;
};
const map=$('map'),pos=e=>Plot.world([e.offsetX,e.offsetY]);
let drag=-1,adding=false;
$('mark').onclick=()=>{adding=!adding;$('mark').textContent=adding?'Click grid…':'Add beacon'};
$('clear').onclick=()=>{s.path=[];o.path='Waypoints';s.index=0;edit({clear:true});sync();dirty=true};
map.onpointerdown=e=>{
 if(!s)return;const p=pos(e);map.setPointerCapture(e.pointerId);
 drag=s.marks.findIndex(m=>Math.hypot(m[0]-p[0],m[1]-p[1])<.32);
 if(adding){s.marks.push(p);$('mark').click();drag=-1}
 else if(drag<0){
  if(o.path!=='Waypoints')$('clear').click();
  s.path.push(p);
 }
 edit();dirty=true;
};
map.onpointermove=e=>{if(drag>=0){s.marks[drag]=pos(e);editing++;dirty=true}};
map.onlostpointercapture=()=>{if(drag>=0)edit();drag=-1};
const key=e=>({ArrowUp:'w',ArrowDown:'s',ArrowLeft:'a',ArrowRight:'d'})[e.key]||e.key.toLowerCase();
window.onkeydown=e=>{
 if(e.ctrlKey||e.metaKey||e.altKey||/INPUT|SELECT/.test(e.target.tagName)||!['w','a','s','d'].includes(key(e)))return;
 e.preventDefault();if(o.path!=='Manual'){o.path='Manual';s.path=[];edit({clear:true});sync()}
 keys.add(key(e));dirty=true;
};
window.onkeyup=e=>keys.delete(key(e));window.onblur=()=>keys.clear();
document.querySelectorAll('[data-go]').forEach(b=>b.onclick=()=>$(b.dataset.go).scrollIntoView({behavior:'smooth'}));
const matrix=A=>A.map(r=>r.map(x=>(x!==0&&Math.abs(x)<.0005?x.toExponential(1):fmt(x)).padStart(8)).join(' ')).join('\n');
function math(f){
 $('phase').textContent=s.event+' · '+f.kind+' · '+f.phase+' · '+s.queue.length+' pending';
 $('model').textContent=f.linear?'[x, y, vx, vy] · Constant world velocity. GPS only. Zero acceleration input. Turns appear as process error.':
 '[x, y, θ, v, ω, gyro bias] · Midpoint motion with measured forward acceleration. '+(f.uk?'UKF propagates 13 weighted sigma points. F and H are reference derivatives.':'EKF uses local derivatives F and H to approximate curved motion and sensing.');
 const card=(name,A,note)=>A?'<article><b>'+name+'</b><pre>'+matrix(A)+'</pre><p>'+note+'</p></article>':'';
 const E=f.ellipse,m=f.update||f.lastUpdate;
 let html=card('State x',[f.x],'The estimate combines predicted motion and sensor corrections.')+
 card('Predicted state',f.pred&&[f.pred],'Linear prediction uses Fx + Bu. The nonlinear models rotate forward travel into world axes.')+
 card('F · motion derivative',f.F,'Column j describes how changing state j changes the next state.')+
 card('B · input response',f.B,'Acceleration enters through position and speed. Input u = '+(f.u||[]).map(x=>fmt(x)).join(', '))+
 card('Q · process covariance',f.Q,'Unmodeled motion adds uncertainty after propagation. Linear prediction uses FPFᵀ + Q.')+
 card('Predicted P',f.prior,'Prior uncertainty before this tick’s measurements.')+
 card('P · current covariance',f.P,'Diagonal entries are variances. Off-diagonal terms allow one observation to correct several states.')+
 card('Position eigenvalues and axes',[E.values,...E.vectors],'The first row gives variances. The next rows are unit axes. For Gaussian position error, the 95% radii are √(5.991 λ).')+
 card('Sigma points',f.points,'Cholesky columns of P generate symmetric offsets about the mean. Transforming them estimates curved propagation without taking derivatives.');
 if(m)html+=card((f.update?'':'Last update · ')+'Measurement z and innovation y',[m.z,m.y],'Residual y = z − predicted measurement. Angular residuals wrap at ±π.')+
 card('H · observation derivative',m.H,'Maps a state perturbation to changes in the predicted measurement.')+
 card('R · measurement covariance',m.R,'Higher assumed noise reduces the influence of this sensor.')+
 card('S · innovation covariance',m.S,'Linear S = HPHᵀ + R. NIS = yᵀS⁻¹y = '+fmt(m.nis)+(m.reject?' · rejected':' · accepted'))+
 card('K · Kalman gain',m.K,'Solve SKᵀ = HP for linear measurements. K maps residuals to state corrections. A rejected update leaves x and P unchanged.')+
 card('P before this measurement',m.before,'Linear and EKF updates use Joseph form. UKF subtracts KSKᵀ from the prior.');
 else html+='<article>Step to a compatible measurement to inspect H, R, y, S and K.</article>';
 const n=f.x.length;
 const heat=(title,fn,description)=>'<article><b>'+title+'</b><div class="heat" style="grid-template-columns:repeat('+n+',1fr)">'+f.P.map((r,i)=>r.map((v,j)=>{
 const a=fn(v,i,j);
 return '<span title="'+v.toPrecision(5)+'" style="background:rgba('+(a<0?'226,114,54':'42,133,224')+','+Math.abs(a)*.55+')">'+fmt(v,3)+'</span>';
 }).join('')).join('')+'</div><p>'+description+'</p></article>';
 const max=Math.max(...f.P.flat().map(Math.abs));
 $('matrices').innerHTML=html+heat('Covariance P',(v)=>v/max,'Colour intensity is relative to the largest entry. Hover for precision.')+'<article><b>Normalized covariance · correlation</b><div class="heat" style="grid-template-columns:repeat('+n+',1fr)">'+f.P.map((r,i)=>r.map((v,j)=>{
 const a=f.correlation[i][j];
 return '<span style="background:rgba('+(a<0?'226,114,54':'42,133,224')+','+Math.abs(a)*.55+')">'+fmt(a,2)+'</span>';
 }).join('')).join('')+'</div><p>Blue means positive and orange means negative correlation. A large magnitude indicates stronger coupling.</p></article>';
}

const headers=['Method','RMSE m','Heading °','Peak m','σ pos m','CPU ms','Recovery s','NEES','NIS'];
const hover={};
function graph(id){if(!s)return;
 const rows=id==='chart'?(comparison||s).history:s.history.slice(-Math.ceil(20/o.dt));
 Plot.graph($(id),rows,id==='spread'?[selected]:id==='chart'?(solo<0?[0,1,2,3,4]:[solo]):visible.flatMap((v,i)=>v?[i]:[]),hover[id],id==='spread');
}
for(const id of ['spread','errors','chart']){
 $(id).onpointermove=e=>{hover[id]=e.offsetX;graph(id)};
 $(id).onpointerleave=()=>{delete hover[id];graph(id)};
}
function results(){if(!s)return;
 const run=comparison||s;
 $('caption').textContent=(comparison?'Frozen benchmark':'Live')+' · seed '+run.o.seed+' · '+fmt(run.t,2)+' s · shared observations · GPS rejections KF / EKF / UKF: '+run.filters.map(f=>f.rejected).join(' / ');
 $('results').innerHTML='<table><thead><tr>'+headers.map(h=>'<th>'+h+'</th>').join('')+'</tr></thead><tbody>'+run.metrics.map((r,i)=>'<tr data-id="'+i+'"><td style="color:'+Plot.colors[i]+'">'+Lab.names[i]+'</td>'+r.map(x=>'<td>'+fmt(x)+'</td>').join('')+'</tr>').join('')+'</tbody></table>';
 graph('chart');
}
$('results').onclick=e=>{const r=e.target.closest('tr[data-id]');if(r){solo=solo===+r.dataset.id?-1:+r.dataset.id;graph('chart')}};
$('liveMode').onclick=()=>{comparison=null;results()};
$('batch').onclick=async()=>{
 const id=generation;
 $('batch').disabled=true;$('batch').textContent='Running…';
 try{
  const run=await benchmark({action:'benchmark',o,marks:s.marks,path:s.path,keys:[...keys]});
  if(id===generation){comparison=run;results()}
 }finally{$('batch').disabled=false;$('batch').textContent='Benchmark 30 s'}
};
function download(name,rows){
 const link=document.createElement('a');link.href=URL.createObjectURL(new Blob([rows.map(row=>row.join(',')).join('\n')],{type:'text/csv'}));
 link.download=name+'.csv';link.click();setTimeout(()=>URL.revokeObjectURL(link.href),3000);
}
$('report').onclick=()=>download('metrics',[headers,...(comparison||s).metrics.map((r,i)=>[Lab.names[i],...r.map(v=>Number.isFinite(v)?v:'')])]);
$('csv').onclick=()=>download('trajectory',[['time','truth_x','truth_y','heading',...Lab.names.flatMap(n=>[n+'_x',n+'_y',n+'_error'])],...(comparison||s).history.map(r=>[r.t,...r.truth.slice(0,3),...r.points.flatMap((p,i)=>[p?.[0],p?.[1],r.errors[i]])])]);
function render(){
 const f=s.filters[selected-2];
 Plot.map(map,s,{visible,truth:checkboxes[5].checked,index:selected,ellipse:$('ellipse').checked,rays:$('rays').checked});
 $('play').textContent=running?'Pause':'Resume';
 $('stats').innerHTML=[['Time',fmt(s.t,2)+' s'],['Position error',fmt(f.error)+' m'],['Speed',fmt(f.speed,2)+' m/s'],['Heading',f.linear?'—':fmt(f.x[2]*180/Math.PI,1)+'°'],['σ position',fmt(f.spread)+' m']].map(([a,b])=>'<span>'+a+'<b>'+b+'</b></span>').join('');
 $('live').textContent=Sensors.types.map((type,i)=>{
 const left=s.sensor.until[i]-s.t;
 $('sensors').children[i].lastChild.textContent=left>0?fmt(left,1)+' s':'Off 5 s';
 const m=s.latest[type];return type+'  '+(!o[type]?'Disabled':left>0?'Offline':m?m.z.map(v=>fmt(v)).join(', ')+(type==='IMU'?' · a '+fmt(m.acc):''):'Waiting');
 }).join('\n')+'\nRates capped at '+fmt(1/o.dt,1)+' Hz. Initial edits restart.';
 math(f);graph('spread');
 graph('errors');if(!comparison)results();
}
let last=0,bank=0;
function loop(now){
 if(running){
 bank+=Math.min(.15,(now-last)/1000);
 if(!busy&&bank>=o.dt){
  const count=Math.min(20,Math.floor(bank/o.dt));bank-=count*o.dt;busy=true;
  send('tick',count).finally(()=>busy=false);
 }
 }
 last=now;if(dirty){render();dirty=false}requestAnimationFrame(loop);
}
window.onresize=()=>{dirty=true;results()};
restart().then(()=>requestAnimationFrame(loop));

