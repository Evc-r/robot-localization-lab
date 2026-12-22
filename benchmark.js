const Lab=require('./simulation');
for(const [name,settings] of Object.entries(Lab.cases)){
 const s=new Lab.Simulation({...Lab.defaults(),...settings});
 for(let i=0;i<600;i++)s.tick();
 console.log(name,s.metrics().map(r=>r[0].toFixed(3)).join(' '));
 if(name==='Complementary sensors'||name==='GPS blackout')console.log(s.metrics().map(r=>r.map(x=>x.toFixed(3)).join(' ')).join('\n'));
}
