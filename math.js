'use strict';
const Mat=(()=>{
const range=n=>Array.from({length:n},(_,i)=>i);
const zero=n=>range(n).fill(0),diag=v=>v.map((x,i)=>v.map((_,j)=>i===j?x:0)),I=n=>diag(zero(n).fill(1));
const add=(a,b,k=1)=>a.map((x,i)=>x+k*b[i]),scale=(v,k)=>v.map(x=>x*k);
const dot=(x,y)=>x.reduce((s,v,i)=>s+v*y[i],0);
const T=A=>A[0].map((_,j)=>A.map(r=>r[j])),mv=(A,v)=>A.map(r=>dot(r,v));
function mul(A,B){const t=T(B);return A.map(r=>mv(t,r))}
const plus=(A,B,k=1)=>A.map((r,i)=>add(r,B[i],k)),sand=(A,P)=>mul(mul(A,P),T(A));
const outer=(a,b)=>a.map(x=>scale(b,x)),sym=A=>A.map((r,i)=>r.map((v,j)=>(v+A[j][i])/2));
const wrap=x=>Math.atan2(Math.sin(x),Math.cos(x));
function chol(A){
 const L=diag(zero(A.length));
 for(let i=0;i<A.length;i++)for(let j=0;j<=i;j++){
  const x=A[i][j]-dot(L[i],L[j]);
  if(i===j&&!(x>0))throw Error('Non-positive pivot');
  L[i][j]=i===j?Math.sqrt(x):x/L[j][j];
 }
 return L;
}
function stable(A){
 let S=sym(A),eps=1e-12;
 for(let i=0;i<15;i++){
  try{chol(S);return S}catch{S=plus(S,I(A.length),eps);eps*=10}
 }
 throw Error('Unstable covariance');
}
function solve(A,b){
 const L=chol(A),x=zero(b.length),y=zero(b.length);
 for(let i=0;i<b.length;i++)y[i]=(b[i]-dot(L[i],y))/L[i][i];
 const U=T(L);
 for(let i=b.length-1;i>=0;i--)x[i]=(y[i]-dot(U[i],x))/L[i][i];
 return x;
}
function ellipse(P){
 const a=P[0][0],b=P[0][1],c=P[1][1],d=Math.hypot(a-c,2*b),angle=.5*Math.atan2(2*b,a-c);
 return {angle,values:[(a+c+d)/2,Math.max(0,(a+c-d)/2)],vectors:[[Math.cos(angle),Math.sin(angle)],[-Math.sin(angle),Math.cos(angle)]]};
}
return {range,zero,diag,I,add,scale,dot,T,mv,mul,plus,sand,outer,wrap,chol,stable,solve,ellipse};
})();
if(typeof module!=='undefined')module.exports=Mat;
