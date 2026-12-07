// Rubik's Cube solver v4 — Kociemba two-phase: exact-depth probes rank all
// 24 whole-cube rotations, then deep stop-at-entry phase-1 searches with
// optimal phase-2 completion deepen the best rotations. Pruning tables are
// built at runtime; budgets are deterministic node counts (no clock reads),
// so two runs are byte-identical.
import{mkdirSync,readdirSync,readFileSync,writeFileSync}from'node:fs';
import{join}from'node:path';
const F='URFDLB';
// face turns as cubie data (cp,co,ep,eo per face), derived from 3D geometry
const BM="30124567000000003012456789ab000000000000|41207563200110028123b56749a0000000000000|15230467120021000923486715ab010001001100|01235674000000000123567489ab000000000000|026341570120021001a34597826b000000000000|0137452600120021012b456a8937000100010011".split('|').map(s=>{const a=[...s].map(c=>(c.charCodeAt(0)-48)%39);return{cp:a.slice(0,8),co:a.slice(8,16),ep:a.slice(16,28),eo:a.slice(28)};});
const CF=[8,9,20,6,18,38,0,36,47,2,45,11,29,26,15,27,44,24,33,53,42,35,17,51],EF=[5,10,7,19,3,37,1,46,32,16,28,25,30,43,34,52,23,12,21,41,50,39,48,14],CC='URFUFLULBUBRDFRDLFDBLDRB',EC='URUFULUBDRDFDLDBFRFLBLBR';
let cp,co,ep,eo;
function pf(s){
 cp=[];co=[];ep=[];eo=[];
 for(let i=0;i<8;i++){
  let o=0;while(s[CF[i*3+o]]!=='U'&&s[CF[i*3+o]]!=='D')o++;
  for(let c=0;c<8;c++)if(CC[c*3]===s[CF[i*3+o]]&&CC[c*3+1]===s[CF[i*3+(o+1)%3]]&&CC[c*3+2]===s[CF[i*3+(o+2)%3]]){cp[i]=c;co[i]=o;break;}
 }
 for(let i=0;i<12;i++){
  const a=s[EF[i*2]],b=s[EF[i*2+1]];eo[i]=0;
  for(let c=0;c<12;c++){
   if(EC[c*2]===a&&EC[c*2+1]===b){ep[i]=c;break;}
   if(EC[c*2]===b&&EC[c*2+1]===a){ep[i]=c;eo[i]=1;break;}
  }
 }
}
const B18=[];
for(let f=0;f<6;f++){
 let cur={cp:[0,1,2,3,4,5,6,7],co:[0,0,0,0,0,0,0,0],ep:[0,1,2,3,4,5,6,7,8,9,10,11],eo:[0,0,0,0,0,0,0,0,0,0,0,0]};
 for(let p=0;p<3;p++){
  const m=BM[f],n={cp:[],co:[],ep:[],eo:[]};
  for(let i=0;i<8;i++){n.cp[i]=cur.cp[m.cp[i]];n.co[i]=(cur.co[m.cp[i]]+m.co[i])%3;}
  for(let i=0;i<12;i++){n.ep[i]=cur.ep[m.ep[i]];n.eo[i]=(cur.eo[m.ep[i]]+m.eo[i])%2;}
  cur=n;B18.push(cur);
 }
}
const FA=[1,1,2,6,24,120,720,5040,40320];
const POP=new Uint8Array(256);for(let i=1;i<256;i++)POP[i]=POP[i>>1]+(i&1);
const CK=[];for(let n=0;n<13;n++){CK.push(new Array(13).fill(0));CK[n][0]=1;CK[n][n]=1;}
for(let n=2;n<13;n++)for(let k=1;k<n;k++)CK[n][k]=CK[n-1][k-1]+CK[n-1][k];
const rk=(a,n)=>{let r=0,av=(1<<n)-1;for(let i=0;i<n;i++){r+=POP[av&((1<<a[i])-1)]*FA[n-1-i];av&=~(1<<a[i]);}return r;};
const urk=(r,n)=>{const a=new Array(n);let av=(1<<n)-1;for(let i=0;i<n;i++){let d=(r/FA[n-1-i])|0;r%=FA[n-1-i];let v=0;while(1){if(av>>v&1){if(!d)break;d--;}v++;}a[i]=v;av&=~(1<<v);}return a;};
const gT=()=>{let v=0;for(let i=0;i<7;i++)v=v*3+co[i];return v;};
const sT=v=>{let s=0;for(let i=6;i>=0;i--){co[i]=v%3;v=(v/3)|0;s+=co[i];}co[7]=(3-s%3)%3;};
const gF=()=>{let v=0;for(let i=0;i<11;i++)v=v*2+eo[i];return v;};
const sF=v=>{let s=0;for(let i=10;i>=0;i--){eo[i]=v%2;v=(v/2)|0;s+=eo[i];}eo[11]=(2-s%2)%2;};
const gS=()=>{const pos=[],seq=[];for(let i=0;i<12;i++)if(ep[i]>=8){pos.push(i);seq.push(ep[i]-8);}let c=0;for(let j=0;j<4;j++)c+=CK[11-pos[j]][4-j];return c*24+rk(seq,4);};
const sS=fb=>{let comb=(fb/24)|0;const q=[];for(let j=4;j>=1;j--){let v=j-1;while(CK[v+1][j]<=comb)v++;q.push(v);comb-=CK[v][j];}const pos=[11-q[0],11-q[1],11-q[2],11-q[3]],perm=urk(fb%24,4);ep=new Array(12);let u=0;for(let i=0;i<12;i++)ep[i]=pos.includes(i)?8+perm[pos.indexOf(i)]:u++;};
// partial permutation coordinates (positions + order of a cubie subset)
function pr(a,vals){
 const k=vals.length,ord=[];let A=0,t=0;
 for(let j=0;j<a.length;j++)if(vals.includes(a[j])){t++;A+=CK[j][t];ord.push(vals.indexOf(a[j]));}
 return A*FA[k]+rk(ord,k);
}
function pu(a,vals,coord){
 const k=vals.length;let A=(coord/FA[k])|0;const pos=new Array(k);
 for(let q=k;q>=1;q--){let w=q-1;while(CK[w+1][q]<=A)w++;pos[q-1]=w;A-=CK[w][q];}
 const sq=urk(coord%FA[k],k);
 for(let j=0;j<a.length;j++)a[j]=-1;
 for(let z=0;z<k;z++)a[pos[z]]=vals[sq[z]];
 return a;
}
const C6=[0,1,2,3,4,5],E3=[0,1,2],E35=[3,4,5],E6=[0,1,2,3,4,5];
const gUR=()=>pr(cp,C6),gUL=()=>pr(ep,E3),gUB=()=>pr(ep,E35),gUDP=()=>pr(ep,E6);
const par=a=>{let n=0;for(let i=0;i<a.length;i++)for(let j=i+1;j<a.length;j++)if(a[j]<a[i])n++;return n%2;};
const M2=[0,1,2,9,10,11,4,13,7,16],A18=[0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17];
let TW,FL,FB,UR,UL,UB,UDP,MG,SL,CM,PF1,PF2,QU,QD,QF,QT;
// build a move table: set coord v, apply each move to array arr via B18 key, read back
function mkT(size,set,arr,key,get,fill){
 const T=new Int32Array(size*18);
 for(let v=0;v<size;v++){
  set(v);fill&&fill();
  const a0=arr().slice();
  for(let m=0;m<18;m++){const b=B18[m][key],a=arr();for(let i=0;i<a0.length;i++)a[i]=a0[b[i]];T[v*18+m]=get();}
 }
 return T;
}
const fillC=(a,rest)=>()=>{let u=0;for(let i=0;i<a().length;i++)if(a()[i]===-1)a()[i]=rest[u++];};
function bfs2(size,mult,tabA,tabB){
 const T=new Uint8Array(size).fill(255);T[0]=0;
 const q=new Int32Array(size);let h=0,e=0;q[e++]=0;
 while(h<e){const i=q[h++],d=T[i]+1,a18=((i/mult)|0)*18,b18=(i%mult)*18;
  for(const m of A18){const j=tabA[a18+m]*mult+tabB[b18+m];if(T[j]===255){T[j]=d;q[e++]=j;}}}
 return T;
}
function bfsP(tab){
 const T=new Uint8Array(20160*24*2).fill(255);T[0]=0;
 const q=new Int32Array(20160*24*2);let h=0,e=0;q[e++]=0;
 while(h<e){const i=q[h++],d=T[i]+1,p=i%2,sl=((i/2)|0)%24,v=(i/48)|0;
  for(const m of M2){const j=(tab[v*18+m]*24+SL[sl*18+m])*2+(p^(m%3===1?0:1));if(T[j]===255){T[j]=d;q[e++]=j;}}}
 return T;
}
function init(){
 cp=[0,1,2,3,4,5,6,7];co=[0,0,0,0,0,0,0,0];ep=[0,1,2,3,4,5,6,7,8,9,10,11];eo=[0,0,0,0,0,0,0,0,0,0,0,0];
 TW=new Int32Array(2187*18);
 for(let tw=0;tw<2187;tw++){sT(tw);const c0=co.slice();for(let m=0;m<18;m++){const b=B18[m];for(let i=0;i<8;i++)co[i]=(c0[b.cp[i]]+b.co[i])%3;TW[tw*18+m]=gT();}}
 FL=new Int32Array(2048*18);
 for(let fl=0;fl<2048;fl++){sF(fl);const e0=eo.slice();for(let m=0;m<18;m++){const b=B18[m];for(let i=0;i<12;i++)eo[i]=(e0[b.ep[i]]+b.eo[i])%2;FL[fl*18+m]=gF();}}
 FB=mkT(11880,sS,()=>ep,'ep',gS);
 UR=mkT(20160,v=>pu(cp,C6,v),()=>cp,'cp',gUR,fillC(()=>cp,[6,7]));
 UL=mkT(1320,v=>pu(ep,E3,v),()=>ep,'ep',gUL,fillC(()=>ep,[3,4,5,6,7,8,9,10,11]));
 UB=mkT(1320,v=>pu(ep,E35,v),()=>ep,'ep',gUB,fillC(()=>ep,[0,1,2,6,7,8,9,10,11]));
 UDP=mkT(20160,v=>pu(ep,E6,v),()=>ep,'ep',gUDP,fillC(()=>ep,[6,7,8,9,10,11]));
 MG=new Int32Array(336*336);
 for(let x=0;x<336;x++){pu(ep,E3,x);const A=ep.slice();for(let y=0;y<336;y++){pu(ep,E35,y);let bad=0;for(let i=0;i<12;i++)if(A[i]!==-1){if(ep[i]!==-1){bad=1;break;}ep[i]=A[i];}MG[x*336+y]=bad?-1:gUDP();}}
 SL=mkT(24,v=>{ep=urk(0,8).concat(urk(v,4).map(x=>x+8));},()=>ep,'ep',()=>gS()%24);
 CM=new Int32Array(495*18);
 for(let c=0;c<495;c++)for(let m=0;m<18;m++)CM[c*18+m]=(FB[c*432+m]/24)|0;
 PF1=bfs2(2048*495,495,FL,CM);
 PF2=bfs2(2187*495,495,TW,CM);
 QU=bfsP(UR);QD=bfsP(UDP);
 QF=new Uint8Array(2048*495*18);
 for(let fl=0;fl<2048;fl++)for(let cb=0;cb<495;cb++)for(let m=0;m<18;m++)QF[(fl*495+cb)*18+m]=PF1[FL[fl*18+m]*495+CM[cb*18+m]];
 QT=new Uint8Array(2187*495*18);
 for(let tw=0;tw<2187;tw++)for(let cb=0;cb<495;cb++)for(let m=0;m<18;m++)QT[(tw*495+cb)*18+m]=PF2[TW[tw*18+m]*495+CM[cb*18+m]];
}
function alw(last){const out=[];for(let f=0;f<6;f++){if(f===last)continue;if(last!==6&&(f^3)===last&&f<last)continue;for(let p=0;p<3;p++)out.push(f*3+p);}return out;}
const AL=[0,1,2,3,4,5,6].map(alw),AL2=AL.map(a=>a.filter(m=>M2.includes(m)));
const IS2=new Uint8Array(18);for(const m of M2)IS2[m]=1;
const PH=new Int8Array(128);
const oLB=new Int32Array(64*18),oM=new Int32Array(64*18),tM=new Int32Array(64*18),bC=new Int32Array(16);
let bs,bl,nd,bud,ab;
const h2=(udp,ur,sl,p)=>Math.max(QD[(udp*24+sl)*2+p],QU[(ur*24+sl)*2+p]);
function p2(d,depth,udp,ur,sl,p,last){
 if(++nd>bud){ab=true;return false;}
 if(depth===0)return h2(udp,ur,sl,p)===0;
 if(h2(udp,ur,sl,p)>depth)return false;
 for(const m of AL2[last]){PH[d]=m;if(p2(d+1,depth-1,UDP[udp*18+m],UR[ur*18+m],SL[sl*18+m],p^(m%3===1?0:1),(m/3)|0))return true;if(ab)return false;}
 return false;
}
function tp2(d1,udp,ur,sl,p){
 const last=d1===0?6:(PH[d1-1]/3)|0;
 for(let d2=h2(udp,ur,sl,p);d1+d2<bl;d2++){if(p2(d1,d2,udp,ur,sl,p,last)){bs=Array.from(PH.slice(0,d1+d2));bl=d1+d2;return;}if(ab)return;}
}
function p1(d,t,fl,tw,fb,ur,ul,ub,p,last){
 if(++nd>bud){ab=true;return;}
 const comb=(fb/24)|0,h1v=Math.max(PF1[fl*495+comb],PF2[tw*495+comb]);
 if(h1v>t||d+h1v>=bl)return;
 if(h1v===0){if(d===0||!IS2[PH[d-1]]){const udp=MG[ul*336+ub];if(udp>=0)tp2(d,udp,ur,fb%24,p);}return;}
 if(t===0||d+1>=bl)return;
 const fl18=fl*18,tw18=tw*18,fb18=fb*18,ur18=ur*18,ul18=ul*18,ub18=ub*18;
 if(t>=4){
  const base=d*18;let n=0;
  const qfb=(fl*495+comb)*18,qtb=(tw*495+comb)*18;
  for(const m of AL[last]){const lb=Math.max(QF[qfb+m],QT[qtb+m]);if(lb>t-1||d+1+lb>=bl)continue;oLB[base+n]=lb;oM[base+n]=m;n++;}
  bC.fill(0);for(let a=0;a<n;a++)bC[oLB[base+a]]++;
  for(let b=1;b<16;b++)bC[b]+=bC[b-1];
  for(let a=n-1;a>=0;a--)tM[base+--bC[oLB[base+a]]]=oM[base+a];
  for(let a=0;a<n;a++){const m=tM[base+a];PH[d]=m;p1(d+1,t-1,FL[fl18+m],TW[tw18+m],FB[fb18+m],UR[ur18+m],UL[ul18+m],UB[ub18+m],p^(m%3===1?0:1),(m/3)|0);if(ab)return;}
  return;
 }
 for(const m of AL[last]){PH[d]=m;p1(d+1,t-1,FL[fl18+m],TW[tw18+m],FB[fb18+m],UR[ur18+m],UL[ul18+m],UB[ub18+m],p^(m%3===1?0:1),(m/3)|0);if(ab)return;}
}
function pb1(d,t,fl,tw,fb,last,ax){
 if(++nd>bud){ab=true;return;}
 const comb=(fb/24)|0,h1v=Math.max(PF1[fl*495+comb],PF2[tw*495+comb]);
 if(h1v>t||d+h1v>=bl)return;
 if(t===0){
  if(h1v===0&&(d===0||!IS2[PH[d-1]])){
   let ur=ax.rur,ul=ax.rul,ub=ax.rub,p=ax.rp;
   for(let i=0;i<d;i++){const m=PH[i];ur=UR[ur*18+m];ul=UL[ul*18+m];ub=UB[ub*18+m];p^=m%3===1?0:1;}
   const udp=MG[ul*336+ub];if(udp>=0)tp2(d,udp,ur,fb%24,p);
  }
  return;
 }
 const fl18=fl*18,tw18=tw*18,fb18=fb*18;
 for(const m of AL[last]){PH[d]=m;pb1(d+1,t-1,FL[fl18+m],TW[tw18+m],FB[fb18+m],(m/3)|0,ax);if(ab)return;}
}
function sv(b,ax,probe){
 bud=b;nd=0;ab=false;
 const fl=gF(),tw=gT(),fb=gS(),comb=(fb/24)|0;
 const ur=gUR(),ul=gUL(),ub=gUB(),p=par(cp);
 const start=Math.max(PF1[fl*495+comb],PF2[tw*495+comb]);
 if(probe){ax.rur=ur;ax.rul=ul;ax.rub=ub;ax.rp=p;for(let dv=start;dv<bl&&!ab;dv++)pb1(0,dv,fl,tw,fb,6,ax);}
 else for(let dv=start;dv<bl&&!ab;dv++)p1(0,dv,fl,tw,fb,ur,ul,ub,p,6);
 return nd;
}
// 24 whole-cube rotations from two generator facelet perms (char = 35+index)
const GX="XWVUTSRQP.14-03,/2#$%&'()*+56789:;<=MJGNKHOLIFEDCBA@?>",GY="%(+$'*#&)56789:;<=GHIJKLMNODA>EB?FC@PQRSTUVWX,-./01234";
const dec=s=>[...s].map(c=>c.charCodeAt(0)-35);
const R24=(()=>{const seen=new Map(),ident=Array.from({length:54},(_,i)=>i),key=P=>P.join(',');
 seen.set(key(ident),ident);let frontier=[ident];
 while(frontier.length){const next=[];for(const P of frontier)for(const G of[dec(GX),dec(GY)]){const C=P.map(i=>G[i]),k=key(C);if(!seen.has(k)){seen.set(k,C);next.push(C);}}frontier=next;}
 return[...seen.values()];})();
function rax(str,P){
 const a=new Array(54);for(let i=0;i<54;i++)a[P[i]]=str[i];
 const s=a.join(''),map=[],relabel={};
 for(let f=0;f<6;f++){map.push(F.indexOf(s[f*9+4]));relabel[s[f*9+4]]=F[f];}
 return{s:s.split('').map(ch=>relabel[ch]).join(''),map,len:99,sol:null,done:false};
}
function run(ax,b,cap,probe){
 if(ax.done)return 0;
 pf(ax.s);
 bs=null;bl=Math.min(cap,23);
 const used=sv(b,ax,probe);
 if(!ab)ax.done=true;
 if(bs){const mapped=bs.map(m=>ax.map[(m/3)|0]*3+m%3);if(mapped.length<ax.len){ax.len=mapped.length;ax.sol=mapped;}}
 return used;
}
init();
const I=process.env.MAKEFUN_INPUT_DIR??'/input',O=process.env.MAKEFUN_OUTPUT_DIR??'/output';
const cubes=readdirSync(I).sort().map(id=>({id,s:readFileSync(join(I,id,'cube.txt'),'utf8').trim(),axes:null,len:99,sol:null}));
for(const c of cubes)c.axes=R24.map(P=>rax(c.s,P));
function wo(){for(const c of cubes){mkdirSync(join(O,c.id),{recursive:true});writeFileSync(join(O,c.id,'solution.txt'),(c.sol?c.sol.map(m=>F[(m/3)|0]+['','2',"'"][m%3]).join(' '):'')+'\n');}}
let pool=150000000;
// pass A: probe all 24 rotations of every cube (incumbents + ranking)
for(const c of cubes){
 const probes=[];
 for(const ax of c.axes){const used=run(ax,350000,99,true);pool-=used;probes.push({ax,len:ax.len,used});if(ax.len<c.len){c.len=ax.len;c.sol=ax.sol;}}
 probes.sort((a,b)=>a.len-b.len||a.used-b.used);
 c.ranked=probes.map(p=>p.ax);
 if(!c.sol){pool-=run(c.axes[0],20000000,99,false);if(c.axes[0].len<c.len){c.len=c.axes[0].len;c.sol=c.axes[0].sol;}}
}
wo();
// pass B: deepen each cube's best rotations with single long runs,
// longest cubes first, fair-share budgets recomputed per cube
{
 const order=cubes.slice().sort((a,b)=>b.len-a.len);
 let remaining=order.length;
 for(const c of order){
  if(pool<=0)break;
  const share=Math.floor(pool/remaining);remaining--;
  const deepPlan=[[0,0.5],[1,0.25],[2,0.15],[3,0.1]];
  for(const[rank,frac]of deepPlan){
   if(rank>=2&&c.len<19)break;
   if(rank>=3&&c.len<20)break;
   if(pool<=0)break;
   const ax=c.ranked[rank];
   if(!ax||ax.done)continue;
   pool-=run(ax,Math.min(pool,Math.floor(share*frac)),c.len,false);
   if(ax.len<c.len){c.len=ax.len;c.sol=ax.sol;}
  }
 }
}
wo();
