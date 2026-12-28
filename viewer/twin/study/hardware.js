// Original modular engineering models, in SI coordinates. Only physical link
// specifications are inputs. No source meshes or character textures are used.
import * as T from 'three';
import {RoundedBoxGeometry} from 'three/addons/geometries/RoundedBoxGeometry.js';
import {mergeGeometries, mergeVertices} from 'three/addons/utils/BufferGeometryUtils.js';

const X=[1,0,0],Y=[0,1,0],Z=[0,0,1],v=p=>new T.Vector3(...p),tau=2*Math.PI;
const palette={
 enamel:[0xe8ebe4,.16,.37],fog:[0x9facb6,.31,.43],iron:[0x33495a,.6,.43],
 carbide:[0x172938,.53,.42],liner:[0x091726,.36,.62],alu:[0xbecdd2,.73,.36],
 nickel:[0x657b88,.72,.36],brass:[0xc38646,.58,.42],copper:[0xbc6537,.48,.39],
 ocean:[0x0b617c,.33,.41],ice:[0x22b3ae,.35,.42],flame:[0xe65a27,.16,.45],
 saffron:[0xf5aa28,.23,.37],iris:[0x5962a2,.36,.4],cell:[0x183856,.46,.32],
 lamp:[0x5fffe9,.12,.21,0x37c6bc],indicator:[0xffb852,.22,.3,0xff7a17],
};
const metals={};
function material(name){
 if(!metals[name]){
  const [color,metalness,roughness,emissive=0]=palette[name];
  const m=new T.MeshStandardMaterial({name,color,metalness,roughness,emissive,envMapIntensity:.39});
  metals[name]=m;
 }
 return metals[name]
}
function kit(parent){
 const bags={};
 const add=(g,c,p,d=Y,r=0)=>{
  if(g.index){const raw=g;g=raw.toNonIndexed();raw.dispose()}
  g.deleteAttribute('uv');
  if(r)g.rotateY(r);
  g.applyQuaternion(new T.Quaternion().setFromUnitVectors(v(Y),v(d).normalize()));
  g.translate(...p);(bags[c]??=[]).push(g);
 };
 function block(p,s,c,r=0,angle=0){
  const g=r?new RoundedBoxGeometry(...s,1,r):new T.BoxGeometry(...s);
  if(angle)g.rotateZ(angle);
  add(g,c,p)
 }
 function tube(p,d,r,h,c,r2=r,n=20,phase=0){
  add(new T.CylinderGeometry(r,r2,h,n,1,false),c,p,d,phase)
 }
 function ring(p,d,r,s,c,n=28){
  add(new T.TorusGeometry(r,s,6,n).rotateX(-Math.PI/2),c,p,d)
 }
 function bar(a,b,r,c,n=8){
  const x=v(b).sub(v(a)),p=v(a).addScaledVector(x,.5);
  tube(p.toArray(),x.toArray(),r,x.length(),c,r,n)
 }
 function tank(p,d,r,h,c){
  add(new T.CapsuleGeometry(r,h-2*r,4,20),c,p,d);
 }
 function hose(path,r,c){
  const line=new T.CatmullRomCurve3(path.map(v));
  add(new T.TubeGeometry(line,path.length*4,r,8,false),c,[0,0,0]);
 }
 function collar(p,d,r,c='ocean'){
  const pt=u=>v(p).addScaledVector(v(d),u*r).toArray();
  tube(p,d,r,.53*r,'carbide',r,26);
  tube(pt(.27),d,.88*r,.14*r,'alu',.94*r,26);
  tube(pt(.38),d,.69*r,.16*r,c,.78*r,26);
  tube(pt(.47),d,.44*r,.12*r,'iron');
  ring(pt(.53),d,.37*r,.034*r,'brass');
  tube(pt(.53),d,.15*r,.07*r,'lamp',.15*r,10);
  const a=Math.abs(d[0])>.8?Y:X, b=v(d).cross(v(a));
  for(let j=0;j<8;j++){
   const t=j*tau/8,pt0=v(pt(.37)).addScaledVector(v(a),.82*r*Math.cos(t)).addScaledVector(b,.82*r*Math.sin(t));
   tube(pt0.toArray(),d,.048*r,.065*r,'liner',.048*r,6);
  }
 }
 function dock(p,d,r){
  const point=t=>v(p).addScaledVector(v(d),r*t).toArray();
  tube(point(.06),d,r,r*.23,'iron',r,32);
  ring(point(.19),d,r*.91,r*.08,'alu');
  tube(point(.19),d,r*.79,r*.17,'liner',r*.82,24);
  tube(point(.27),d,r*.65,r*.08,'nickel',r*.65,10);
  tube(point(.32),d,r*.55,r*.05,'carbide',r*.61,10);
  ring(point(.34),d,r*.37,r*.03,'brass');
  const ax=Math.abs(d[0])>.8?Y:X,b=v(d).cross(v(ax));
  for(let j=0;j<12;j++){
   const a=j*tau/12,P=v(point(.26)).addScaledVector(v(ax),.9*r*Math.cos(a)).addScaledVector(b,.9*r*Math.sin(a));
   tube(P.toArray(),d,.052*r,.09*r,j%3?'carbide':'saffron',.052*r,6)
  }
 }
 function truss(start,end,width,axis,c='alu',sections=5){
  const a=v(start),b=v(end),d=b.clone().sub(a),pt=(u,i)=>a.clone().addScaledVector(d,u).addScaledVector(v(axis),i*width*.5).toArray();
  for(const i of [-1,1])bar(pt(0,i),pt(1,i),.073*width,c);
  for(let j=0;j<sections;j++){
   const sign=j%2?-1:1;
   bar(pt(j/sections,sign),pt((j+1)/sections,-sign),.053*width,c);
   bar(pt(j/sections,1),pt(j/sections,-1),.038*width,'iron');
  }
 }
 function finish(){
  for(const [c,geo] of Object.entries(bags)){
   const joined=mergeGeometries(geo);
   const compact=mergeVertices(joined,1e-5);
   const mesh=new T.Mesh(compact,material(c));
   mesh.name=parent.name+'_'+c;parent.add(mesh);geo.forEach(g=>g.dispose());joined.dispose()
  }
 }
 return {block,tube,ring,bar,tank,hose,collar,dock,truss,finish}
}

// Instrument racks and a telescoping survey boom replace non-dynamic loads.
function compactBus(k,slant){
 const {block,tube,ring,bar,tank,hose,collar,dock,truss}=k;
 tube([0,0,.03],Z,2.84,4.21,'ocean',2.84,12,Math.PI/12);
 tube([0,0,2.42],Z,1.73,.82,'enamel',2.88,12,Math.PI/12);
 tube([0,0,-2.39],Z,2.89,.7,'iron',2.16,12,Math.PI/12);
 for(const h of [-2.04,-1.84,1.77,2.03])tube([0,0,h],Z,2.887,.12,h===1.77?'saffron':'nickel',2.887,12,Math.PI/12);
 for(let n=0;n<12;n++){
  const a=n*tau/12, pt=(r,h)=>[r*Math.cos(a),r*Math.sin(a),h];
  block(pt(2.772,.01),[.13,1.315,3.17],n===0?'carbide':n%3?'enamel':'fog',.045,a);
  block(pt(2.87,1.02),[.08,1.18,.33],n%3?'ocean':'saffron',.02,a);
  if(n%3){
   block(pt(2.84,-.55),[.095,.96,1.32],'iron',0,a);
   for(let i=0;i<7;i++)block(pt(2.912,-1.05+i*.17),[.114,.91,.072],'alu',0,a);
  }
  bar(pt(2.688,-2.61),pt(1.52,-2.97),.065,'nickel');
 }
 dock([2.84,0,-.12],X,1.06);
 block([2.83,0,1.18],[.26,1.5,.35],'carbide',.06);
 for(const y of [-.48,0,.48])block([2.995,y,1.18],[.075,.31,.115],y===0?'indicator':'lamp');
 tube([0,0,-2.88],Z,2.04,.18,'nickel',2.1,18);
 ring([0,0,-3.01],Z,1.73,.09,'copper');
 for(const d of [-1,1]){
  const side=d*1.23;
  block([-2.59,side,-.87],[1.44,1.43,3.27],'iron',.16);
  tank([-3.1,side,-.18],Z,.695,4.21,'fog');
  for(const z of [-1.54,-.98,.59,1.22])tube([-3.1,side,z],Z,.735,.14,z===.59?'saffron':'ocean');
  bar([-3.07,side,-1.69],[-3.56+(slant?.63:0),side,-2.93],.37,'nickel');
  hose([[-1.5,side,1.76],[-2.26,side,2.25],[-3.1,side,2.11],[-3.1,side,1.71]],.105,'copper');
  bar([1.47,d*1.37,-2.08],[2.25,d*2.31,-2.94],.28,'alu');
  block([1.93,d*2.18,-2.45],[.94,.62,.86],'ocean',.095);
  collar([2.25,d*2.31,-2.94],[0,d,0],.54,'saffron');
 }
 // A rigid triangulated rangefinder, carrying the same envelope as the load.
 tube([0,0,2.92],Z,1.26,.33,'carbide');
 block([0,0,3.94],[3.82,1.67,1.74],'fog',.18);
 block([-.17,0,5.03],[3.46,1.4,.48],'ocean',.09);
 for(const d of [-1,1]){
  collar([0,.83*d,4.12],[0,d,0],.81);
  truss([-1.49,.25*d,5.94],[10.52,.25*d,5.94],.94,Z,'alu',14);
  for(let j=0;j<9;j++)block([.4+j*1.13,.315*d,5.97],[.955,.044,.39],'cell');
 }
 block([10.48,0,5.98],[.55,.69,1.15],'saffron',.069);
 block([10.775,0,5.98],[.05,.51,.81],'carbide');
 block([-1.05,0,5.98],[1.1,.7,1.22],'iron',.055);
 for(let j=0;j<10;j++)block([-.32+j*1.025,0,6.475],[.072,.67,.068],'ocean');
}

function crane(k,name,d){
 const {block,tube,bar,collar,truss,hose}=k;
 if(name.startsWith('upper')){
  truss([0,0,0],[3.75,0,-.63],.66,Z,'fog');
  block([1.83,0,-.3],[2.98,.50,.43],'ocean',.074);
  bar([.43,d*.21,.042],[2.33,d*.21,-.23],.145,'carbide');
  bar([2.33,d*.21,-.23],[3.55,d*.21,-.54],.086,'alu');
  tube([0,0,0],Y,.39,.64,'iron');
  collar([3.75,.21*d,-.63],[0,d,0],.43,'saffron');
  hose([[.06,-.26*d,.2],[1.12,-.35*d,.35],[2.99,-.34*d,-.028],[3.77,-.2*d,-.64]],.048,'saffron');
 }else{
  block([.87,0,0],[1.77,.53,.84],'fog',.057);
  block([1.54,0,0],[.4,.57,.77],'saffron',.04);
  block([2.14,0,.19],[.67,.5,5.1],'iron',.071);
  for(const s of [-1,1]){
   const z=s>0?3.17:-2.34;
   truss([1.81,0,0],[1.81,0,z],.47,X,'alu',5);
   block([2.37,0,z],[.94,.52,.5],'saffron',.043);
   collar([2.14,d*.2,z],[0,d,0],.305,'ocean');
  }
  block([3.43,0,3.24],[2.14,.49,.43],'fog',.05);
  block([4.19,0,3.21],[.57,.52,.62],'ocean',.04);
  block([2.77,0,-2.36],[.75,.48,.41],'ocean',.04);
  for(let i=0;i<5;i++)block([2.45+i*.37,0,2.98],[.15,.44,.105],'liner');
 }
}

// Annular research platform. A central docking trunk, paired radiator banks
// and a short survey mast keep the payload visually distinct from a pilot.
function heavyBus(k){
 const {block,tube,ring,bar,tank,hose,dock,truss}=k;
 tube([-.42,0,-6.99],Z,5.93,2.84,'iron',6.15,20);
 for(const [z,r,c] of [[-8.48,6.16,'carbide'],[-8.23,6.19,'nickel'],[-7.73,6.15,'saffron'],[-5.66,6.04,'alu']])tube([-.42,0,z],Z,r,.21,c,r,20);
 for(let i=0;i<20;i++){
  const a=tau*(i+.5)/20,p=(r,h)=>[r*Math.cos(a)-.42,r*Math.sin(a),h];
  block(p(5.96,-6.72),[.35,1.68,1.62],i%5?'enamel':'iris',.07,a);
  block(p(6.134,-6.96),[.055,1.36,.73],'carbide',0,a);
  for(let j=0;j<4;j++)block(p(6.174,-7.23+j*.18),[.052,1.31,.062],'nickel',0,a);
  bar(p(5.36,-5.46),p(3.82,-1.39),.13,'alu');
  if(i%2===0)bar(p(4.76,-6.95),p(2.55,-2.1),.23,'copper')
 }
 tube([-.22,0,-3.11],Z,3.84,4.27,'iris',4.66,12,Math.PI/12);
 for(let i=0;i<12;i++){
  const a=i*tau/12,pt=(r,z)=>[r*Math.cos(a)-.22,r*Math.sin(a),z];
  tank(pt(4.05,-3.06),Z,.674,3.86,i%3?'fog':'saffron');
  for(const z of [-4.08,-2.85,-1.93])tube(pt(4.05,z),Z,.704,.173,'iron');
 }
 for(const [z,r] of [[-1.15,4.1],[-.86,3.76],[5.84,2.79]])tube([.11,0,z],Z,r,.28,'nickel',r,18);
 tube([.44,0,2.48],Z,2.83,6.72,'enamel',3.08,12);
 for(let i=0;i<4;i++)tube([.44,0,i*1.64-.28],Z,3.01,.108,i%2?'iris':'carbide',3.03,12);
 for(const d of [-1,1]){
  truss([.55,d*3.32,-.51],[.55,d*3.32,5.4],1.31,X,'alu',7);
  for(let j=0;j<3;j++){
   block([-1.78,d*2.81,.62+j*1.86],[1.54,1.49,1.67],'iris',.13);
   block([-1.77,d*3.56,.62+j*1.86],[1.21,.093,1.31],'cell');
   for(let u=0;u<5;u++)block([-1.77,d*3.64,.142+j*1.86+u*.24],[1.21,.06,.041],'alu');
  }
  tube([1.05,d*3.71,3.96],Y,.86,3.05,'iron',.86,22);
  tube([1.05,d*3.47,3.96],Y,.92,.32,'brass');
  hose([[-.5,d*1.98,5.1],[.04,d*2.58,5.62],[1,d*3.73,5.38],[1.03,d*4.29,4.6]],.124,'saffron')
 }
 dock([3.19,0,1.64],X,1.58);
 block([3.13,0,4.25],[.54,2.95,.86],'iron',.1);
 for(let i=-2;i<=2;i++)block([3.41,i*.49,4.25],[.04,.31,.52],i===0?'indicator':'cell');
 tube([.94,0,6.04],Z,1.49,.69,'iris');
 for(let k=0;k<4;k++)tube([.94,0,6.39+.38*k],Z,k%2?1.18:1.41,.28,k%2?'carbide':'fog',k%2?1.18:1.41,24);
 ring([.94,0,8.07],Z,1.22,.08,'brass');
 tube([.94,0,8.03],Z,1.35,.39,'iron',.86,24);
 dock([.94,0,8.13],Z,1.24);
}
function serviceArm(k,name,d){
 const {tube,block,truss,collar,bar,ring}=k;
 const upper=name.startsWith('upper'),length=upper?3.72:4.85;
 if(upper){
  block([0,d*.59,.01],[3.76,2.36,2.18],'iris',.34);
  collar([.14,d*1.69,.04],[0,d,0],1.01,'saffron');
  block([1.77,d*.56,.05],[.42,1.84,1.48],'fog',.1);
  for(let n=0;n<6;n++)block([1.984,d*.55,-.55+n*.216],[.07,1.38,.08],'iron');
 }
 tube([0,0,-length/2],Z,.65,length,'iron',.65,12);
 for(const s of [-1,1])truss([s*.67,0,-.46],[s*.67,0,-length+.12],.79,Y,'alu');
 for(const h of [-.91,-1.15,-length+.82,-length+.53])tube([0,0,h],Z,.79,.24,h===-.91?'saffron':'iris',.79,16);
 bar([0,-d*.64,-.42],[0,-d*.64,-length+.11],.16,'alu');
 if(!upper){
  collar([0,d*.62,0],[0,d,0],.87,'iris');
  tube([0,0,-3.03],Z,.87,1.92,'enamel',.89,12);
  ring([0,0,-3.71],Z,.91,.057,'saffron');
  for(let i=0;i<3;i++){
   const a=i*tau/3;
   block([.55*Math.cos(a),.55*Math.sin(a),-4.34],[.38,.52,.97],'iron',.04,a);
   block([.5*Math.cos(a),.5*Math.sin(a),-4.68],[.48,.44,.25],'saffron',.04,a)
  }
 }
}

// Place the 8 three-valve blocks at the actual distributed RCS coordinates.
// They are test instrumentation and can extend beyond the reference armour.
function serviceFrame(k,key){
 const {block,bar,tube,truss}=k;
 const dims={ball:[2.7324,2.7324,2.7324],zeong:[6.164,5.75,7.958],oggo:[4.048,2.9624,3.3488]}[key];
 const [x,y,z]=dims;
 for(const a of [-1,1])for(const b of [-1,1])for(const c of [-1,1]){
  const pt=[a*x,b*y,c*z];
  block(pt,[.47,.47,.47],'nickel',.059);
  if(key==='zeong'){
   if(c>0){
    truss([1+a*1.08,b*1,6.9],pt,.32,Z,'alu',9);
    bar([.25+a*1.6,b*1.6,5.32],pt,.093,'iris');
    bar([a*1.95,b*.98,6.12],pt,.067,'brass');
    tube([a*x,b*y,z-.38],Z,.105,.65,'indicator',.105,8);
   }else{
    bar([a*4.28,b*3.55,-7.48],pt,.145,'iron');
   }
  }else if(key==='ball'){
   bar([a*1.32,b*1.32,c*1.77],pt,.123,'iron');
   bar([a*2.14,b*1.37,c*1.7],pt,.075,'alu');
   bar([a*x,b*y,-z],[a*x,b*y,z],.072,'ocean');
  }else{
   bar([a*3.7,b*2.52,c*1.57],pt,.116,'iron');
   bar([a*x,b*y,-z],[a*x,b*y,z],.069,'alu');
  }
 }
}
function bell(k,key,j){
 const {tube,ring,bar}=k;
 const r=j.group==='rcs'?.116:key==='ball'?(j.name.startsWith('back')?.56:.39):key==='oggo'?.66:j.name.startsWith('front')?1.62:.87;
 const p=h=>[0,0,r*h];
 tube(p(.49),Z,.52*r,r*.94,'nickel',r,20);
 tube(p(.062),Z,.974*r,r*.128,'carbide',r*1.02,20);
 tube(p(-.013),Z,.826*r,r*.041,'liner',.883*r,24);
 if(j.group==='rcs')return;
 ring(p(.02),Z,.99*r,.046*r,'brass',28);
 ring(p(-.039),Z,.62*r,.031*r,'copper',22);
 tube(p(-.042),Z,.396*r,r*.024,'iron',.416*r);
 tube(p(-.059),Z,.278*r,r*.021,'liner');
 tube(p(1.15),Z,.41*r,.68*r,'carbide',.49*r,18);
 for(let i=0;i<3;i++)ring(p(.85+i*.149),Z,(.61-.041*i)*r,.041*r,'brass');
 for(let i=0;i<12;i++){
  const a=i*tau/12;
  bar([.965*r*Math.cos(a),.965*r*Math.sin(a),.13*r],[.57*r*Math.cos(a),.57*r*Math.sin(a),.92*r],r*.026,'alu')
 }
}

import {podPart} from './pod.js';
export function assembly(rig){
 const parent=new T.Group();parent.name='research_'+rig.key+'_'+rig.profile;
 const hull=new T.Group();hull.name='hull';parent.add(hull);
 const links={hull};
 for(const j of rig.joints){
  const link=new T.Group();link.name=j.link;links[j.link]=link;link.position.fromArray(j.origin);
  link.userData={joint:j.name,axis:j.axis,limits_deg:j.limits_deg};
  links[j.parent].add(link);
 }
 for(const [name,obj] of Object.entries(links)){
  if(name.includes('bearing'))continue;
  const k=kit(obj),d=name.endsWith('_l')?1:-1;
  if(rig.key==='oggo')podPart(k,name,rig);
  else if(rig.key==='zeong'){
   if(name==='hull')heavyBus(k);else serviceArm(k,name,d);
  }else if(rig.key==='ball'){
   if(name==='hull')compactBus(k,rig.profile==='slanted');else crane(k,name,d);
  }else throw Error('Unknown bus '+rig.key);
  if(name==='hull')serviceFrame(k,rig.key);
  k.finish()
 }
 for (const j of rig.ports){
  const jet=new T.Group();jet.name='jet_'+j.name;jet.position.fromArray(j.pos);
  jet.quaternion.setFromUnitVectors(v(Z),v(j.axis).normalize());
  jet.userData={group:j.group,force_N:j.limit,axis:j.axis};
  links[j.link].add(jet);
  const k=kit(jet);bell(k,rig.key,j);k.finish()
 }
 parent.updateMatrixWorld(true);
 return parent
}
