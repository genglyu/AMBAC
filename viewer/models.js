// Original display geometry. Positions and quaternions come from MuJoCo.
// All parts on a link are rigid. No animation curves are used for the model.
import * as T from 'three';
import shapes from './mechanical.json';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

const surfaces = {};
for (const [key, hex, metal, rough] of [
  ['ice',0xe3e6e5,.24,.48],['shell',0xbec4c9,.48,.38],['plate',0x828b94,.62,.43],
  ['hinge',0x3c424b,.68,.38],['rail',0x24282e,.54,.42],['hole',0x0d1013,.22,.6],
  ['stripe',0xef3d20,.23,.62],['bronze',0xa88163,.62,.45],
]) surfaces[key] = new T.MeshStandardMaterial({color:hex, metalness:metal, roughness:rough});
surfaces.light = new T.MeshBasicMaterial({color:0xfff5de});
surfaces.signal = new T.MeshBasicMaterial({color:0xff4729});
const X = new T.Vector3(1,0,0), Y = new T.Vector3(0,1,0), Z = new T.Vector3(0,0,1);
const cache = new Map();
function part(){
  const pieces = new Map();
  function add(geo, shade, pos, rotation) {
    const shape=geo.index?geo.toNonIndexed():geo.clone();
    if(rotation?.isVector3)shape.applyQuaternion(new T.Quaternion().setFromUnitVectors(Y,rotation));
    else if(rotation)shape.applyQuaternion(new T.Quaternion().setFromEuler(new T.Euler(...rotation)));
    shape.translate(...pos);
    if(!pieces.has(shade))pieces.set(shade,[]);
    pieces.get(shade).push(shape);
  }
  function box(pos,size,color='ice',bevel=.05,rot=null){
    const key=size.join(',')+'_'+bevel;
    if(!cache.has(key))cache.set(key,bevel?new RoundedBoxGeometry(...size,1,bevel):new T.BoxGeometry(...size));
    add(cache.get(key),color,pos,rot);
  }
  function tube(pos,axis,r,l,color='hinge',r2=r,sides=24){
    add(new T.CylinderGeometry(r,r2,l,sides,1),color,pos,axis);
  }
  function pipe(a,b,r,color='hinge'){
    const start = new T.Vector3(...a), end = new T.Vector3(...b);
    const dir = end.clone().sub(start);
    tube(start.lerp(end,.5).toArray(),dir.clone().normalize(),r,dir.length(),color,r,12);
  }
  function build(){
    const group=new T.Group();
    for(const [name,list] of pieces){
      const geo=mergeGeometries(list);
      const mesh=new T.Mesh(geo,surfaces[name]);
      mesh.castShadow=mesh.receiveShadow=true;
      group.add(mesh);
      for(const item of list)item.dispose();
    }
    return group;
  }
  return {box,tube,pipe,build};
}
const sides=[-1,1];
const tau=Math.PI*2;
function trunk(split=false){
  const {box,tube,pipe,build}=part();
  // Spine, articulated belt and enclosed service backpack.
  box([0,0,2.86],[2.9,4.6,4.55],'hinge',.32);
  box([-.1,0,.04],[2.05,2.85,1.8],'rail',.28);
  for(let i=0;i<4;i++)box([.02,0,-.49+i*.37],[2.21,2.99,.18],'plate',.075);
  box([0,0,split?-.56:-1],[2.72,4.28,split?.82:1.32],'shell',.23);
  box([1.29,0,split?-.57:-1.02],[.49,1.66,split?.75:1.12],'hinge',.13);
  box([1.55,0,split?-.56:-.98],[.08,.94,.16],'stripe',.02);
  box([-1.97,0,2.22],[1.32,4.05,5.96],'rail',.17);
  for (const s of sides) {
    box([-2.56,1.08*s,3.02],[.42,1.67,3.25],'shell',.13);
    box([-2.82,1.08*s,3.19],[.2,1.05,2.1],'hinge',.07);
    for(let i=0;i<6;i++)box([-2.92,1.08*s,2.35+.34*i],[.13,.94,.12],'plate',.025);
    tube([-2.79,1.13*s,.45],X,.68,1.31,'hinge',.9);
    tube([-3.44,1.13*s,.45],X,.87,.18,'plate');
    tube([-3.55,1.13*s,.45],X,.73,.06,'hole');
    tube([-3.6,1.13*s,.45],X,.47,.05,'bronze');
    tube([-3.65,1.13*s,.45],X,.35,.05,'hole');
    tube([0,s*2.71,4.55],Y,.6,1.64,'hinge');
    tube([0,s*2.74,4.55],Y,.71,.29,'plate');
    box([0,1.82*s,3.15],[3.22,1.41,3.66],'shell',.23);
    box([.25,1.74*s,4.58],[2.87,1.54,1.19],'ice',.18);
    box([1.61,1.83*s,3.2],[.3,1.09,1.3],'rail',.1);
    for(let i=0;i<5;i++)box([1.76,1.83*s,2.78+i*.22],[.14,.87,.079],'plate',.018,[0,.19,0]);
    box([1.70,1.74*s,4.54],[.08,1.17,.26],'stripe',.04);
    box([.4,1.8*s,1.66],[2.44,1.13,1.56],'ice',.16);
    for(let i=0;i<3;i++)box([1.64,(1.53+i*.26)*s,1.38],[.056,.13,.34],'hinge',.015);
    box([1.29,1.53*s,split?-.57:-1.08],[.29,1.01,split?.65:.84],'ice',.09);
    tube([1.47,1.53*s,split?-.57:-1.08],X,.18,.14,'hinge');
    for(const y of [1.52,2.12])tube([1.72,y*s,4.91],X,.062,.11,'hinge',.062,8);
    pipe([.05,1.68*s,.67],[.07,1.51*s,-.56],.155,'bronze');
  }
  box([.38,0,3.02],[2.74,2.28,4.13],'ice',.22);
  box([1.77,0,3.98],[.15,1.95,1.36],'shell',.1);
  box([1.88,0,4.2],[.07,1.29,.4],'stripe',.03);
  box([1.92,0,4.2],[.05,.75,.07],'light',.01);
  box([1.77,0,2.36],[.19,1.76,1.37],'plate',.085);
  tube([1.93,0,2.36],X,.6,.18,'rail',.6,12);
  tube([2.04,0,2.36],X,.44,.06,'shell',.44,12);
  tube([2.09,0,2.36],X,.34,.065,'hole',.34,12);
  for(const s of sides)box([1.73,.78*s,1.35],[.08,.2,.44],'hinge',.02);
  // A wide optical pod, with three separate apertures and a radiometer.
  tube([0,0,5.47],Z,.78,1.09,'rail');
  tube([0,0,5.51],Z,.86,.23,'plate');
  box([.06,0,6.27],[2.15,2.44,1.54],'ice',.32);
  box([.95,0,6.29],[.55,2.35,.91],'rail',.17);
  box([1.22,0,6.29],[.12,1.96,.65],'hole',.08);
  for (const s of sides) {
    tube([-.04,1.17*s,6.22],Y,.42,.28,'hinge');
    tube([-.04,1.34*s,6.22],Y,.29,.11,'shell');
    box([.64,1.11*s,6.52],[.43,.16,.29],'stripe',.03);
  }
  for(const [y,r] of [[-.57,.25],[.04,.16],[.52,.14]]) {
    tube([1.32,y,6.3],X,r,.14,'plate');tube([1.4,y,6.3],X,r*.76,.08,'hole');
    tube([1.45,y,6.3],X,r*.55,.045,y<0?'signal':'light');
  }
  box([-.5,-.57,6.99],[.62,.54,.24],'plate',.07);
  tube([-.5,-.57,7.35],Z,.042,.58,'hinge',.062);
  tube([-.5,-.57,7.67],Z,.064,.1,'signal');
  return build();
}
function arm(side){
  const {box,tube,pipe,build}=part();
  tube([0,0,0],Y,.93,1.68,'rail');
  box([0,0,-.23],[2.02,1.73,1.63],'ice',.26);
  tube([0,.87*side,0],Y,.71,.18,'shell');
  tube([0,1.0*side,0],Y,.53,.16,'hinge',.53,12);
  tube([0,1.11*side,0],Y,.31,.12,'stripe',.31,12);
  tube([0,1.18*side,0],Y,.16,.05,'rail',.16,8);
  for(const s of sides){
    tube([s*.97,0,0],X,.32,.18,'rail');
    tube([s*1.08,0,0],X,.21,.09,'plate');
    tube([s*1.14,0,0],X,.14,.05,'hole');
  }
  box([0,0,-1.82],[1.22,1.36,1.89],'shell',.17);
  box([.55,0,-1.91],[.32,1.15,1.34],'ice',.1);
  box([.05,side*.68,-1.89],[.79,.18,1.22],'plate',.06);
  for(const x of [-.39,.39])pipe([x,-side*.42,-2.5],[x,-side*.42,-3.57],.16,'rail');
  tube([0,0,-3.04],Y,.54,1.47,'hinge');
  tube([0,side*.77,-3.04],Y,.32,.14,'plate');
  box([0,0,-4.51],[1.49,1.46,2.12],'ice',.145);
  box([0,0,-5.1],[1.52,1.48,.36],'stripe',.07);
  box([0,side*.72,-4.2],[.87,.15,.84],'hinge',.05);
  for(let i=0;i<3;i++)box([0,side*.815,-3.96-.24*i],[.69,.04,.07],'plate',0);
  for(const s of sides)box([.73,s*.46,-4.12],[.12,.1,.9],'plate',.017);
  tube([0,0,-5.6],Z,.58,.49,'rail');
  box([0,0,-5.87],[1.12,1.16,.76],'hinge',.15);
  for(const s of sides) {
    tube([.57*s,0,-5.85],X,.33,.25,'plate');
    tube([.72*s,0,-5.85],X,.25,.08,'hole');
    tube([.76*s,0,-5.85],X,.13,.04,'bronze');
  }
  for(let i=-1;i<=1;i++)box([.04,i*.32,-6.15],[.69,.25,.28],'plate',.055);
  return build();
}
function leg(side){
  const {box,tube,pipe,build}=part();
  tube([0,0,0],X,.86,1.82,'rail');
  tube([.9,0,0],X,.57,.16,'plate');
  tube([1.02,0,0],X,.31,.11,'hinge',.31,8);
  box([0,0,-2.29],[1.82,1.73,3.09],'ice',.18);
  box([.92,0,-2.08],[.15,1.27,1.97],'shell',.07);
  box([.99,0,-1.51],[.06,.89,.19],'stripe',.02);
  box([0,side*.83,-2.42],[1.17,.19,2.09],'plate',.06);
  box([0,side*.95,-2.42],[.91,.1,1.8],'shell',.04);
  for(const s of sides)pipe([-.58,s*.51,-3.22],[-.64,s*.51,-5.06],.23,'rail');
  tube([0,0,-4.23],Y,.76,1.74,'rail');
  tube([0,side*.92,-4.23],Y,.58,.18,'plate');
  tube([0,side*1.04,-4.23],Y,.31,.1,'hinge');
  box([.85,0,-4.28],[.57,1.35,1.18],'shell',.15);
  box([.03,0,-6.51],[1.92,1.7,3.31],'shell',.18);
  box([.89,0,-6.29],[.44,1.51,2.81],'ice',.15);
  box([.13,side*.81,-6.35],[1.44,.22,2.53],'ice',.08);
  box([.03,0,-7.47],[2.04,1.82,.32],'stripe',.08);
  for(let i=0;i<4;i++)box([1.13,0,-5.43-i*.24],[.08,.91,.089],'hinge',.018);
  for(const s of sides)box([.95,s*.51,-6.95],[.35,.19,.5],'plate',.04);
  tube([0,0,-8.22],Z,.72,.86,'hinge');
  box([.32,0,-8.82],[2.74,1.92,1.01],'rail',.17);
  box([.48,0,-8.62],[2.54,1.81,.69],'shell',.15);
  box([1.1,0,-8.53],[1.21,1.66,.59],'ice',.1,[0,.21,0]);
  for(const s of sides) {
    const end=s>0?1.71:-1.07;
    tube([end,0,-8.82],X,.35,.19,'plate');tube([end+s*.125,0,-8.82],X,.23,.09,'hole');
    tube([end+s*.17,0,-8.82],X,.13,.045,'bronze');
    box([.33,s*.86,-8.9],[1.7,.16,.28],'hinge',.055);
  }
  return build();
}

function moduleBody(wheel=false){
  const {box,tube,build}=part();
  const h=wheel?1.68:2.08;
  tube([0,0,0],Z,3.14,h*2,'hinge',3.14,36);
  for(const s of sides) {
    tube([0,0,(h-.15)*s],Z,3.24,.23,'plate',3.24,36);
    tube([0,0,(h-.42)*s],Z,3.2,.15,s>0?'stripe':'ice',3.2,36);
    box([0,3.26*s,0],[1.62,.89,1.34],'shell',.12);
    box([3.1*s,0,0],[1.1,1.63,1.39],s===1?'stripe':'rail',.12);
    for(const c of sides){
      tube([.77*c,s*3.38,0],X,.41,.35,'plate');
      tube([.96*c,s*3.38,0],X,.28,.08,'hole');
    }
  }
  for(let i=0;i<20;i++){
    const angle=i*tau/20, x=Math.cos(angle),y=Math.sin(angle);
    if(i%5!==0){
      box([3.16*x,3.16*y,0],[.22,.87,2*h-1.16],i%5===1?'shell':'ice',.08,[0,0,angle]);
      box([3.3*x,3.3*y,-.42],[.09,.46,.36],'plate',.025,[0,0,angle]);
    }
    box([2.84*x,2.84*y,h+.02],[.59,.72,.17],i%2?'ice':'shell',.045,[0,0,angle]);
    tube([2.84*x,2.84*y,h+.13],Z,.092,.09,'rail',.092,8);
  }
  tube([0,0,h+.06],Z,2.48,.24,'plate',2.48,40);
  if(!wheel){
    tube([0,0,h+.24],Z,2.19,.25,'ice',2.19,40);
    tube([0,0,h+.42],Z,1.64,.29,'rail',1.64,32);
    tube([0,0,h+.59],Z,1.29,.26,'hinge',1.29,32);
    tube([0,0,h+.75],Z,.99,.16,'hole',.99,24);
    for(let i=0;i<8;i++){
      const angle=i*tau/8;
      box([1.4*Math.cos(angle),1.4*Math.sin(angle),h+.73],[.48,.47,.3],
        i===0?'stripe':'shell',.05,[0,0,angle]);
    }
  }
  box([2.63,0,h+.25],[1.16,.43,.19],'stripe',.055);
  return build();
}
function link(length,r){
  const {box,tube,pipe,build}=part();
  tube([0,0,0],Z,r,1.63,'hinge');
  for(const s of sides){
    tube([0,0,.83*s],Z,r*.92,.24,'shell');
    tube([0,0,.99*s],Z,r*.67,.15,'rail',r*.67,12);
    tube([0,0,1.09*s],Z,r*.42,.1,'stripe',r*.42,12);
    tube([0,0,1.16*s],Z,r*.21,.07,'plate');
    pipe([r*.8,.43*s,-.12],[length-r*.8,.43*s,-.12],.092,'plate');
  }
  box([length/2,0,0],[length-.64,.79,.91],'ice',.12);
  for(const x of [length*.24,length*.76]){
    box([x,0,0],[.3,.89,.98],'hinge',.06);
    box([x+.21,0,0],[.15,.85,.95],'stripe',.03);
  }
  box([length*.5,0,.47],[length*.28,.56,.07],'shell',.03);
  for(let i=-2;i<=2;i++)box([length*.5+.17*i,0,.52],[.068,.31,.034],'hinge',.008);
  return build();
}
function cargo(){
  const {box,build}=part();
  box([0,0,0],[1.77,1.77,1.77],'stripe',.17);
  box([0,0,.88],[1.28,1.28,.075],'plate',.07);
  for(const s of sides){
    for(const t of sides) {
      box([s*.8,t*.8,0],[.25,.25,1.91],'hinge',.035);
      box([0,s*.8,t*.86],[1.74,.18,.18],'shell',.03);
      box([s*.8,0,t*.86],[.18,1.74,.18],'shell',.03);
    }
    box([s*.81,0,0],[.26,.4,1.74],'rail',.04);
  }
  for(let i=0;i<4;i++)box([-.4+i*.26,0,.94],[.12,.78,.06],'rail',0,[0,0,-.37]);
  return build();
}
function wheel(){
  const {box,tube,build}=part();
  tube([0,0,.17],Z,1.79,.47,'rail',1.79,64);
  tube([0,0,.43],Z,1.63,.19,'shell',1.63,64);
  tube([0,0,.56],Z,1.33,.16,'hinge',1.33,64);
  for(let i=0;i<12;i++){
    const a=i*tau/12;
    box([Math.cos(a),Math.sin(a),.66],[.9,.19,.13],i===0?'stripe':'plate',.02,[0,0,a]);
  }
  tube([0,0,.67],Z,.57,.21,'rail');
  tube([0,0,.82],Z,.35,.16,'shell',.35,12);
  box([1.23,0,.77],[1,.33,.14],'stripe',.03);
  return build();
}
// H-12 has real elbow and knee bodies. Every subassembly is placed at
// the corresponding MJCF joint, +z upward at the stowed posture.
function articulated(side,arm){
  const upper=part(),lower=part();
  const L=arm?3.04:4.28, distal=arm?2.81:4.49, r=arm?.57:.75;
  const {box,tube,pipe}=upper;
  const pin=(z,rad,span)=>{
    tube([0,0,z],Y,rad,span,'rail');
    tube([0,side*(span/2+.016),z],Y,rad*.86,.115,'plate',rad*.86,16);
    tube([0,side*(span/2+.094),z],Y,rad*.63,.095,'hole',rad*.63,16);
    tube([0,side*(span/2+.15),z],Y,rad*.45,.09,'stripe',rad*.45,12);
    tube([0,side*(span/2+.207),z],Y,rad*.29,.04,'rail',rad*.29,12);
    for(let i=0;i<6;i++){
      const a=i*tau/6;
      tube([rad*.72*Math.sin(a),side*(span/2+.089),z+rad*.72*Math.cos(a)],Y,.036,.05,'ice',.036,8);
    }
  };
  if(arm){
    box([0,0,-.08],[1.96,1.66,1.58],'ice',.33);
    pin(0,.77,1.65);
    for(const s of sides){
      tube([s*.99,0,0],X,.38,.18,'hinge');
      tube([s*1.10,0,0],X,.26,.09,'plate');
      tube([s*1.16,0,0],X,.17,.08,'hole');
    }
  }else{
    tube([0,0,0],X,.82,1.7,'rail');
    tube([.87,0,0],X,.61,.16,'plate');
    tube([.97,0,0],X,.39,.13,'hinge',.39,12);
    tube([1.05,0,0],X,.21,.09,'shell',.21,12);
  }
  const start=arm?.57:.9, end=L-(arm?.99:1.22),mid=(start+end)/2;
  const w=arm?1.23:1.53;
  tube([0,0,-L/2],Z,r*.58,L,'rail');
  box([0,0,-mid],[w,w,end-start],'shell',.19);
  box([w*.37,0,-mid],[w*.4,w*.9,(end-start)*.91],'ice',.14);
  box([w*.56,0,-mid+.24],[.08,w*.65,.19],'stripe',.025);
  box([0,w*side*.49,-mid],[w*.65,w*.12,end-start-.2],'plate',.07);
  for(const s of sides){
    pipe([-.23,s*r*.65,-mid],[-.2,s*r*.65,-L],r*.2,'rail');
    pipe([-.23,s*r*.65,-mid],[-.2,s*r*.65,-end-.18],r*.255,'hinge');
    box([.07,s*r*.97,-L+(arm?.65:.86)],[.59,.19,arm?.78:1.12],'hinge',.09);
    for(let i=0;i<3;i++)box([0,s*r*1.03,-mid+.15-i*.17],[.51,.045,.075],'rail',.012);
  }
  pin(-L,r,r*2.42);
  const b=lower.box,t=lower.tube;
  t([0,0,-.72],Z,r*.62,1.43,'rail');
  for(const s of sides){
    lower.pipe([0,r*s*.56,0],[0,r*s*.56,-1.62],r*.19,'plate');
    t([0,r*s*.56,-1.17],Z,r*.234,.51,'hinge');
  }
  const D=arm?1.49:2.63, W=arm?1.39:1.75, H=arm?1.06:1.24;
  const cz=-(H+D/2);
  b([0,0,cz],[W,W*.97,D],'shell',.21);
  b([W*.32,0,cz+.08],[W*.5,W*.93,D*.86],'ice',.18);
  b([0,side*W*.47,cz],[W*.78,.17,D*.9],'ice',.075);
  b([.02,0,cz-D*.29],[W*1.05,W,.27],'stripe',.06);
  b([0,side*W*.53,cz+.21],[W*.64,.09,.62],'hinge',.036);
  for(let i=0;i<3;i++)b([0,side*W*.565,cz+.4-i*.195],[W*.47,.055,.071],'plate',.01);
  for(const s of sides)b([W*.563,s*W*.28,cz+.17],[.085,.10,D*.41],'plate',.016);
  t([0,0,-distal+.32],Z,r*.83,.74,'rail');
  if(arm){
    b([0,0,-distal],[1.05,1.10,.81],'hinge',.14);
    for(let i=-1;i<2;i++)b([0,i*.31,-distal-.37],[.69,.25,.27],'plate',.04);
  }else{
    b([.32,0,-distal-.04],[2.66,1.85,.95],'rail',.16);
    b([.42,0,-distal+.15],[2.5,1.72,.71],'shell',.14);
    b([1.09,0,-distal+.26],[1.12,1.58,.52],'ice',.12,[0,.17,0]);
    for(const s of sides)b([.31,s*.83,-distal-.25],[1.74,.16,.22],'plate',.05);
  }
  for(const s of sides){
    const dx=arm?s*.52:(s>0?1.6:-1.01);
    t([dx,0,-distal],X,.315,.22,'plate');
    t([dx+s*.12,0,-distal],X,.234,.09,'hole');
    t([dx+s*.17,0,-distal],X,.131,.05,'bronze');
    const dy=s*(arm?.55:.89);
    t([0,dy,-distal],Y,arm?.23:.29,.22,'hinge');
    t([0,dy+s*.11,-distal],Y,arm?.16:.21,.08,'hole');
  }
  return [upper.build(),lower.build()];
}

function skins(rig){
  if(rig==='spatial')return [trunk(true),...articulated(1,true),...articulated(-1,true),
                             ...articulated(1,false),...articulated(-1,false)];
  if(rig==='wheel')return [moduleBody(true),wheel()];
  if(rig==='platform')return [moduleBody(),link(5.8,.76),link(4.2,.68),cargo()];
  return [trunk(),arm(1),arm(-1),leg(1),leg(-1)];
}

// Link-local, full-size MuJoCo collision primitives in the simulator's Z convention.
function primitive({kind,pos,quat,half}, material) {
  const [r,h]=half;
  const geometry = kind==='box' ? new T.BoxGeometry(...half.map(v=>v*2)) :
    kind==='sphere' ? new T.SphereGeometry(r,20,14) :
    (kind==='capsule' ? new T.CapsuleGeometry(r,2*h,6,20) :
      new T.CylinderGeometry(r,r,2*h,22)).rotateX(Math.PI/2);
  const mesh = new T.Mesh(geometry, material);
  mesh.position.fromArray(pos);
  mesh.quaternion.set(quat[1],quat[2],quat[3],quat[0]);
  mesh.add(new T.LineSegments(new T.EdgesGeometry(geometry,21),
    new T.LineBasicMaterial({color:0xd3ecea,transparent:true,opacity:.74})));
  return mesh;
}
export function buildRobot(rig) {
  const paint = skins(rig), description = shapes[rig];
  if(!description || paint.length!==description.length) throw Error('回放刚体数量不匹配');
  return paint.map((skin,i)=>{
    const node=new T.Group(), mechanical=new T.Group();
    const mat=new T.MeshStandardMaterial({color:i===0?0x90adbf:i%2?0x68b4b8:0xb68159,metalness:.13,roughness:.61});
    for(const geom of description[i]) mechanical.add(primitive(geom,mat));
    mechanical.visible=false;
    node.add(skin,mechanical);
    node.userData={skin,mechanical};
    return node;
  });
}
