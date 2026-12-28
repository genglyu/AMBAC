import * as T from 'three';
import { buildRobot } from './models.js';
const pi=Math.PI, rad=pi/180;
const UP = new T.Vector3(0,0,1);
const palette={red:0xff513b, white:0xe4e7e7};
function segments(points,color,opacity=1,depthTest=true) {
  const geo=new T.BufferGeometry();
  geo.setAttribute('position',new T.Float32BufferAttribute(points,3));
  return new T.LineSegments(geo,new T.LineBasicMaterial({color,transparent:true,opacity,depthTest}));
}
function sky(){
  let seed=1927;
  const rng=()=>((seed=Math.imul(1664525,seed)+1013904223>>>0)/4294967296);
  const group=new T.Group();
  for (const [count,px,color] of [[7000,1,0x41464c],[2500,1.5,0x5a5f65],[450,1.8,0xc5cdd3]]) {
    const pos=[];
    for(let i=0;i<count;i++){
      const z=rng()*2-1, r=Math.sqrt(1-z*z), u=rng()*2*pi;
      pos.push(55*r*Math.cos(u),55*r*Math.sin(u),55*z);
    }
    const geometry=new T.BufferGeometry();
    geometry.setAttribute('position',new T.Float32BufferAttribute(pos,3));
    group.add(new T.Points(geometry,new T.PointsMaterial({color,size:px,sizeAttenuation:false})));
  }
  return group;
}
function compass(){
  const group = new T.Group();
  const arcs=[], ticks=[], bold=[];
  for(let i=0;i<720;i++){
    const a=i*pi/360, b=(i+1)*pi/360;
    for(const r of [10,10.82]){
      if(r>10 && i%5<2)continue;
      arcs.push(r*Math.cos(a),r*Math.sin(a),0,r*Math.cos(b),r*Math.sin(b),0);
    }
    if(i%4===0){
      const r=(i%60===0)?10.81:(i%20===0?10.55:10.26);
      const arr=i%20===0?bold:ticks;
      arr.push(10*Math.cos(a),10*Math.sin(a),0,r*Math.cos(a),r*Math.sin(a),0);
    }
  }
  group.add(segments(arcs,0x56606a,.7),segments(ticks,0xa4a9ac,.62),segments(bold,0xe9ecec,.82));
  const refs=[];
  for(const s of [-1,1]){
    for(let i=0;i<21;i++){
      const v=s*(i*.43+1.01);
      refs.push(v,0,0,v+s*.19,0,0,0,v,0,0,v+s*.19,0);
    }
  }
  group.add(segments(refs,0x88939d,.54));
  const pointer=new T.Group();
  pointer.add(segments([.34,0,.06,10.74,0,.06,9.79,-.42,.06,10.74,0,.06,9.79,.42,.06,10.74,0,.06],palette.red,1));
  const tip=new T.Mesh(new T.ConeGeometry(.21,.81,4),new T.MeshBasicMaterial({color:palette.red}));
  tip.position.set(10.3,0,.06);tip.rotation.z=-pi/2;pointer.add(tip);
  const base=new T.Mesh(new T.OctahedronGeometry(.17),new T.MeshBasicMaterial({color:palette.white}));
  base.position.x=10.3;
  group.add(pointer,base);
  const sweep=new T.Mesh(new T.RingGeometry(9.82,10.02,720,1,0,2*pi),
                          new T.MeshBasicMaterial({color:palette.red,side:T.DoubleSide}));
  sweep.position.z=.02;
  group.add(sweep);
  return {group,update(angle){
    pointer.rotation.z=angle*rad;
    sweep.rotation.y=angle<0?pi:0;
    sweep.rotation.z=angle<0?pi:0;
    sweep.geometry.setDrawRange(0,6*Math.round(Math.abs(angle)*720/360));
  }};
}
// Each pointer includes a fin along the local +Z. This makes pure roll
// visible even when the forward (+X) directions coincide.
function alignment(isGoal){
  const group=new T.Group();
  const R=isGoal?10.84:10.34;
  const color=isGoal?0x71cadb:0xff5033;
  const rim=[],marks=[],upright=[],arrow=[];
  for(let i=0;i<360;i++){
    const a=i*pi/180, b=(i+1)*pi/180;
    const x=Math.cos(a),y=Math.sin(a);
    if(!isGoal||i%5>1)rim.push(R*x,R*y,0,R*Math.cos(b),R*Math.sin(b),0);
    if(i%10===0) {
      const l=i%90===0?.53:i%30===0?.28:.13;
      marks.push(R*x,R*y,0,(R+l)*x,(R+l)*y,0);
    }
    if(i<90&&i%6>=2)upright.push(R*x,0,R*y,R*Math.cos(b),0,R*Math.sin(b));
    if(i%4>0||!isGoal)arrow.push(R*i/360,0,0,R*(i+1)/360,0,0);
  }
  const mat = new T.MeshBasicMaterial({color});
  const tip = new T.Mesh(new T.ConeGeometry(isGoal?.32:.28,.97,5),mat);
  tip.rotation.z=-pi/2;tip.position.x=R;
  if(isGoal) {
    const outer = new T.Mesh(new T.RingGeometry(R-.13,R+.13,100,1,-.19,.38),
         new T.MeshBasicMaterial({color,side:T.DoubleSide,transparent:true,opacity:.43}));
    group.add(outer);
  }
  const up = new T.Mesh(new T.OctahedronGeometry(.19),mat);
  up.position.z=R;
  group.add(segments(rim,color,isGoal?.47:.29),segments(marks,color,.6),
            segments(upright,color,.48),segments(arrow,color,isGoal?.89:1),tip,up);
  return group;
}

function plume(){
  const group=new T.Group();
  for(const [r,h,c,o] of [[.36,3.2,0xff3b24,.44],[.18,2.4,0xff8b56,.98],[.12,1.7,0xfff7dc,1]]){
    const mesh = new T.Mesh(new T.ConeGeometry(r,h,14),
      new T.MeshBasicMaterial({color:c,transparent:true,opacity:o,blending:T.AdditiveBlending,depthWrite:false}));
    mesh.position.y=h/2;group.add(mesh);
  }
  const end=new T.Mesh(new T.SphereGeometry(.22,12,8),new T.MeshBasicMaterial({color:0xffeddd}));
  group.add(end);
  return group;
}
const tmpQ=new T.Quaternion(), tempV=new T.Vector3(), Y=new T.Vector3(0,1,0);
function vec(v,arr,i){return v.set(arr[i],arr[i+1],arr[i+2]);}
function quat(q,arr,i){return q.set(arr[i+1],arr[i+2],arr[i+3],arr[i]).normalize();}
function pose(item,frame,asset){
  const a=item.frames, s=item.stride, n=Math.min(item.count,frame);
  const start=Math.floor(n)*s, next=Math.min(start+s,item.count*s), fraction=n%1;
  for(let b=0;b<asset.length;b++){
    const mesh=asset[b],j=15+7*b;
    vec(mesh.position,a,start+j).lerp(vec(tempV,a,next+j),fraction);
    quat(mesh.quaternion,a,start+j+3).slerp(quat(tmpQ,a,next+j+3),fraction);
  }
}
export function read(item,u,column){
  const n=Math.max(0,Math.min(item.count,u*item.count)), x=Math.floor(n), mix=n-x;
  const a=item.frames[x*item.stride+column];
  return x===item.count?a:a+(item.frames[(x+1)*item.stride+column]-a)*mix;
}
function trackPoint(rig,body) {
  if(rig==='platform')return body.position.clone();
  const tip = new T.Vector3(...(rig==='wheel'?[1.5,0,0]:[0,0,rig==='spatial'?-2.81:-5.85]));
  return tip.applyQuaternion(body.quaternion).add(body.position);
}
export class Scene {
  constructor(canvas){
    this.canvas=canvas;
    this.renderer=new T.WebGLRenderer({canvas,antialias:true,preserveDrawingBuffer:true});
    this.renderer.setPixelRatio(Math.min(2,window.devicePixelRatio));
    this.renderer.shadowMap.enabled=true;
    this.renderer.shadowMap.type=T.PCFShadowMap;
    this.renderer.toneMapping=T.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure=1.01;
    this.scene=new T.Scene();
    this.scene.background=new T.Color(0x0c0e10);
    this.camera=new T.OrthographicCamera(-15,15,10,-10,.1,180);
    this.camera.up.copy(UP);
    this.cache={};
    this.compass=compass();
    this.jets=Array.from({length:12},plume);
    this.target=alignment(true);
    this.live=alignment(false);
    this.scene.add(this.target,this.live);
    this.space=sky();
    this.scene.add(this.space,this.compass.group,...this.jets);
    const hemi=new T.HemisphereLight(0xeef3ff,0x777b88,1.45);
    hemi.position.set(0,0,40);this.scene.add(hemi);
    const key=new T.DirectionalLight(0xfff7e9,3.25);
    key.position.set(11,-9,17);
    key.castShadow=true;
    Object.assign(key.shadow.camera,{left:-15,right:15,top:15,bottom:-15,near:.01,far:60});
    key.shadow.mapSize.set(1024,1024);
    key.shadow.normalBias=.025;key.shadow.bias=-.00025;
    const edge=new T.DirectionalLight(0xd4e4ff,3.5);
    edge.position.set(-7,10,7);
    const fill=new T.DirectionalLight(0xc4d6ed,1.17);
    fill.position.set(3,9,-3);
    this.scene.add(key,edge,fill);
    this.showTrail=true;this.showRing=true;this.look='paint';
    this.u=0;
  }
  setCase(item){
    if(this.robot)this.scene.remove(...this.robot);
    if(this.trail){
      this.scene.remove(this.trail);this.trail.geometry.dispose();this.trail.material.dispose();
    }
    this.item=item;
    this.robot=this.cache[item.rig]??=buildRobot(item.rig);
    this.scene.add(...this.robot);
    const points=[];
    const b=item.rig==='platform'?3:item.rig==='spatial'?2:1;
    for(let i=0;i<=item.count;i++){
      pose(item,i,this.robot);
      points.push(trackPoint(item.rig,this.robot[b]));
    }
    this.trail=new T.Line(new T.BufferGeometry().setFromPoints(points),
      new T.LineBasicMaterial({color:0xff7160,transparent:true,opacity:.8}));
    this.scene.add(this.trail);
    if(item.rig==='spatial')quat(this.target.quaternion,item.goalQuat,0);
    this.compass.group.scale.setScalar(item.rig==='wheel'?.51:1);
    this.compass.group.rotation.x=item.pitch?-pi/2:0;
    this.reset();
  }
  reset(view='oblique'){
    const rig=this.item.rig;
    this.az=rig==='platform'?-72:rig==='wheel'?-42:rig==='spatial'?42:-36;
    this.el=rig==='platform'?58:rig==='wheel'?46:rig==='spatial'?23:17;
    if(view==='top'){this.az=-90;this.el=89.98;}
    if(view==='front'){this.az=0;this.el=0;}
    if(view==='side'){this.az=-90;this.el=0;}
    this.zoom=1;
    this.draw(this.u);
  }
  resize(width,height){
    this.width=Math.max(1,width);this.height=Math.max(1,height);
    this.renderer.setSize(this.width,this.height,false);
    if(this.item)this.draw(this.u);
  }
  draw(u){
    const c=this.item;
    this.u=u;
    if(!c||!this.width)return;
    const rig=c.rig, n=c.count*u;
    pose(c,n,this.robot);
    for(const node of this.robot) {
      node.userData.skin.visible=this.look==='paint';
      node.userData.mechanical.visible=this.look==='blocks';
    }
    const offset=Math.min(c.count,Math.floor(n))*c.stride;
    const com=new T.Vector3(read(c,u,12),read(c,u,13),read(c,u,14));
    this.compass.group.position.copy(com);
    const spatial=rig==='spatial';
    this.compass.group.visible=this.showRing&&!spatial;
    this.target.visible=this.live.visible=this.showRing&&spatial;
    if(spatial){
      if(c.switchAt)quat(this.target.quaternion,u<c.switchAt?c.priorQuat:c.goalQuat,0);
      this.target.position.copy(com);this.live.position.copy(com);
      this.live.quaternion.copy(this.robot[0].quaternion);
    }
    this.compass.update(read(c,u,0));
    this.trail.visible=this.showTrail;
    this.trail.geometry.setDrawRange(0,Math.floor(n)+1);
    for(let jet=0;jet<this.jets.length;jet++){
      const fixed=spatial&&c.stats.fixed_axes;
      const group=this.jets[jet];
      const i=fixed?Math.floor(jet/3):jet;
      const base=15+7*c.bodies;
      group.visible=false;
      if(c.mount==='off'||i>=(c.pods||2))continue;
      const direction=vec(tempV,c.frames,offset+base+3*(c.pods||2)+3*i);
      if(fixed){
        // The model mounts the fixed valves along each forearm or shin's
        // three local axes. Use the signed force at the recorded sample.
        const body=2*(i+1),component=jet%3;
        const local=quat(tmpQ,c.frames,offset+15+7*body+3).invert();
        const signed=direction.applyQuaternion(local).getComponent(component);
        direction.set(0,0,0).setComponent(component,signed).applyQuaternion(this.robot[body].quaternion);
      }
      const force=direction.length();
      if(force<1)continue;
      direction.normalize().negate();
      const extent=c.mount==='main'?1.65:fixed?.74:1;
      group.visible=true;
      group.scale.set(extent,extent*(.55+.64*Math.sqrt(force/(c.mount==='main'?40000:1000))),extent);
      group.quaternion.setFromUnitVectors(Y,direction);
      const origin=base+3*i;
      group.position.set(read(c,u,origin),read(c,u,origin+1),read(c,u,origin+2));
      group.position.addScaledVector(direction,c.mount==='main'?.1:c.mount==='ankle'?1.35:c.mount==='hull'?1.1:spatial&&i>=2?1.04:.7);
    }
    const aspect=this.width/this.height;
    const center=spatial?com:rig==='humanoid'?new T.Vector3(0,0,-1.85):
      rig==='platform'?new T.Vector3(4.2,1.0,0):new T.Vector3(0,0,0);
    const size=spatial?26.65:rig==='wheel'?10.7:rig==='platform'?22.5:21.9;
    const span=Math.max(size, (spatial?25.6:rig==='wheel'?11.6:rig==='platform'?25.4:22.6)/aspect)/this.zoom;
    let az=this.az*rad, el=this.el*rad;
    this.camera.position.set(Math.cos(az)*Math.cos(el),Math.sin(az)*Math.cos(el),Math.sin(el));
    this.camera.position.multiplyScalar(70).add(center);
    Object.assign(this.camera,{left:-span*aspect/2,right:span*aspect/2,top:span/2,bottom:-span/2});
    this.camera.lookAt(center);
    this.camera.updateProjectionMatrix();
    this.renderer.render(this.scene,this.camera);
  }
}
