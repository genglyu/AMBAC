// Z-up. World origin tracks the measured centre of mass. All pose inputs
// come from MuJoCo. The mesh branch affects appearance only.
import * as T from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

export const V = a => new T.Vector3(...a);
const Z = V([0,0,1]);
const rad = Math.PI/180;
const matte = (color, roughness=.58, metalness=.16) => new T.MeshStandardMaterial({color,roughness,metalness});
const ink = color => new T.MeshBasicMaterial({color});
const circle = (r,n=20) => new T.SphereGeometry(r,n,12);
const loader = new GLTFLoader();
const modelColor = {rx78:0x409fac,zaku:0xd36053,ball:0xd18b35,zeong:0x827fc8,oggo:0x298979};
function addMesh(parent,shape,material,p=[0,0,0]){
 const mesh=new T.Mesh(shape,material);mesh.position.fromArray(p);parent.add(mesh);return mesh
}
function mount(parent,origin){
 const obj=new T.Group();parent.add(obj);obj.position.fromArray(origin);return obj
}
function mechanical(root,rig){
 const blocks=new T.Group(),nodes={hull:blocks},hinges=[],markers=[],jets=[],traces=[];
 root.add(blocks);
 const alloys=[matte(0xc1cfd7),matte(modelColor[rig.key]),matte(0x35607a),matte(0xe7a05a),matte(0x183445)];
 alloys.forEach(m=>m.envMapIntensity=.18); const points = new Set();
 for(const j of rig.joints){
  const f=mount(nodes[j.parent],j.origin);
  const id=j.parent.replace(/_bearing/,'')+j.origin.join('/');
  if(!points.has(id) && j.origin.some(x=>x!==0)){
   points.add(id);
   const m=addMesh(f,circle(.19),ink(0xffc37b));
   m.renderOrder=30;m.material.depthTest=false;
   markers.push(m);
  }
  nodes[j.link]=f;hinges.push([f,V(j.axis)])
 }
 for(const [name,link] of Object.entries(rig.links)){
  const tone=name==='hull'?0:/fore|shin/.test(name)?2:/foot|drum/.test(name)?3:1;
  for(const b of link.boxes){
   const geo=new T.BoxGeometry(...b.size);
   const m=addMesh(nodes[name],geo,alloys[tone],b.center);
   const edge=new T.LineSegments(new T.EdgesGeometry(geo),new T.LineBasicMaterial({color:0x163c50,transparent:true,opacity:.58}));
   m.add(edge);
  }
 }
 for(const [i,j] of rig.ports.entries()){
  const f=mount(nodes[j.link],j.pos);
  const aux=j.group==='rcs',radius=aux?.125:Math.min(.66,.20+Math.sqrt(j.limit)/1300);
  const mountRing=addMesh(f,new T.CylinderGeometry(radius*.65,radius,.195+radius*.43,20,1),alloys[4]);
  mountRing.rotation.x=Math.PI/2;
  const lip=addMesh(f,new T.TorusGeometry(radius,.108*radius+.019,8,22),ink(aux?0x568faf:0xf99134),[0,0,-(.1+radius*.21)]);
  const core=addMesh(f,new T.CircleGeometry(radius*.89,24),ink(aux?0x65d3ff:0xf68131),[0,0,-(.104+radius*.21)]);
  core.material.side=T.DoubleSide;
  // Orange arrows indicate exhaust. Their lengths encode the fraction of
  // each individual port's limit, not absolute force across unlike ports.
  const arrow=new T.ArrowHelper(V([0,0,-1]),V([0,0,0]),1,aux?0x51aacc:0xe98723,.38,.28);
  f.add(arrow);
  jets.push({i,f,axis:V(j.axis),aux,limit:j.limit,arrow,core,lip,mountRing});
  const group=new T.Group();f.add(group);
  for(let l=0;l<3;l++){
   const geo=new T.CylinderGeometry(radius*[.95,.72,.42][l],.01,[1,.8,.48][l],20,1,true);
   const plume=addMesh(group,geo,new T.MeshBasicMaterial({color:[aux?0x60dafa:0xff9040,0xffd496,0xffffff][l],transparent:true,opacity:[.48,.73,.95][l],depthWrite:false,side:T.DoubleSide}),[0,0,-[.5,.4,.24][l]]);
   plume.rotation.x=Math.PI/2;
  }
  traces.push(group);
 }
 return {blocks,hinges,jets,markers,traces,nodes}
}
async function art(meta){
 const object=(await loader.loadAsync(meta.file)).scene;
 object.quaternion.set(.5,.5,.5,.5);
 const bones=meta.human?meta.visual.map(j=>{
   const [x,y,z]=j.axis;
   const joint=object.getObjectByName(j.link);
   if(!joint)throw Error(j.link);
   return [joint,V([y,z,x]),meta.soft[j.name]]
 }):[];
 object.traverse(o=>{
  if(!o.isMesh)return;
  o.frustumCulled=false;
  for(const m of [o.material].flat()){
   if(m.userData.tuned)continue;
   m.userData.tuned=true;
   if(meta.key==='zaku'){
    m.metalness*=.57;m.roughness=Math.max(m.roughness,.4);m.color.multiplyScalar(1.21);
   }
   m.envMapIntensity=meta.key==='zaku'?.53:.21;
   if(m.name==='GUNDAM')m.emissiveIntensity=.61;
  }
 });
 return {object,bones}
}
export class Studio{
 constructor(){
  this.renderer=new T.WebGLRenderer({alpha:true,antialias:true,preserveDrawingBuffer:true,powerPreference:'high-performance'});
  const renderer=this.renderer;
  renderer.setPixelRatio(1);
  renderer.setClearColor(0,0);
  renderer.toneMapping=T.ACESFilmicToneMapping;
  renderer.toneMappingExposure=.85;renderer.shadowMap.enabled=true;renderer.shadowMap.type=T.PCFShadowMap;
  this.scene=new T.Scene();this.camera=new T.OrthographicCamera(-14,14,14,-14,.1,280);
  this.camera.up.copy(Z);
  this.scene.add(new T.HemisphereLight(0xf0f7ff,0x7496b7,.53));
  const pmrem=new T.PMREMGenerator(renderer),room=new RoomEnvironment();
  this.scene.environment=pmrem.fromScene(room,.04).texture;room.dispose();pmrem.dispose();
  for(const [pos,color,power] of [
    [[9,-6,13],0xfff3de,2.45], [[-8,6,8],0xb7e0ff,2.1],
    [[2,9,4],0xc5ddff,.46], [[-4,-7,-6],0xd6eaf7,.69],
  ]){
   const lamp=new T.DirectionalLight(color,power);lamp.position.fromArray(pos).multiplyScalar(2.8);this.scene.add(lamp);if(pos[0]===9){lamp.castShadow=true;lamp.shadow.mapSize.set(2048,2048);Object.assign(lamp.shadow.camera,{left:-17,right:17,top:17,bottom:-17,near:6,far:90});lamp.shadow.camera.updateProjectionMatrix();lamp.shadow.bias=-.00018;lamp.shadow.normalBias=.036;lamp.shadow.radius=2.5;}
  }
  this.units={};
 }
 async add(meta,allowVisual=true){
  const root=new T.Group();root.visible=false;this.scene.add(root);
  const body=mechanical(root,meta.rig);
  const skin=allowVisual&&meta.file?await art(meta):null;
  if(skin)root.add(skin.object);
  root.traverse(o=>{if(o.isMesh&&o.material?.isMeshStandardMaterial){o.castShadow=true;o.receiveShadow=true;}});this.units[meta.id]={root,body,skin,meta};
 }
 pose(id,options){
  if(this.active)this.active.root.visible=false;
  const u=this.active=this.units[id],{root,skin,body,meta}=u;
  root.visible=true;
  const {mode='physical',frame:f=null,reference=false,arrows=false,fire=false,markers=true,aux=false}=options;
  const useArt=mode==='art';
  if(useArt&&!skin)throw Error('No exterior '+id);
  if(skin) skin.object.visible=useArt;
  body.blocks.visible=!useArt;
  for(const m of body.markers)m.visible=markers;

  root.quaternion.identity();root.position.set(0,0,0);
  if(f){
   root.position.fromArray(f.q).sub(V(f.c));
   root.quaternion.set(f.q[4],f.q[5],f.q[6],f.q[3]).normalize()
  }
  if(useArt){
   skin.bones.forEach(([joint,axis,limit],i)=>{
    let a=0;
    if(f||reference){
     a=(f?f.q[i+7]:meta.rig.reference_pose_deg[i]*rad)+meta.offset[i];
     if(limit&&(a-limit[0])*limit[1]<0)a=limit[0]+limit[1]*Math.tanh((a-limit[0])/limit[1]);
    }
    joint.quaternion.setFromAxisAngle(axis,a)
   })
  }
  body.hinges.forEach(([joint,axis],i)=>joint.quaternion.setFromAxisAngle(axis,f?f.q[i+7]:(reference?meta.rig.reference_pose_deg[i]*rad:0)));
  for(const {i,f:node,axis,limit,arrow,core,aux:small} of body.jets){
   const fraction=Math.min(1,Math.max(0,(f?.u?.[i]||0)/limit));
   node.visible=!small||aux||fraction>.01;
   node.quaternion.setFromUnitVectors(Z,f?.g?.[i]?V(f.g[i]).normalize():axis);
   arrow.visible=arrows&&!small;
   if(arrow.visible)arrow.setLength(1.70+1.7*fraction,.48,.32);
   const group=body.traces[i];
   group.visible=fire&&fraction>.006;group.scale.z=(small?1.45:4.45)*Math.sqrt(fraction);
   core.material.color.setHex(fraction>.04?0xffecba:small?0x72cbee:0xed8b2e);
  }
  root.updateMatrixWorld(true);if(useArt)skin.object.traverse(o=>{if(o.isSkinnedMesh)o.skeleton.update()});
 }
 setCamera(dir,span,w,h,target=[0,0,0]){
  const cam=this.camera,center=V(target);
  cam.position.copy(V(dir).normalize().multiplyScalar(100).add(center));
  cam.up.copy(Math.abs(V(dir).normalize().z)>.999?V([1,0,0]):Z);
  cam.lookAt(center);cam.updateMatrixWorld();
  cam.top=span/2;cam.bottom=-span/2;cam.left=-span*w/h/2;cam.right=-cam.left;cam.updateProjectionMatrix();
 }
 fit(w,h,pad=1.065){
  const box=new T.Box3(),v=new T.Vector3(),cam=this.camera;
  this.active.root.traverseVisible(o=>{
   if(!(o.isMesh||o.isLine))return;
   const p=o.geometry.getAttribute('position'),M=new T.Matrix4().multiplyMatrices(cam.matrixWorldInverse,o.matrixWorld);
   for(let n=0;n<p.count;n++){
    if(o.isSkinnedMesh)o.getVertexPosition(n,v);else v.fromBufferAttribute(p,n);
    box.expandByPoint(v.applyMatrix4(M))
   }
  });
  const size=box.getSize(V([0,0,0])),ctr=box.getCenter(V([0,0,0]));
  return {span:pad*Math.max(size.y,size.x*h/w),target:ctr.applyMatrix4(cam.matrixWorld).toArray(),extent:[size.x,size.y]}
 }
 draw(id,o={}){
  const {w=1000,h=1000,dir=[1,.69,.31],span=26,target=[0,0,0],fit=false,pad}=o;
  const renderer=this.renderer;
  if(renderer.domElement.width!==w||renderer.domElement.height!==h)renderer.setSize(w,h,false);
  this.pose(id,o);this.setCamera(dir,span,w,h,target);
  if(fit){
   const frame=this.fit(w,h,pad);this.lastFit=frame;this.setCamera(dir,frame.span,w,h,frame.target)
  }
  renderer.render(this.scene,this.camera);
  return renderer.domElement
 }
 project(point,w,h){const p=V(point).project(this.camera);return [(1+p.x)*w/2,(1-p.y)*h/2]}
}
