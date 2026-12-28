import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
const $=id=>document.getElementById(id);
const uid='b1fbcc97214a431bbc024f7bc929c41a';
const href='https://sketchfab.com/3d-models/the-origingundamthe-origin-ver-'+uid;
document.querySelectorAll('a.author').forEach(a=>a.href=href);
const presets={
  hero:[28,4.5,[0,9.6,0],21.95,14.3],
  front:[0,0,[0,9.6,0],21.95,14.1],
  back:[180,0,[0,9.6,0],21.95,14.1],
  side:[90,0,[0,9.6,0],21.95,10],
  head:[-26,5,[0,16.32,.33],5.92,6.38],
  pack:[151,5,[0,14.79,-1.24],7.77,7.55],
  feet:[-34,7,[0,4.4,.1],10.25,9.64],
  sole:[146,-55,[0,1.24,0],6.57,9.46]
};
const rad=Math.PI/180;
const scene=new T.Scene(),cam=new T.OrthographicCamera(-1,1,1,-1,.1,160);
const stages=new Map();
let chosen='early',compare=false,wire=false,guides=false,fit='hero';
let renderer,controls;
function data(selector){
  // Read the local, packed single-mesh geometry. No network requests.
  const raw=atob($(selector).textContent.trim());
  const file=new Uint8Array(raw.length);
  for(let j=0;j<raw.length;j++)file[j]=raw.charCodeAt(j);
  const view=new DataView(file.buffer),n=view.getUint32(12,true),start=28+n;
  const desc=JSON.parse(new TextDecoder().decode(file.subarray(20,20+n)));
  const m=desc.meshes[0].primitives[0],geo=new T.BufferGeometry();
  const read=(i,kind,dim)=>{
    const a=desc.accessors[i],b=desc.bufferViews[a.bufferView];
    return new T.BufferAttribute(new kind(file.buffer,start+b.byteOffset,dim*a.count),dim);
  };
  for(let k of ['position','normal','color']){
    geo.setAttribute(k,read(m.attributes[k==='color'?'COLOR_0':k.toUpperCase()],Float32Array,3));
  }
  geo.setIndex(read(m.indices,Uint32Array,1));
  const mat=new T.MeshStandardMaterial({vertexColors:true,roughness:.595,metalness:.108,side:T.DoubleSide});
  const body=new T.Mesh(geo,mat);
  body.castShadow=body.receiveShadow=true;
  const overlay=new T.Mesh(geo,new T.MeshBasicMaterial({color:0x132337,wireframe:true,transparent:true,opacity:.57}));
  overlay.visible=false;body.add(overlay);scene.add(body);
  return {body,overlay,triangles:geo.index.count/3,url:URL.createObjectURL(new Blob([file],{type:'model/gltf-binary'}))};
}
function lamp(x,y,z,c,p,shadow){
  const l=new T.DirectionalLight(c,p);
  l.position.set(x,10+y,z);l.target.position.set(0,10,0);scene.add(l,l.target);
  if(shadow){
    l.castShadow=true;l.shadow.mapSize.set(2048,2048);
    Object.assign(l.shadow.camera,{left:-11,right:11,top:12,bottom:-12,near:1,far:62});
    l.shadow.camera.updateProjectionMatrix();
    l.shadow.normalBias=.019;l.shadow.bias=-.000085;l.shadow.radius=2.2;
  }
}
function setup(){
  renderer=new T.WebGLRenderer({canvas:$('mesh'),alpha:true,antialias:true,preserveDrawingBuffer:true});
  renderer.setPixelRatio(Math.min(2.25,window.devicePixelRatio>1?window.devicePixelRatio:1.45));
  renderer.shadowMap.enabled=true;renderer.shadowMap.type=T.PCFShadowMap;
  renderer.shadowMap.autoUpdate=false;
  renderer.toneMapping=T.ACESFilmicToneMapping;renderer.toneMappingExposure=1.14;
  scene.add(new T.HemisphereLight(0xf0f6ff,0xaeb0b9,1.36));
  lamp(-14,20,17,0xffedde,2.27,true);lamp(12,-2,14,0xa3d4ff,.83);
  lamp(8,10,-14,0xa9dbff,2.7);lamp(-14,4,-13,0xc6e3ff,1.2);
  controls=new OrbitControls(cam,$('mesh'));controls.enableDamping=false;controls.zoomSpeed=1.21;
  controls.minZoom=.4;controls.maxZoom=15;controls.zoomToCursor=true;
  controls.addEventListener('change',draw);
}
function draw(){
  if(!renderer)return;
  renderer.render(scene,cam);
  $('angle').textContent=Math.round(controls.getAzimuthalAngle()/rad)+'°  /  '+Math.round(90-controls.getPolarAngle()/rad)+'°';
  const w=$('stage').clientWidth,h=$('stage').clientHeight;
  const marks=$('marks');marks.setAttribute('viewBox','0 0 '+w+' '+h);
  let html='';
  if(guides){
    const labels=[[0,'足底'],[1.6,'踝'],[6.95,'膝'],[10.45,'髋'],[12.75,'肘'],[15.25,'肩'],[18,'头顶']];
    for(let [z,label] of labels){
       const v=new T.Vector3(0,z,0).project(cam),y=h*(1-v.y)/2;
       if(y<30||y>h-18)continue;
       html+='<path d="M 14 '+y+' H '+(w-14)+'" stroke="#96cfd8" stroke-opacity=".56" stroke-dasharray="4 6"/>'+
         '<text x="19" y="'+(y-6)+'" font-size="11" font-family="monospace" stroke="#13202a" stroke-width="3" paint-order="stroke" fill="#c5f9f5">'+label+' '+z.toFixed(2)+'</text>';
    }
  }
  marks.innerHTML=html;
}
function resize(){
 if(!renderer)return;
 const box=$('stage'),w=box.clientWidth,h=box.clientHeight,aspect=w/h;
 if(!w||!h)return;
 const v=presets[fit],height=Math.max(v[3],v[4]/aspect);
 Object.assign(cam,{left:-height*aspect/2,right:height*aspect/2,top:height/2,bottom:-height/2});
 cam.updateProjectionMatrix();renderer.setSize(w,h,false);draw();
}
function setCamera(k){
 fit=k;$('preset').value=k;
 if(!renderer)return;
 const [az,el,p]=presets[k],a=az*rad,b=el*rad;
 controls.target.set(...p);
 cam.position.set(45*Math.sin(a)*Math.cos(b),45*Math.sin(b),45*Math.cos(a)*Math.cos(b)).add(controls.target);
 cam.zoom=1;cam.lookAt(controls.target);cam.updateProjectionMatrix();
 controls.update();resize();
}
function pick(k){
 chosen=k;const middle=k==='middle',prefix=middle?'middle-':'';
 if(!stages.has(k))stages.set(k,data(middle?'b':'a'));
 const state=stages.get(k);
 for(const [id,{body,overlay}] of stages){
   body.visible=id===chosen;overlay.visible=wire;
 }
 for(let id of ['early','middle'])$(id).setAttribute('aria-pressed',String(k===id));
 $('state').textContent=middle?'中期 · 双剑柄　/　MIDDLE':'前期 · 左肩炮　/　EARLY';
 $('title').textContent=middle?'中期型 · 轻装外观':'前期型 · 左臂持盾';
 $('desc').textContent=middle?'采用对称的胸口盖板与双侧剑柄。省去盾、右手外载和左前臂附加件，便于观察腰部、肘和膝的外形。':'左肩炮、右后剑柄、非对称胸口与左臂附加件。采用盾牌观察窗朝下的一种持盾方式，切换后视可见背包和小腿喷口。';
 $('tris').textContent=state.triangles.toLocaleString('en-US');
 $('get').href=state.url;
 const name=middle?'RX-78-02-middle':'RX-78-02';$('get').download=name+'.glb';$('blend').href=name+'.blend';
 const views=middle?{overview:'斜视',front:'正视',reverse:'后视'}:{overview:'斜视',front:'正视',reverse:'后视',head:'头胸',threequarter:'右侧',underside:'脚底'};
 $('views').innerHTML=Object.entries(views).map(([key,value])=>'<a target="_blank" rel="noopener" href="'+prefix+key+'.png">'+value+' ↗</a>').join('');
 if(!renderer){$('fallback').src=prefix+'overview.png';return}
 renderer.shadowMap.needsUpdate=true;
 draw();
}
function paired(on){
 compare=on;
 $('compare').setAttribute('aria-pressed',String(on));$('compare').textContent=on?'收起对照':'对照 Sketchfab ↗';
 $('deck').classList.toggle('compare',on);$('remote').hidden=!on;
 $('online').replaceChildren();
 if(on){
   const f=document.createElement('iframe');f.setAttribute('allowfullscreen','');
   f.title='ガンダム（THE ORIGIN版) / Gundam (THE ORIGIN ver) · みそ太郎';
   f.src='https://sketchfab.com/models/'+uid+'/embed?autospin=0&autostart=0';
   f.referrerPolicy='no-referrer';
   $('online').append(f);
 }
 resize();
}
try{setup()}catch(e){
 renderer=null;$('mesh').hidden=true;$('fallback').hidden=false;
 $('light').textContent='当前浏览器无法启动 WebGL 2，已切换至静态渲染图。';
 for(let id of ['ruler','edges','preset','in','out','home'])$(id).disabled=true;
}
for(let id of ['early','middle'])$(id).onclick=()=>pick(id);
$('compare').onclick=()=>paired(!compare);
$('preset').onchange=e=>setCamera(e.target.value);
$('ruler').onclick=e=>{guides=!guides;e.currentTarget.setAttribute('aria-pressed',String(guides));draw()};
$('edges').onclick=e=>{wire=!wire;e.currentTarget.setAttribute('aria-pressed',String(wire));pick(chosen)};
$('home').onclick=()=>setCamera('hero');
for(const [id,x] of [['in',1.28],['out',1/1.28]])$(id).onclick=()=>{
 cam.zoom=T.MathUtils.clamp(cam.zoom*x,controls.minZoom,controls.maxZoom);cam.updateProjectionMatrix();draw();
};
$('mesh').ondblclick=()=>setCamera('hero');
pick(location.hash==='#middle'?'middle':'early');setCamera('hero');
new ResizeObserver(resize).observe($('stage'));
