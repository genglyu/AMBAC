import * as T from 'three'
import {OrbitControls} from 'three/addons/controls/OrbitControls.js'
import {gearName, massView, makeTracks} from './motion.js'
import {sha,transforms,makeBlocks,positionBlocks,inflate,archive,directory,bind,handFrames,housing} from './model.js'
import {labs,firstCase,note,phase as studyPhase,measures,accessories,chart,stops as checkpoints,grazing,trade} from './study.js'
import {dashRig,rankDashes,turnMenu} from './rush.js'
import {guardWindow} from './plate.js'

const el=id=>document.getElementById(id)
const V=v=>new T.Vector3(...v)
const fixed=(v,p=2)=>Number(v).toFixed(p)
const xyz=v=>v.toArray().map(x=>fixed(Math.abs(x)<.0005?0:x,3)).join('  ')
const put=(id,v)=>{el(id).textContent=v}
const report=(s,err=false)=>{put('status',s);el('status').dataset.error=String(err)}
const names={rx78:'高达',zaku:'扎古',ball:'铁球',zeong:'吉翁号',oggo:'食人魔'}
const fields={old:'原参数',_ms_ports:'仅换主喷口',_ms:'新参数',_ms_cant:'背包预摆',_ms_box:'简化前臂',_ms_free_l:'卸左手',_ms_free_r:'卸右手',_ms_free_lr:'卸双手'}
Object.assign(fields,{_ms:'初次测绘',instant:'立即点火',swing:'修订 · 0.5 s',visible:'仅测绘口',deploy:'展开后舱',duct:'加导流管',plate:'臂侧挂盾',cover:'全身举盾',branch:'肩甲不随轴扭',holding:'仅左臂举盾',sealed:'举盾关左肩口'})
const scenes={trim:'修订布局与制动',armed:'持械抛盾',rush:'抛盾冲刺',guard:'举盾与配平',gear:'右手装备',turn:'机动中回收',tether:'有线手部回收',ready:'预备姿势',datum:'标定零位',hand:'手部装配',shape:'无推进剂转姿',exit:'60 米变向',impact:'自碰撞恢复',field:'全向加速度'}
const actions={throw:'大力甩盾',gentle:'半速甩盾',keep:'保持锁定',open:'只开锁',standard:'原行程甩盾',early:'早开撞扣'}
const outletIndex=name=>(name.endsWith('_l')?0:2)+(name.includes('aft')?1:0)
function shieldTrack(z,brake){
  if(!z.summary.stop)return z
  if(brake)return {...z,summary:{...z.summary,braking:true}}
  const count=z.t.indexOf(z.summary.end)+1
  if(!count)throw Error('缺少惯性滑行末帧')
  const cut={...z,ids:[]}
  for(const key of ['u','lip','gimbal'])delete cut[key]
  for(const [key,arr] of Object.entries(cut))if(Array.isArray(arr))cut[key]=arr.slice(0,count)
  return cut
}
const assemblies={mounted:'装配后',raw:'原文件',apart:'接口分解',free_l:'左手分离',free_r:'右手分离',free_lr:'双手滑行',free_lr_power:'双手点火与减旋'}
const amber='#ffc078',blue='#86caff',mint='#76f1ce',gold='#fce379',slate='#96a9bd'
const palette=['#172c61','#27578c','#168497','#45c7aa','#cddb84','#ffb247']
const values=[0,.4,.8,2,4,8.5]
const bodyLabel=link=>{
  if(link==='hull')return '主体'
  if(link.startsWith('shoulder_out_'))return link.startsWith('shoulder_out_l')?'左肩外展轴':'右肩外展轴'
  const [a,b]=link.split('_')
  return (b==='l'?'左':'右')+({fore:'前臂',upper:'上臂',thigh:'大腿',shin:'小腿',foot:'足',drum:'侧舱'}[a]||a)
}
function label(m){
  const a=m.candidate||m.name
  const [j,s,n]=a.split('_')
  if(j==='hand')return (n==='l'?'左手':'右手')+s
  if(j==='shoulder')return (n==='l'?'左肩':'右肩')+(s==='fore'?'前':'后')
  if(j==='barrel')return (n==='l'?'左':'右')+({top:'端上',fore:'端前',aft:'端后',center:'桶身'}[s])
  if(j==='crown')return '炮座'+({fore:'前',aft:'后',l:'左',r:'右'}[s])
  if(m.pitch_only)return (s==='l'?'左':'右')+(m.rear?'背':'胸')
  if(j==='lower')return '腹部'
  if(j==='aft'&&Number.isInteger(+s))return '后排 '+(+s+1)
  const part={main:'背',sole1:'足 1',sole2:'足 2',back:'斜后',front:'前排',pod:'舱',fore:'前向',aft:'后向',side0:'侧上',side1:'侧下'}
  return (s==='l'?'左':'右')+(part[j]||j)
}
function choices(id,list,value,onSelect){
  const target=el(id)
  target.replaceChildren()
  for(const [key,label] of Object.entries(list)){
    const btn=document.createElement('button')
    btn.type='button'
    btn.dataset.value=key
    btn.innerHTML=label
    btn.setAttribute('aria-pressed',key===String(value))
    btn.onclick=()=>onSelect(key)
    target.append(btn)
  }
}
function markChoice(id,key){
  for(const b of el(id).children)b.setAttribute('aria-pressed',b.dataset.value===String(key))
}
function pair(title,a,b){
  return '<div class="series">'+title+'</div><div class="big">'+[a,b].map(([n,v,u])=>
    '<div>'+n+'<strong>'+v+'<em>'+u+'</em></strong></div>').join('')+'</div>'
}
const table=rows=>'<dl>'+rows.map(([label,value])=>'<dt>'+label+'</dt><dd>'+value+'</dd>').join('')+'</dl>'
const legend=items=>items.map(([c,s])=>'<span style="--c:'+c+'">'+s+'</span>').join('')
const mono=text=>'<span class="mono">'+text+'</span>'
const finding=(s,warn=false)=>'<p class="finding'+(warn?' warn':'')+'">'+s+'</p>'
const roundSize=(n,p=2)=>Number(n.toFixed(p)).toLocaleString('en-US',{maximumFractionDigits:p})
const notes={
 rx78:'背部两台主喷口在原始姿势下朝下，尾焰可能扫到小腿。预摆绕模型关节转动 14°。每只脚有两个喷口，施力位置沿轴线移至足部碰撞盒外。',
 zaku:'每只脚有一个大喷口。背包从竖直位置预摆 12° 后可避开预备姿势的遮挡。模型包标注为 MS-06，本次沿用扎古的参考质量与推力预算。',
 ball:'两台后部主喷口倾斜，另有一台腹部喷口。八个较小开口有几何依据，功能仍是假设。预备姿势下单用辅助喷口只能在 26 个测试方向中的 14 个提供无力矩平移。',
 zeong:'裙底有两大五小七个主喷口。双手各有四个黄色矩形口，随对应前臂移动。它们使用独立阀组，装配时禁用，母机可用推力不包含这八个口。',
 oggo:'两个后向主喷口在网格中随主体运动。这里采用该安装方式，另有随侧舱旋转的试验作对照。腕部保持在模型包给出的展开长度。'
}

function dispose(root){
  if(!root)return
  root.traverse(n=>{
    n.geometry?.dispose()
    if(n.material){
      for(const t of Object.values(n.material))if(t?.isTexture){t.dispose();t.source?.data?.close?.()}
      n.material.dispose()
    }
    if(n.isSkinnedMesh)n.skeleton.dispose()
  })
  root.removeFromParent()
}
function marker(p,m){
  const holder=new T.Group()
  const r=m?.radius_m||.105
  const color=m?.independent?gold:m?.candidate?blue:m?amber:slate
  const material=new T.MeshBasicMaterial({color,transparent:true,opacity:.96})
  if(m?.corners_m){
    const pts=m.corners_m.map(v=>V(v).sub(V(m.center_m)))
    const e1=pts[0].clone().normalize(),e2=V(m.axis).cross(e1)
    pts.sort((a,b)=>Math.atan2(a.dot(e2),a.dot(e1))-Math.atan2(b.dot(e2),b.dot(e1)))
    for(let i=0;i<4;i++){
      const a=pts[i],b=pts[(i+1)%4],v=b.clone().sub(a)
      const edge=new T.Mesh(new T.CylinderGeometry(.029,.029,v.length(),8),material)
      edge.position.copy(a).lerp(b,.5)
      edge.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),v.normalize())
      holder.add(edge)
    }
  }else{
    const ring=new T.Mesh(new T.TorusGeometry(r,Math.min(.055,r*.115),8,48),material)
    holder.add(ring)
  }
  const arrow=new T.Group(), arrowMat=material.clone()
  const shaft=new T.Mesh(new T.CylinderGeometry(.036,.036,.76,8),arrowMat)
  const head=new T.Mesh(new T.ConeGeometry(.135,.25,10),arrowMat)
  shaft.position.y=.38;head.position.y=.87
  arrow.add(shaft,head)
  holder.add(arrow)
  return {p,m,holder,arrow,material,arrowMat,color,r}
}
// Undo the decimal integer deltas once. Accumulating before division
// preserves the exact rounded angles and forces used for verification.
function restorePath(rows){
  for(let n=0;n<3;n++)for(let i=1;i<rows.length;i++){
    const row=rows[i]
    for(let j=0;j<row.length;j++)row[j]+=rows[i-1][j]
  }
  for(const row of rows)for(let i=0;i<row.length;i++)row[i]/=1e9
}
function restoreWireFrames(latest){
  for(const group of ['tether','turn'])for(const z of Object.values(latest[group])){
    for(const key of ['u','gimbal','lip']){
      const prev=Array(z[key][0].length).fill(0)
      z[key]=z[key].map(row=>{
        const values=row.map((v,i)=>(prev[i]+=v)/1e8)
        if(key==='u')return values
        const vectors=[]
        for(let i=0;i<values.length;i+=3)vectors.push(values.slice(i,i+3))
        return vectors
      })
    }
    for(const path of Object.values(z.pods))restorePath(path)
    for(const line of Object.values(z.lines)){restorePath(line.start);restorePath(line.end)}
    for(const path of z.tracks||[])restorePath(path)
  }
}
async function initialize(){
  const zip=Uint8Array.from(atob(el('bundle').textContent.trim()),c=>c.charCodeAt(0))
  const data=JSON.parse(new TextDecoder().decode(await inflate(zip,'gzip')))
  restoreWireFrames(data.craft.zeong.latest)
  for(const item of Object.values(data.craft.rx78.latest.armed||{})){
    for(const track of Object.values(item))for(const key of ['q','base','world','plate'])restorePath(track[key])
  }
  for(const track of [...Object.values(data.craft.rx78.latest.rush||{}),...Object.values(data.craft.rx78.latest.retimed||{})]){
    for(const key of ['q','base','world','plate'])restorePath(track[key])
    for(const path of track.tracks)restorePath(path)
  }
  const stage=el('stage'),world=new T.Scene(),hull=new T.Group()
  const camera=new T.OrthographicCamera(-12,12,12,-12,.1,220)
  camera.up.set(0,0,1)
  const renderer=new T.WebGLRenderer({alpha:true,antialias:true,preserveDrawingBuffer:true})
  const canvas=renderer.domElement
  stage.prepend(canvas)
  canvas.setAttribute('aria-label','可旋转的机体、喷口和球面方向图')
  const controls=new OrbitControls(camera,canvas)
  controls.enableDamping=false;controls.minZoom=.22;controls.maxZoom=28
  const keyLight=new T.DirectionalLight(0xfff6e3,2.1)
  const edgeLight=new T.DirectionalLight(0xadcfff,1.8)
  edgeLight.position.set(10,-7,9)
  const sky=new T.HemisphereLight(0xffffff,0xd4e7ff,1.85)
  sky.position.set(0,0,1)
  world.add(hull,sky,keyLight,edgeLight)
  const ray=new T.Raycaster()
  const directions=data.direction.map(V)
  const fg=new T.BufferGeometry().setFromPoints(directions)
  fg.setIndex(data.faces.flat())
  fg.setAttribute('color',new T.Float32BufferAttribute(new Float32Array(directions.length*3),3))
  const sphere=new T.Mesh(fg,new T.MeshBasicMaterial({vertexColors:true,side:T.DoubleSide}))
  const cursor=new T.Mesh(new T.SphereGeometry(.022,20,12),new T.MeshBasicMaterial({color:0xffffff}))
  sphere.add(cursor);world.add(sphere)
  el('color').style.background='linear-gradient(to right,'+palette.join(',')+')'
  el('range').innerHTML=values.map(v=>'<span>'+v+'</span>').join('')
  let key='zeong',mode='trim',style='mechanics',config='_ms',assembly='mounted',selection,coord=0
  let preset='',revised=false,built
  const timings={}
  const place=accessories(hull)
  const chest=guardWindow(hull)
  let trails,dash,gearProxy,gearItem,perspective='world',strategy='loaded',action='throw',platePose
  const allPaths=()=>mode==='turn'&&perspective==='world'
  const shieldView=()=>mode==='rush'||mode==='armed'
  const hasRack=id=>Object.hasOwn(data.craft.rx78.latest.drawCosts.settled,id)
  const drawing=()=>mode==='rush'&&hasRack(preset)
  const seconds=()=>mode==='turn'||shieldView()
  const gating=p=>mode==='rush'&&(
    (track.t[frame]>=track.summary.gate&&track.summary.closed.includes(p.name))||
    (track.grasped?.[frame]&&track.summary.moreClosed?.includes(p.name)))
  const socketView=()=>mode==='turn'&&['l','r'].includes(perspective)
  let current,boxes,skin,source,entry=0,span=22,frame=0,clockRun=0,playing=false,last=0
  let aim=false,track,markers=[],pose,units,chosen,zoomOn=false
  let armShift=new T.Vector3(),priorAnchor=null
  const cameraDefault=()=>{
    const target={rx78:[0,0,-1.4],zaku:[0,0,-1.4],ball:[3.65,0,.7],zeong:[1.1,0,0],oggo:[.5,0,0]}[key]
    let axis={rx78:[-1,-.62,-.33],zaku:[-1,-.57,-.27],ball:[-.87,-1,-.33],zeong:[1,.64,.32],oggo:[-1,.64,.19]}[key]
    let center=target
    span={rx78:23.8,zaku:23.6,ball:22.8,zeong:23.2,oggo:14.6}[key]
    if(mode==='hand'){axis=assembly==='raw'?[.7,1,.17]:[-.65,1,.44];span=23.5}
    if(mode==='hand'&&track?.pods){
      const side=assembly==='free_r'?-1:1
      axis=[.68,side,.25];center=[3.2,0,-1.7];span=28
      if(track.motors){axis=[-.68,.80,-.44];center=[7,0,-2.9];span=34}
    }
    if(mode==='field'){center=[0,0,0];axis=[1,-1,.7];span=2.58}
    if(mode==='trim'){
      axis={rx78:[1,1,.35],zaku:[-1,.8,-.3],ball:[1,1,.46],zeong:[1,.75,-.44],oggo:[1,.9,.55]}[key]
      if(preset==='deployed')axis=[-1,.45,-.25]
      if(key==='oggo'){center=[.5,0,-1.2];span=16.8}
    }
    if(mode==='guard'){center=[0,2,-.1];axis=[1,-.55,.22];span=25.5}
    if(shieldView()){
      center=[0,1,-1.1];axis=[1,-.39,.26];span=26
      armShift.set(0,0,0)
      priorAnchor=null
      if(mode==='rush'){axis=[.54,1,.28];span=31}
      if(el('framing').value==='nose')axis=[1,.32,-.72]
      if(el('framing').value==='tail')axis=[-1,.13,-.36]
      if(el('framing').value==='rack')axis=[-1,.76,.41]
      if(el('framing').value==='plate'){axis=[.72,1,.34];span=15}
      if(el('framing').value==='front'){axis=[1,0,0];span=13.5}
      if(el('framing').value==='latch'){axis=[1,-.065,.12];span=3.8}
    }
    if(mode==='tether'){
      const far=preset==='reach'
      center=far?[13,0,-8.6]:[10,0,-6.7]
      axis=[1,.32,.52];span=far?57:47
    }
    if(mode==='turn'){
      axis=allPaths()?[.82,.29,1.24]:[.84,.52,.66]
      span=allPaths()?80:51
      center=allPaths()?trails.center:[10,3,-6]
      if(socketView()){
        const side=perspective==='l'?1:-1
        const a=V(track.lines[perspective].start[0])
        center=a.addScaledVector(new T.Vector3(.65,.36*side,-.67),2.25).toArray()
        axis=[-.4,side,.3];span=12.3
      }
    }
    if(mode==='gear'){
      axis=[.86,-1,.20];span=29;center=[1,-.7,-2]
      if(!gearItem.rigid){axis=[.25,-1,.64];span=80;center=[24,5,14]}
    }
    if(mode==='exit'){center=[0,0,0];span*=1.21}
    zoomOn=false
    controls.target.copy(V(center))
    camera.position.copy(controls.target).addScaledVector(V(axis).normalize(),mode==='rush'?110:span>55?100:55)
    camera.zoom=1
    size()
    controls.update()
    if(shieldView()&&platePose)frameShield()
  }
  function projection(){
    const w=Math.max(1,stage.clientWidth),h=Math.max(1,stage.clientHeight),aspect=w/h
    const extent=span*.5*Math.max(1,(key==='ball'&&mode!=='field'?1.17:1.02)/aspect)
    camera.left=-extent*aspect;camera.right=extent*aspect
    camera.top=extent;camera.bottom=-extent;camera.updateProjectionMatrix()
  }
  function frameShield(){
    if(zoomOn||!platePose)return
    const k=el('framing').value
    const off=V(platePose.world)
    const distance=Math.max(0,off.y-5.5)
    const attached=k==='latch'||k==='front'||k==='rack'
    const center=V([0,1,-1.1])
    let shift=k==='plate'?off.sub(center):new T.Vector3(0,k==='both'?distance*.5:0,0)
    if(mode==='rush'&&!attached){
      // A post-release plate can move in any direction. Track the recorded
      // hull translation, with manual orbit and pan retained across frames.
      const follow=hull.position.clone().add(V([1,0,0]))
      if(k==='both')follow.lerp(V(platePose.world),.5)
      if(k==='nose')follow.copy(hull.position)
      if(k==='tail')follow.copy(hull.position).add(V([-1,0,1]))
      if(k!=='plate')shift=follow.sub(center)
    }
    if(attached){
      const latch=k==='latch'
      const p=latch?V(current.shieldRig.pin_m).applyMatrix4(pose.get('fore_l')):k==='rack'?V([-1.12,2.35,6.68]):V([1.18,0,2.5])
      shift=p.applyQuaternion(hull.quaternion).add(hull.position).sub(center)
      // Rotate the user's current orbit with the arm or the hull.
      const a=hull.quaternion.clone()
      if(latch)a.multiply(new T.Quaternion().setFromRotationMatrix(pose.get('fore_l')).normalize())
      const turn=priorAnchor?a.clone().multiply(priorAnchor.invert()):a
      camera.position.sub(controls.target).applyQuaternion(turn).add(controls.target)
      priorAnchor=a
    }
    const delta=shift.clone().sub(armShift)
    armShift=shift
    camera.position.add(delta);controls.target.add(delta)
    const aspect=Math.max(1.02,stage.clientWidth/Math.max(1,stage.clientHeight))
    span=k==='latch'?3.8:k==='rack'?7.4:k==='front'?13.5:k==='plate'?15:k==='hull'?26:Math.max(26,(24+distance)/aspect,14+distance*.4)
    if(mode==='rush'&&!attached&&k!=='plate'){
      const delta=V(platePose.world).sub(hull.position).applyQuaternion(camera.quaternion.clone().invert())
      span=k==='both'?Math.max(27,(34+Math.abs(delta.x))/aspect,24+Math.abs(delta.y)):k==='nose'?25:k==='tail'?22:Math.max(23,33/aspect)
    }
    projection()
    controls.update()
  }
  function size(){
    const w=Math.max(1,stage.clientWidth),h=Math.max(1,stage.clientHeight)
    projection()
    if(shieldView()&&platePose)frameShield()
    renderer.setPixelRatio(Math.min(devicePixelRatio,2))
    renderer.setSize(w,h,false)
    draw()
  }
  function draw(){
    chest.visible=mode==='armed'&&el('framing').value==='front'&&!zoomOn
    keyLight.position.copy(camera.position).add(new T.Vector3(-6,-8,20))
    renderer.render(world,camera)
    const rot=mode==='field'?new T.Quaternion():hull.quaternion
    const triad=['X','Y','Z'].map((n,i)=>{
      const v=new T.Vector3().setComponent(i,1).applyQuaternion(rot).applyQuaternion(camera.quaternion.clone().invert())
      const c=['#ff9d77','#78dfbb','#8cc2ff'][i]
      return '<g transform="scale(1 -1)"><path stroke="'+c+'" stroke-width="2" d="M0 0 L'+25*v.x+' '+25*v.y+'"/></g><text x="'+33*v.x+'" y="'+(-33*v.y+4)+'" fill="'+c+'" font-size="12" text-anchor="middle">'+n+'</text>'
    })
    el('triad').innerHTML=triad.join('')
  }
  controls.addEventListener('change',draw)
  new ResizeObserver(size).observe(stage)
  function focus(){
    if(!chosen)return
    const p=chosen.holder.position.clone().applyQuaternion(hull.quaternion).add(hull.position)
    const v=chosen.axis.clone().negate().applyQuaternion(hull.quaternion)
    const offset=new T.Vector3(.3,selection.endsWith('r')?-.75:.75,.17)
    if(chosen.m.independent)offset.set(-.5,selection.endsWith('r')?-1.7:1.7,.18)
    if(chosen.m.sample_weights){
      const j=pose.get(chosen.p.link)
      offset.copy(V([0,.47*(selection.endsWith('r')?-1:1),.8]).transformDirection(j)).multiplyScalar(.72)
    }
    camera.position.copy(p).addScaledVector(v.add(offset).normalize(),52)
    controls.target.copy(p)
    camera.zoom=span/Math.max(chosen.m.independent?6.5:4,chosen.r*4.3)
    camera.updateProjectionMatrix()
    zoomOn=true
    controls.update();draw()
  }
  function updateField(){
    const f=current.fields[config],colors=fg.getAttribute('color')
    f.values.forEach((v,i)=>{
      const j=Math.max(0,Math.min(values.length-2,values.findLastIndex(x=>v>=x)))
      const t=T.MathUtils.clamp((v-values[j])/(values[j+1]-values[j]),0,1)
      const c=new T.Color(palette[j]).lerp(new T.Color(palette[j+1]),t)
      colors.setXYZ(i,c.r,c.g,c.b)
    })
    colors.needsUpdate=true
    const v=directions[coord]
    cursor.position.copy(v).multiplyScalar(1.006)
    el('reading').innerHTML=pair(fields[config]+' · 零合力矩',['等面积均值',fixed(f.mean,3),'m/s²'],['当前方向',fixed(f.values[coord],3),'m/s²'])
    el('direction').innerHTML=table([['单位方向',mono(xyz(v))],[f.count!=null?'样本最小':'全向下限',fixed(f.lo,3)+' m/s²'],[f.count!=null?'样本最大':'峰值估计',fixed(f.hi,3)+' m/s²'],...(f.count!=null?[['喷管准备时间',fixed(f.delay,1)+' s'],['有正向解',f.count.toLocaleString('en-US')+' / '+f.values.length.toLocaleString('en-US')]]:[['方向数',f.values.length.toLocaleString('en-US')]])])
    markChoice('configs',config)
    verdict()
    draw()
  }
  function verdict(){
    let title='安装位置与方向',body=notes[key]
    if(revised)[title,body]=note(mode,key,preset,track.summary)
    if(mode==='ready')body=note('trim',key,'screen',{})[1].split('此工况')[0]
    if(mode==='datum'){title='坐标标定用零位';body='关节角全部设为零，可核对每个喷口的安装点与推力轴。'+(key==='zeong'?'手部已装配，但此时两臂与裙甲相交，飞行试验从预备姿势开始。':'零位仅供尺寸对照，飞行试验另用预备姿势。')}
    if(mode==='shape'){title='无外力矩转姿';body='目标绕 (−1, 1, 1) 单位化后的方向旋转 30°。关节作动 '+fixed(track.summary.time)+' 秒，消耗机械功 '+roundSize(track.summary.work,1)+' kJ，全程关闭喷口，结束后再自由漂移 2 秒。'}
    if(mode==='impact'){title='自碰撞与恢复';body='左臂以 28°/秒接近机体，实际接触发生在'+track.summary.pair.map(bodyLabel).join('和')+'之间。累计法向冲量 '+roundSize(track.summary.impulse,1)+' N·s，画面跟随机身原点。'}
    if(mode==='exit'){title='退让、变向、推进';body='11.2 秒时后退 60 米，速度向后 24 m/s。随后滚转并改变推进方向，25.2 秒时达到 '+fixed(track.summary.final)+' m/s。蓝绿色箭头表示实际开阀的排气方向，长度仅作提示。视角跟随机身原点，箭头显示偏转后的方向，外壳保留安装角度。'}
    if(mode==='field'){title='全向加速度';body='保持预备姿势，给喷口 0.5 秒转向时间。沿每个方向求合力矩为零时的最大加速度。保留推力预算、关节负载和尾焰遮挡。全向下限和峰值另由可行域求解。图例按分段色阶显示，均值按球面面积加权。'}
    if(mode==='field'&&current.fields[config].count!=null){
      put('note-title','保持姿态时的方向加速度')
      put('note','在 2,562 个方向逐个分配推力，限制关节载荷、阀组总量、转向范围和尾流遮挡，再由 MuJoCo 验证。颜色表示该构型下实际找到的可行加速度，零值仅表示当前方法未找到正向解。'+
        (config==='visible'?'仅保留模型上定位的喷口及候选口。':config==='branch'?'沿用全身举盾终态。肩甲跟随肩部俯仰与外展，上臂绕长轴扭转时肩甲保持原方向。':config==='sealed'?'保持全身举盾终态，只禁用左肩两个百叶窗口以隔离其贡献。':'保留未在外观上逐个确认的辅助喷口。'))
      return
    }
    if(mode==='hand'){
      title='手部与肘部接口'
      body=assembly==='raw'?'原文件的绑定姿势中，手部和四个黄色矩形口作为一个整体朝前，销尖与插孔中心相距约 3.25 米。此构型只用于对照。':assembly==='apart'?'分解图沿轴向和外侧拉开组件，以显示中央插孔和周围四个矩形口。这里的间距是展示用偏移。':track?'预备姿势下先锁臂，每侧沿销轴施加 '+roundSize(track.summary.kick,0)+' N·s 的假定弹出冲量。约 '+fixed(track.summary.out)+' 秒退销，1 秒后母机开始恢复，手部独立滑行。全程最小网格间隙 '+fixed(100*track.summary.minGap,1)+' 厘米。未计缆绳力，矩形口保持关闭。':'每侧四个黄色矩形口和手掌共用一根骨骼，按销轴与插孔同轴装配，假定插入 0.25 米。预备姿势下手部与裙甲的网格间隙约 0.49 和 0.51 米。'
      if(track?.motors){
        title='先脱销，再让手部独立点火'
        const s=track.summary
        body='每侧假设有 8,000 N·s 弹出冲量，矩形口单阀上限 20 kN。母机关闭两只会扫到手部的姿态口。第 2 秒起，每侧 4 号口以 12.5 kN 工作 0.4 秒。第 '+fixed(s.open)+' 秒两侧四口排气均已让开。第 8 秒起分三段减旋，末段关阀后再滑行 2 秒。母机和手部各自计量，手部仍有平移速度。未计缆绳反力。'
      }
    }
    put('note-title',title);put('note',body+(revised||['ready','datum'].includes(mode)?'':' 此页为早期实验，最新喷口和舵角请看「修订布局与制动」。'))
  }
  function refreshMeasurements(){
    if(mode==='field'){updateField();return}
    const z=track
    let title=current.model+' · '+(mode==='hand'?assemblies[assembly]:scenes[mode])
    if(z){
      const t=z.t[frame]
      put('stamp',fixed(t,mode==='armed'?3:2)+' / '+fixed(z.t.at(-1),mode==='armed'?3:2)+' s')
      markChoice('stops',frame)
      const phase=z.motors&&t>=z.summary.start?(t<z.summary.start+.4?'手部点火':t<z.summary.brake?'旋转滑行':'手部减旋'):'母机恢复'
      title+=' · '+(revised?studyPhase(mode,z,frame):t>=z.summary.time?'无动力保持':z.pods?(t<z.summary.out?'退销中':t<z.summary.unlock?'已退销':phase):'动作中')
      const speed=z.speed?.[frame]??0,fuel=z.fuel?.[frame]??0
      if(revised){
        const [a,b,rows]=measures(mode,z,frame,selection)
        if(socketView()){
          const line=z.lines[perspective],tag=perspective==='l'?'左':'右'
          rows.splice(2,0,[tag+'侧轴向距离',fixed(line.axial[frame],3)+' m'],[tag+'侧离轴偏差',fixed(1000*line.radius[frame],1)+' mm'])
        }
        el('reading').innerHTML=pair(title,a,b)+table(rows)
        if(!z.summary.still)el('needle').setAttribute('transform','translate('+fixed(700*t/z.t.at(-1),2)+',0)')
      }else if(mode==='exit') el('reading').innerHTML=pair(title,['质心速度',fixed(speed),'m/s'],['累计推进剂',roundSize(fuel,1),'kg'])+table([['质心位移',mono(z.pos[frame].map(v=>fixed(v,1)).join('  '))+' m'],['机身角速度',fixed(z.spin[frame],1)+' °/s']])
      else if(mode==='impact')el('reading').innerHTML=pair(title,['法向冲量',roundSize(z.impulse[frame],0),'N·s'],['机身角速度',fixed(z.spin[frame],2),'°/s'])
      else if(z.motors){
        const side=chosen?.m?.independent?chosen.p.name.at(-1):'l'
        const unit=z.motors[side], tag=side==='l'?'左手':'右手'
        const clear=Object.values(unit.blocked).filter(v=>!v[frame]).length
        el('reading').innerHTML=pair(title,[tag+'角速度',fixed(unit.spin[frame],3),'°/s'],[tag+'速度',fixed(unit.speed[frame],2),'m/s'])+table([
          ['最近间隙',fixed(z.gap[frame],3)+' m'],[tag+'排气无遮挡',clear+' / 4'],
          ['双手累计耗剂',fixed(z.motors.l.fuel[frame]+z.motors.r.fuel[frame])+' kg'],['母机累计耗剂',fixed(fuel)+' kg']])
      }
      else if(mode==='hand')el('reading').innerHTML=pair(title,['最近间隙',fixed(z.gap[frame]*100,1),'cm'],['母机角速度',fixed(z.spin[frame]),'°/s'])+table([['母机质量',fixed(z.summary.remaining/1000,2)+' t'],['累计推进剂',fixed(fuel)+' kg']])
      else el('reading').innerHTML=pair(title,['转过角度',fixed(2*Math.acos(Math.min(1,Math.abs(z.base[frame][0])))*180/Math.PI,2),'°'],['机身角速度',fixed(z.spin[frame]),'°/s'])+table([['全程推进剂','0 kg'],['关节机械功',roundSize(z.summary.work,1)+' kJ']])
    }else if(mode==='hand'){
      el('reading').innerHTML=pair(title,['单侧矩形口','4','个'],assembly==='raw'?['销尖至孔口',fixed(current.mounts.l.raw_seat_tip_distance_m),'m']:['装配插深','0.25','m'])
    }else{
      el('reading').innerHTML=pair(title,['参考质量',roundSize(current.mass/1000,2),'t'],['总推力预算',roundSize(current.force/1000,1),'kN'])
    }
    if(!chosen)return
    const {m,holder,p,axis}=chosen
    const desc=m.independent?'手部独立组件':m.pitch_only?'单轴方口':m.sample_weights?'肩甲百叶窗':m.candidate?'候选辅助口':p.group==='sole'?'足底喷口':p.group==='rcs'?'姿态喷口':'主喷口'
    const rows=[['挂点',bodyLabel(p.link)+' · 骨骼 '+m.bone],['当前坐标 / m',mono(xyz(holder.position))],['反力单位向量',mono(xyz(axis))]]
    if(m.corners_m)rows.push(['矩形边长',m.span_m.map(v=>fixed(v,3)).join(' × ')+' m'])
    else rows.push(['口缘半径',fixed(m.radius_m,3)+' m'])
    if(m.exit_extension_m>.0001)rows.push(['外移至盒外',fixed(m.exit_extension_m,3)+' m'])
    if(!m.independent)rows.push(['单阀上限',fixed(p.limit/1000,2)+' kN'])
    if(revised&&chosen.tilt!=null)rows.push([m.rear?'相对收拢位':'喷流偏角',fixed(chosen.tilt,2)+' °'])
    if(z)rows.push(['当前推力',fixed(chosen.force,3)+' kN'])
    let status=''
    if(z?.summary.disabled?.includes(p.name))status=finding('故障工况，此阀关闭。',true)
    else if(current.inhibited?.[p.name])status=finding('外观网格遮挡，试验中该口禁用。',true)
    else if(gating(p))status=finding('按抛盾路径预先关阀，避开盾牌。',true)
    else if(m.rear&&preset!=='deployed')status=finding('后舱收拢，尾流会扫到裙甲，阀门保持关闭。',true)
    else if(m.independent&&z?.lines?.[p.name.at(-1)]){
      status=finding(z.t[frame]>=z.summary.time?'对接完成，机械锁合。':chosen.force>.001?'手部独立供给，正在喷射。':'手部阀门关闭，缆绳只受拉。')
    }else if(z?.summary.braking&&z.t[frame]>=z.summary.end&&z.summary.stop.blocked.includes(p.name)){
      status=finding('制动阶段避开已脱离的盾和小腿，禁用此口。',true)
    }else if(m.sample_weights&&z?.clear&&(shieldView()||p.name.endsWith('_l'))){
      const open=z.clear[frame][outletIndex(p.name)]
      status=finding(open?(chosen.force>.001?'肩部排气通畅，正在喷射。':'盾牌已让开，喷口可用。'):'盾牌遮挡，阀门关闭。',!open)
    }else if(grazing(z,frame)&&p.name==='main_l'){
      status=finding('尾流外缘短暂擦过左脚，核心区未相交。',true)
    }else if(m.independent&&z?.motors){
      const blocked=z.motors[p.name.at(-1)].blocked[p.name][frame]
      status=finding(blocked?'排气路径有遮挡，阀门关闭。':chosen.force>.001?'手部独立供给，正在喷射。':'排气路径畅通，阀门关闭。',blocked)
    }
    else if(m.independent)status=z?.pods?.[p.name.at(-1)]?finding('组件已解锁，四个矩形口均随手部运动，自由滑行中不喷射。'):finding('手部阀组独立，停靠期间关闭。',true)
    else if(!z && mode!=='hand'){
      const report=current.blocked[mode+(aim?'_cant':'')]
      const phys=report.hits.filter(h=>h.startsWith(m.name+'/')).map(h=>bodyLabel(h.split('/')[1]))
      const skin=(report.skin[m.name]||'').split(' ').filter(Boolean).map(bodyLabel)
      status=finding('尾焰检查 · 力学盒'+(phys.length?'碰到'+[...new Set(phys)].join('、'):'通过')+'，外观网格'+(skin.length?'碰到'+[...new Set(skin)].join('、'):'通过')+'。',phys.length+skin.length>0)
    }else if(mode==='gear')status=finding(z.summary.still?'静态测绘，不作动力学求解。':'此动作关闭全部喷口。')
    else if(mode==='armed')status=finding(chosen.force>.001?'制动中，此口正在工作。':'此刻该喷口关闭。')
    else if(z)status=finding(z.summary.time<=z.t[frame]?'已关阀，关节力矩归零。':chosen.force>.001?'此刻该喷口正在工作。':'此刻该喷口关闭。')
    el('detail').innerHTML='<div class="source"><b>'+desc+'</b>'+mono(m.name)+'</div>'+table(rows)+status
  }
  function updatePose(){
    if(!current||mode==='field')return
    aim=!!current.cant&&(mode==='exit'||(!track&&el('cant').checked))
    const q=track?.q?track.q[frame]:mode==='datum'||(mode==='hand'&&assembly==='raw')?current.pose.map(()=>0):current.pose
    const base=track?.base?.[frame]
    if(allPaths()){
      hull.position.copy(V(track.world[frame]))
      trails.update(frame)
    }else if(shieldView()&&!el('spin').checked){
      hull.position.copy(V(track.world[frame]))
      if(mode==='rush')trails.update(frame)
    }
    else hull.position.set(0,0,0)
    if(trails)trails.group.visible=allPaths()||(mode==='rush'&&el('framing').value==='both'&&!el('spin').checked)
    if(base&&!socketView()&&(allPaths()||!el('spin').checked))hull.quaternion.set(base[1],base[2],base[3],base[0]).normalize()
    else hull.quaternion.identity()
    pose=transforms(current,q)
    units=handFrames(current,pose,mode==='hand'?assembly:'mounted',track?.pods,frame)
    const activeSkin=skin&&style!=='mechanics'
    el('verify').hidden=!activeSkin;el('fit').hidden=true
    if(skin)skin.group.visible=!!activeSkin
    boxes.visible=!activeSkin||style==='overlay'
    positionBlocks(boxes,pose,!!activeSkin,units)
    const pointing=revised?new Map(track.ids.map((j,i)=>[current.ports[j].name,track.gimbal[frame][i]])):null
    if(activeSkin)skin.rebind(pose,aim?current.cant:0,units,pointing,track?.summary.mounts,gearItem,track?.plate?.[frame],mode==='rush',track?.grasped?.[frame])
    if(gearProxy){
      gearProxy.group.visible=boxes.visible||!skin?.hasGear
      gearProxy.update(pose,!!activeSkin&&skin?.hasGear)
      put('gear-hint',activeSkin&&!skin.hasGear?'该文件缺少装备，叠加测绘代理。':mode==='armed'?(activeSkin&&!skin.hasShield?'文件缺少盾牌，显示力学盒。请选择含 equipment 的文件夹。':('左臂固定 · '+(action==='standard'?'内旋上限 53°':'内旋上限 100°')+' · 机身速度按不含盾的 61.5 吨质心计算，向左为正。')):gearItem.rigid?'假设每件 1.5 吨 · 喷口关闭':'原模型展开测绘 · 未计入惯量')
    }
    if(dash){
      const ready=activeSkin&&skin.hasGear&&skin.hasShield
      const item=drawing()?(track.grasped[frame]?'左手已握柄':'刀柄在左肩后'):'左手预握刀柄'
      const shield=track.free[frame]?'盾已分离':'左前臂挂盾'
      put('gear-hint',(ready?'':'力学代理 · ')+shield+' · '+item+' 0.25 t · 右手保留步枪 1.5 t · 亮刃无质量')
    }
    platePose=place(track,frame,pose,mode==='guard'?current.shield:null,current.shieldRig,activeSkin&&skin.hasShield?style:'mechanics')
    if(platePose){
      frameShield()
      if(mode==='armed'&&el('framing').value==='front')el('gear-hint').textContent+=' 绿框标出 2.7 × 4.5 米测试窗，覆盖率取护胸保持段。'
      if(el('framing').value==='latch')el('gear-hint').textContent+=' 镜头跟随左前臂，支架留在臂上。锁扣行程按 20 毫米预留。'
      stage.dataset.plate=JSON.stringify(platePose)
    }else delete stage.dataset.plate
    chosen=null
    for(const [i,g] of markers.entries()){
      const p=g.p=(aim?current.aimed:current.ports)[i]
      const {holder,m,arrow,material,arrowMat}=g
      const unit=m?.independent&&units[p.name.at(-1)]
      const group=unit?unit.matrix:pose.get(p.link)
      const index=track?.ids.indexOf(i)??-1
      const axis=index>=0?track.gimbal[frame][index]:p.axis
      const dir=g.axis=V(axis).transformDirection(group)
      const chosenNow=p.name===selection
      const force=g.force=track?.u?.[frame]?.[i]??0
      if(chosenNow)chosen=g
      holder.visible=el('show').checked && (m||el('extra').checked) && (!unit||unit.visible)
      holder.position.copy(V(index>=0&&track.lip?track.lip[frame][index]:p.pos).applyMatrix4(group))
      const swivel=revised&&(m?.rear||(current.cant&&p.group==='main'))
      if(swivel)holder.quaternion.copy(housing(m,axis))
      else if(m?.corners_m)holder.quaternion.setFromRotationMatrix(group)
      else holder.quaternion.setFromUnitVectors(new T.Vector3(0,0,1),V(p.axis).transformDirection(group))
      g.flange=(m?.corners_m?V(m.axis):new T.Vector3(0,0,1)).applyQuaternion(holder.quaternion).normalize()
      g.tilt=index>=0?V(p.axis).angleTo(V(axis))*180/Math.PI:null
      if(index>=0&&m?.pitch_only)g.tilt=(Math.atan2(axis[0],axis[2])-Math.atan2(p.axis[0],p.axis[2]))*180/Math.PI
      if(mode==='guard'&&m?.sample_weights&&p.name.endsWith('_l')){
        const j=p.name.includes('aft')?1:0
        if(dir.distanceTo(V(track.reaction[frame][j]))>1e-5||holder.position.distanceTo(V(track.shoulder[frame][j]))>1e-5)
          throw Error("肩部安装点与积分记录不一致")
      }
      const local=dir.clone().negate().applyQuaternion(holder.quaternion.clone().invert())
      arrow.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),local)
      const len=m?Math.min(2.8,1+g.r):.7
      const limit=unit&&(track?.motors||track?.lines)?track.summary.cap:p.limit
      arrow.scale.set(m?1:.55,force>.001&&limit>0?len*(1+Math.sqrt(force*1000/limit)*.8):len,m?1:.55)
      const lit=force>.001
      const blocked=gating(p)||current.inhibited?.[p.name]||track?.summary.disabled?.includes(p.name)||m?.rear&&preset!=='deployed'||
        (track?.summary.braking&&track.t[frame]>=track.summary.end&&track.summary.stop.blocked.includes(p.name))||
        (m?.sample_weights&&track?.clear&&(shieldView()||p.name.endsWith('_l'))&&!track.clear[frame][outletIndex(p.name)])
      const hue=grazing(track,frame)&&p.name==='main_l'?'#ff7852':lit?mint:blocked?'#de927a':g.color
      material.color.set(hue)
      arrowMat.color.set(!lit&&chosenNow?'#ffffff':hue)
      for(const mat of [material,arrowMat]){
        mat.depthTest=!chosenNow
        mat.depthWrite=!chosenNow
        mat.opacity=chosenNow?1:lit?.97:!m?.58:track?.57:.90
      }
      holder.traverse(child=>{child.renderOrder=chosenNow?12:1})
    }
    if(dash){
      const lit=track.lit[frame]
      const grasped=track.grasped?.[frame]
      const jets=dash.update(pose,!!activeSkin&&(drawing()||skin.hasGear),boxes.visible,lit,markers,grasped)
      const settled=track.t[frame]+1e-8>=(track.summary.settled??track.summary.ignition)
      stage.dataset.rush=JSON.stringify({lit,jets,grasped,settled,t:track.t[frame],world:hull.position.toArray(),speed:track.speed[frame],distance:track.along[frame],turn:track.summary.turn})
    }else delete stage.dataset.rush
    refreshMeasurements()
    if(zoomOn&&chosen){
      const newAt=chosen.holder.position.clone().applyQuaternion(hull.quaternion).add(hull.position)
      camera.position.add(newAt.clone().sub(controls.target))
      controls.target.copy(newAt);controls.update()
    }
    draw()
  }
  function timeTo(t){
    let i=0
    for(let j=1;j<track.t.length;j++)if(Math.abs(t-track.t[j])<Math.abs(t-track.t[i]))i=j
    return i
  }
  function setFrame(i){
    frame=i
    el('time').value=seconds()?track.t[i]:i
    updatePose()
  }
  function stop(){
    cancelAnimationFrame(clockRun)
    playing=false;put('play','播放')
  }
  function run(){
    if(playing){stop();return}
    if(frame===track.t.length-1)setFrame(0)
    playing=true;put('play','暂停')
    const rate=Number(el('rate').value)
    last=performance.now()-1000*track.t[frame]/rate
    const tick=now=>{
      if(!playing||!track)return
      const i=timeTo((now-last)*rate/1000)
      if(i!==frame)setFrame(i)
      if(i===track.t.length-1)stop()
      else clockRun=requestAnimationFrame(tick)
    }
    clockRun=requestAnimationFrame(tick)
  }
  function timeline(){
    stop();frame=0
    track=revised?current[mode][preset]:current.series[mode==='hand'?assembly:mode]
    if(mode==='rush'&&timings[preset])track=current.retimed[timings[preset]]
    dispose(trails?.group);trails=null
    dispose(dash?.group);dash=null
    dispose(gearProxy?.group);gearProxy=null;gearItem=null
    el('route-options').hidden=mode!=='turn'
    el('gear-options').hidden=mode!=='gear'&&!shieldView()
    el('action').hidden=mode!=='armed'
    el('framing').hidden=!shieldView()
    el('framing').querySelector('[value="front"]').hidden=mode==='rush'
    el('framing').querySelector('[value="rack"]').hidden=!drawing()
    if(!drawing()&&el('framing').value==='rack')el('framing').value='hull'
    for(const id of ['nose','tail'])el('framing').querySelector('[value="'+id+'"]').hidden=mode!=='rush'
    el('brake-label').hidden=true
    if(mode==='turn'){
      trails=makeTracks(track)
      world.add(trails.group)
      choices('camera-mode',{world:'全程航迹',follow:'跟随母机',l:'左接口',r:'右接口'},perspective,id=>{
        perspective=id
        markChoice('camera-mode',id)
        el('paths').hidden=!allPaths()
        el('spin-label').hidden=allPaths()||socketView()
        cameraDefault();updatePose()
      })
      el('paths').hidden=!allPaths()
    }
    if(mode==='gear'||shieldView()){
      gearItem=current.equipment.items[mode==='rush'?'rifle':preset]
      gearProxy=massView(gearItem)
      hull.add(gearProxy.group)
      el('strategy').hidden=!gearItem.rigid||shieldView()
      if(mode==='rush'){
        const draw=drawing()?current.drawRig:null
        dash=dashRig(draw?draw.rack:current.leftHilt,draw)
        hull.add(dash.group)
        trails=makeTracks(track)
        world.add(trails.group)
      }else if(mode==='armed'){
        if(!Object.hasOwn(track,action))action='throw'
        const available=Object.fromEntries(Object.entries(actions).filter(([k])=>Object.hasOwn(track,k)))
        const full=track[action]
        el('brake-label').hidden=!full.summary.stop
        track=shieldTrack(full,el('brake').checked)
        const switchAction=id=>{
          const t=track.t[frame]
          action=id
          view(false)
          setFrame(timeTo(t))
        }
        choices('action',available,action,switchAction)
        el('brake').onchange=()=>switchAction(action)
      }else if(gearItem.rigid){
        const both=track
        const pick=id=>{
          strategy=id
          track=id==='loaded'?both:both.reuse
          markChoice('strategy',id)
          chart(mode,track);updatePose()
        }
        choices('strategy',{loaded:'按载荷配平',reuse:'沿用空手动作'},strategy,pick)
        if(strategy==='reuse')track=both.reuse
      }
    }
    const still=!!track?.summary.still
    el('trace').hidden=!revised||still
    if(revised&&!still)chart(mode,track,el('metric').value)
    el('clock').hidden=!track||still
    el('spin-label').hidden=!track||still||allPaths()||socketView()
    el('cant-label').hidden=!current.cant||!!track
    if(!track||still)return
    el('time').step=shieldView()?.001:mode==='turn'?.01:1
    el('time').max=seconds()?track.t.at(-1):track.t.length-1
    el('time').value=0
    const t=track.summary.time
    const instants=[[0,'起点']]
    if(revised)instants.push(...checkpoints(mode,track))
    else if(mode==='exit')instants.push([11.2,'后退 60 m'],[17.2,'变向中'],[23.2,'定向推进'])
    else if(track.motors){
      const s=track.summary
      instants.push([s.out,'退销'],[s.start,'单口点火'],[s.open,'排气让开'],[s.brake,'减旋'],[s.brake+2*s.interval,'末段'])
    }
    else if(track.pods)instants.push([track.summary.out,'退销'],[track.summary.unlock,'母机恢复'],[t*.5,'滑行中'])
    else if(mode==='impact'){
      const i=track.impulse.findIndex(v=>v>0)
      if(i>0)instants.push([track.t[i],'初次接触'],[track.t[Math.min(i+4,track.t.length-2)],'受力后'])
    }else instants.push([t*.25,'25%'],[t*.5,'50%'],[t*.75,'75%'])
    if(!revised)instants.push([t,'关机'],[track.t.at(-1),'滑行结束'])
    choices('stops',Object.fromEntries(instants.map(([s,label])=>[timeTo(s),label])),0,i=>{stop();setFrame(+i)})
  }
  function view(reset=true){
    const field=mode==='field', hand=mode==='hand'
    const root=data.craft[key]
    revised=!!labs[mode]
    const measured=revised||mode==='ready'||mode==='datum'
    current=measured?{...root,...root.latest}:root
    if(mode==='guard'||shieldView()){
      current.joints=current.arm
      current.pose=[...root.pose.slice(0,4),0,...root.pose.slice(4)]
      if(drawing()){
        current.pose.splice(5,0,0)
        current.joints=current.drawRig.arm
        current.boxes={...current.boxes,...current.drawRig.boxes}
      }
      const mounts=mode==='guard'&&current.guard[preset]?.summary.mounts
      if(mounts)current.ports=current.ports.map(p=>mounts[p.name]?{...p,link:mounts[p.name]}:p)
    }
    const profile=key+'/'+measured+'/'+drawing()
    if(built!==profile){
      dispose(boxes)
      boxes=makeBlocks(current);hull.add(boxes)
      for(const g of markers)dispose(g.holder)
      markers=current.ports.map(p=>marker(p,current.marks.find(m=>m.name===p.name)))
      for(const g of markers)hull.add(g.holder)
      built=profile
    }
    el('variants').hidden=!revised
    if(revised){
      if(!Object.hasOwn(current[mode],preset))preset=firstCase(mode)
      const choicesHere=Object.fromEntries(Object.keys(current[mode]).filter(id=>labs[mode][id]).map(id=>[id,['gear','armed'].includes(mode)?gearName(key,id):labs[mode][id]]))
      choices('variants',choicesHere,preset,id=>{
        const sameMotion=drawing()&&hasRack(id)||mode==='armed'||mode==='guard'&&track.summary.route===current.guard[id].summary.route||mode==='gear'&&!track.summary.still&&id!=='chain'
        const t=sameMotion?track.t[frame]:0
        preset=id;view()
        if(t)setFrame(timeTo(t))
      })
    }
    el('dash-compare').hidden=mode!=='rush'
    el('dash-turn-label').hidden=true
    if(mode==='rush'){
      const playTiming=(id,variant,t)=>{
        const same=id===preset
        preset=id
        timings[id]=variant
        view(!same)
        setFrame(timeTo(t))
      }
      turnMenu(current.dashCosts,preset,timings[preset],id=>playTiming(preset,id,track.t[frame]))
      rankDashes(drawing()?current.drawCosts:current.dashCosts,labs.rush,preset,timings,playTiming)
    }
    el('trade').hidden=mode!=='tether'
    if(mode==='tether')trade(current.trade,preset,id=>{preset=id;view()})
    sphere.visible=field;hull.visible=!field;el('fit').hidden=true
    el('looks').hidden=el('nozzles').hidden=el('switches').hidden=el('focus').hidden=field
    el('field').hidden=el('compare').hidden=!field
    el('assembly').hidden=!hand
    put('scene-label',current.model+'  /  '+scenes[mode])
    if(hand)choices('assembly',assemblies,assembly,a=>{assembly=a;el('show').checked=true;view()})
    if(field){
      choices('configs',Object.fromEntries(Object.keys(current.fields).map(k=>[k,fields[k]])),config,k=>{config=k;updateField()})
      el('legend').innerHTML=legend([['#ffffff','选取方向']])
    }else{
      const visible=current.marks
      const preferred=mode==='rush'?'main_l':mode==='guard'?'shoulder_fore_l':['tether','turn'].includes(mode)?'hand_1_l':preset==='deployed'?'back_l':({rx78:'shoulder_fore_l',zaku:'main_l',zeong:'chest_l',oggo:'barrel_top_r',ball:'crown_fore'})[key]
      const pref=revised?visible.find(m=>m.name===preferred):assembly==='free_lr_power'?visible.find(m=>m.name==='hand_4_l'):
        hand?visible.find(m=>m.independent&&(assembly!=='free_r'||m.name.endsWith('_r'))):visible[0]
      if(reset||!visible.some(p=>p.name===selection))selection=(pref||visible[0]).name
      put('count',visible.length+' 处')
      choices('ports',Object.fromEntries(visible.map(m=>[m.name,label(m)])),selection,k=>{
        selection=k;el('show').checked=true;updateLegend()
        markChoice('ports',k)
        updatePose()
        if(zoomOn)focus()
      })
      for(const b of el('ports').children)if(current.inhibited?.[b.dataset.value]||current.turn?.[preset]?.summary.disabled?.includes(b.dataset.value))b.dataset.sealed='true'
    }
    choices('looks',{mechanics:'力学',skin:'外观',overlay:'叠加'},style,k=>{
      if(k!=='mechanics'&&!skin){
        pendingStyle=k
        el('zip').click()
        return
      }
      style=k;markChoice('looks',style);updatePose()
    })
    timeline()
    if(!field){
      el('legend').innerHTML=legend([
        [amber,'喷口 · 排气方向'],
        ...(key==='ball'?[[blue,'候选辅助口']]:[]),
        ...(key==='zeong'?[[gold,'手部矩形口']]:[]),
        ...(measured&&(shieldView()||mode==='guard'||key==='ball'||key==='oggo'||(key==='zeong'&&preset!=='deployed'))?[['#de927a','遮挡关阀']]:[]),
        ...(mode==='tether'?[['#96dbe7','缆绳 · 高张力转黄']]:[]),
        ...(track&&track.u?[[mint,'正在喷射']]:[])
      ])
      updateLegend()
    }
    markChoice('scenes',mode)
    verdict()
    if(reset)cameraDefault()
    if(field)updateField();else updatePose()
  }
  function navigate(){
    const visible=Object.fromEntries(Object.entries(scenes).filter(([k])=>['guard','armed','rush'].includes(k)?key==='rx78':k==='gear'?['rx78','zaku'].includes(key):['hand','tether','turn'].includes(k)?key==='zeong':true))
    if(!visible[mode])mode='trim'
    choices('scenes',visible,mode,k=>{
      if(k==='rush')el('framing').value='hull'
      else if(k==='armed'&&mode==='rush')el('framing').value='both'
      mode=k;assembly='mounted';preset=''
      if(k==='hand'||k==='exit'||labs[k])el('show').checked=!['turn','gear','armed','rush'].includes(k)
      view()
    })
  }
  let pendingStyle='skin'
  async function select(k){
    stop()
    const thisLoad=++entry
    key=k;current=data.craft[k];assembly='mounted'
    config='swing'
    el('cant').checked=false
    el('show').checked=!['turn','gear','armed','rush'].includes(mode)
    dispose(skin?.group)
    skin=null
    markChoice('vehicles',k)
    navigate()
    const want=style
    style='mechanics'
    view()
    if(!source)return
    if(source.single && source.single!==key){
      report('当前只载入了 '+data.craft[source.single].model+'，选择完整文件夹可查看其余外观。')
      return
    }
    report('正在读取本地 '+current.model+'…')
    try{
      const result=await bind(k,data.craft[k],source)
      if(entry!==thisLoad){dispose(result.group);return}
      skin=result;hull.add(skin.group)
      style=want==='mechanics'&&source.single?pendingStyle:want
      markChoice('looks',style)
      updatePose()
      report((source.local?(source.readShield?'本机预载五机、武器与盾牌':source.hasGear('rx78')?'本机预载五机与装备':'本机预载五机'):source.folder?(source.readShield?'已校验文件夹中的五机、两组武器与盾牌':'已校验文件夹中的五机和两组装备'):source.mounted?'已载入修正后的 MSN-02':source.single?'已载入本地 '+current.model :source.readShield?'已校验五机模型包、武器与盾牌':'已校验五机模型包')+' · 仅在本机读取')
    }catch(e){
      if(entry===thisLoad){style='mechanics';report(e.message,true);console.error(e)}
    }
  }
  el('open').onclick=()=>{pendingStyle='skin';el('zip').click()}
  el('open-folder').onclick=()=>{pendingStyle='skin';el('folder').click()}
  el('zip').onchange=el('folder').onchange=async e=>{
    const files=Array.from(e.target.files),folder=e.target===el('folder')
    if(!files.length)return
    e.target.value=''
    stop()
    const old=key,t=track?.t[frame]
    report('正在校验本地模型…')
    try{
      source=folder?await directory(files,data):await archive(files[0],data)
      style=pendingStyle
      await select(source.single||key)
      if(track&&t!=null&&key===old)setFrame(timeTo(t))
    }catch(e){report(e.message,true)}
  }
  el('verify').onclick=()=>{
    stop()
    const out=el('fit')
    out.hidden=false
    try{
      const {count,peak,handPeak,handCount,shoulderPeak,shoulderCount,roundness,gearCount,gearPeak,gripError,plateCount,platePeak,socketError,hiltCount,hiltPeak,leftGrip}=skin.check(markers,pose,units)
      out.dataset.hiltCount=String(hiltCount)
      out.dataset.hiltPeak=String(hiltPeak)
      out.dataset.leftGrip=String(leftGrip)
      out.dataset.plateCount=String(plateCount)
      out.dataset.platePeak=String(platePeak)
      out.dataset.socketError=String(socketError)
      out.dataset.gearCount=String(gearCount)
      out.dataset.gearPeak=String(gearPeak)
      out.dataset.gripError=String(gripError)
      out.dataset.handPeak=String(handPeak)
      out.dataset.handCount=String(handCount)
      out.dataset.shoulderPeak=String(shoulderPeak)
      out.dataset.shoulderCount=String(shoulderCount)
      out.dataset.ok=String(Number.isFinite(peak)&&peak<.002)
      out.dataset.residual=String(peak)
      out.textContent='核对 '+count+' 个网格顶点，最大几何残差 '+fixed(peak*1000,3)+' 毫米。'+(handCount?'手部 '+handCount+' 个角点的最大残差 '+fixed(handPeak*1000,3)+' 毫米。':'')
      if(shoulderCount)out.textContent+='肩甲 '+shoulderCount+' 个喷口中心最大残差 '+fixed(shoulderPeak*1000,3)+' 毫米。'
      if(gearItem)out.textContent+='右手挂点误差 '+fixed(gripError*1000,3)+' 毫米。'+(gearCount?'装备 '+gearCount+' 个测点最大残差 '+fixed(gearPeak*1000,3)+' 毫米。':'未载入装备外观。')
      if(hiltCount)out.textContent+='左手挂点误差 '+fixed(leftGrip*1000,3)+' 毫米，刀柄 '+hiltCount+' 个测点最大残差 '+fixed(hiltPeak*1000,3)+' 毫米。'
      if(plateCount)out.textContent+='盾牌 '+plateCount+' 个测点最大残差 '+fixed(platePeak*1000,3)+' 毫米，左臂插座残差 '+fixed(socketError*1000,3)+' 毫米。'
      if(platePose)out.textContent+=platePose.free?'已开锁，盾中心距随臂挂载位置 '+fixed(platePose.error,3)+' 米。':'左臂挂盾中心误差 '+fixed(platePose.error*1000,4)+' 毫米。'
      if(roundness)out.textContent+='桶身及端口另按平面拟合复核中心，原口缘偏离圆周最多 '+fixed(roundness*1000,3)+' 毫米。'
    }catch(e){out.textContent=e.message;out.dataset.ok='false';console.error(e)}
  }
  el('reset').onclick=cameraDefault
  el('framing').onchange=()=>{cameraDefault();updatePose()}
  el('focus').onclick=()=>{el('show').checked=true;updateLegend();updatePose();focus()}
  el('time').oninput=e=>{stop();setFrame(seconds()?timeTo(+e.target.value):+e.target.value)}
  el('play').onclick=run
  el('rate').onchange=()=>{if(playing){stop();run()}}
  el('metric').onchange=()=>{
    if(mode!=='turn')return
    chart(mode,track,el('metric').value)
    refreshMeasurements()
  }
  el('trace').onclick=e=>{
    const rect=el('trace').querySelector('svg').getBoundingClientRect()
    stop();setFrame(timeTo((e.clientX-rect.x)/rect.width*track.t.at(-1)))
  }
  el('cant').onchange=updatePose
  el('spin').onchange=updatePose
  function updateLegend(){
    for(const item of el('legend').children)item.hidden=!el('show').checked
    el('legend').querySelector('[data-aux]')?.remove()
    if(el('extra').checked&&el('show').checked){
      const s=document.createElement('span');s.style.setProperty('--c',slate)
      s.textContent='假设辅助口';s.dataset.aux='true';el('legend').append(s)
    }
  }
  function relabel(){updateLegend();updatePose()}
  el('show').onchange=relabel;el('extra').onchange=relabel
  let start
  canvas.addEventListener('pointerdown',e=>{start=[e.clientX,e.clientY]})
  canvas.addEventListener('pointerup',e=>{
    if(!start||Math.hypot(e.clientX-start[0],e.clientY-start[1])>5)return
    const rect=canvas.getBoundingClientRect()
    ray.setFromCamera(new T.Vector2((e.clientX-rect.left)/rect.width*2-1,1-(e.clientY-rect.top)/rect.height*2),camera)
    if(mode==='field'){
      const hit=ray.intersectObject(sphere,false)[0]
      if(!hit)return
      let best=-Infinity
      directions.forEach((v,i)=>{const n=v.dot(hit.point);if(n>best){best=n;coord=i}})
      updateField()
    }else{
      const list=markers.filter(m=>m.m&&m.holder.visible)
      const hit=ray.intersectObjects(list.map(g=>g.holder),true)[0]
      if(!hit)return
      let obj=hit.object
      while(obj&&obj.parent!==hull)obj=obj.parent
      const g=list.find(m=>m.holder===obj)
      if(g){selection=g.p.name;markChoice('ports',selection);updatePose()}
    }
  })
  const toward=V([1,-1,.7]).normalize()
  coord=directions.reduce((best,p,i)=>p.dot(toward)>directions[best].dot(toward)?i:best,0)
  const params=new URLSearchParams(location.hash.slice(1))
  if(Object.hasOwn(names,params.get('craft')))key=params.get('craft')
  if(Object.hasOwn(scenes,params.get('view')))mode=params.get('view')
  if(params.has('case'))preset=params.get('case')
  if(mode==='rush'&&['30','60','100'].includes(params.get('gate'))){
    el('dash-distance').value=params.get('gate')
    el('dash-ready').checked=drawing()&&params.get('ready')==='1'
    el('dash-compare').open=true
  }
  if(mode==='rush'&&params.has('turn')){
    const v=data.craft.rx78.latest.dashCosts.catalog.find(d=>d.name===preset&&d.turn_s===Number(params.get('turn')))
    if(v)timings[preset]=v.id
  }
  if(Object.hasOwn(actions,params.get('action')))action=params.get('action')
  if(['hull','plate','latch','front','both'].includes(params.get('camera'))||
    mode==='rush'&&['nose','tail'].includes(params.get('camera')))el('framing').value=params.get('camera')
  if(drawing()&&params.get('camera')==='rack')el('framing').value='rack'
  if(mode==='rush'&&(!params.has('camera')||params.get('camera')==='front'))el('framing').value='hull'
  el('brake').checked=params.get('brake')==='1'
  if(['force','drive','bend'].includes(params.get('metric')))el('metric').value=params.get('metric')
  if(['l','r','follow'].includes(params.get('camera')))perspective=params.get('camera')
  if(params.get('strategy')==='reuse')strategy='reuse'
  // This branch is enabled only in the ignored local research copy. Read
  // and check just the requested mesh instead of decoding five at startup.
  if(el('local-zeong')){
    style='skin'
    source={local:true,readShield:el('local-shield-rx78')?async()=>Uint8Array.from(atob(el('local-shield-rx78').textContent),c=>c.charCodeAt(0)).buffer:null,hasGear:k=>!!el('local-gear-'+k),async read(k,gear=false){
      const bytes=Uint8Array.from(atob(el((gear?'local-gear-':'local-')+k).textContent),c=>c.charCodeAt(0))
      if(gear){
        if(await sha(bytes)!==data.craft[k].latest.equipment.sha256)throw Error('装备文件与测绘记录不符。')
        return bytes.buffer
      }
      const mesh=await archive(new Blob([bytes]),data)
      if(mesh.single!==k||mesh.mounted)throw Error('本地机体标识与标定不符。')
      return bytes.buffer
    }}
    report('正在校验本地外观…')
  }
  choices('vehicles',Object.fromEntries(Object.keys(names).map(k=>[k,'<b>'+names[k]+'</b><span>'+data.craft[k].model+'</span>'])),key,k=>{
    if(skin&&style!=='mechanics')pendingStyle=style
    select(k).catch(failure)
  })
  await select(key)
  if(key==='zeong'&&mode==='hand'&&Object.hasOwn(assemblies,params.get('assembly'))){
    assembly=params.get('assembly');view()
  }
  if(source?.local && (mode==='ready'||!params.has('view'))) {el('show').checked=false;relabel()}
  if(track&&params.has('t'))setFrame(timeTo(Number(params.get('t'))))
  stage.dataset.ready='true'
}
function failure(e){
  el('failure').hidden=false
  put('failure','加载失败。请用支持 WebGL 2 的新版浏览器打开。'+e.message)
  console.error(e)
}
initialize().catch(failure)
