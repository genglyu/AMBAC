import * as T from 'three'
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js'
import {clone as cloneSkeleton} from 'three/addons/utils/SkeletonUtils.js'

const V = a => new T.Vector3(...a)
const translate = a => new T.Matrix4().makeTranslation(...a)
const rot = (axis,angle) => new T.Matrix4().makeRotationAxis(V(axis),angle)
const mul = (...ms) => ms.reduce((p,m)=>p.multiply(m),new T.Matrix4())

// Gimballed bells swing about a socket in the source model. Skirt nozzles
// and chest grilles can steer their stream while the exit remains fixed.
export function housing(m,n) {
  if(m.rear) {
    const pitch=a=>Math.atan2(a[0],a[2])
    return new T.Quaternion().setFromAxisAngle(new T.Vector3(0,1,0),pitch(n)-pitch(m.axis))
  }
  return new T.Quaternion().setFromUnitVectors(new T.Vector3(0,0,1),V(n).normalize())
}

export function transforms(data,q) {
  const pose=new Map([['hull',new T.Matrix4()]])
  data.joints.forEach((j,i)=>pose.set(j.link,mul(pose.get(j.parent),translate(j.origin),rot(j.axis,q[i]))))
  return pose
}

export function makeBlocks(data) {
  const boxes=new T.Group()
  for (const [name,parts] of Object.entries(data.boxes)) {
    const link=new T.Group()
    link.name=name;link.matrixAutoUpdate=false
    for(const b of parts) {
      const geometry=new T.BoxGeometry(...b.size)
      const cube=new T.Mesh(geometry,new T.MeshStandardMaterial({
        color:name==='hull'?0x89a5ba:name.endsWith('_l')?0x8dc5c3:0xb1c7d8,roughness:.65,metalness:.1
      }))
      cube.position.copy(V(b.center))
      const edges=new T.LineSegments(new T.EdgesGeometry(geometry),new T.LineBasicMaterial({color:0xd4edf5,transparent:true,opacity:.65}))
      cube.add(edges);link.add(cube)
    }
    boxes.add(link)
  }
  return boxes
}


// Extra frame for the detachable unit. Its mating pin remains part of
// the forearm parent in every configuration, including the exploded view.
const dockTransform = m => {
  const R=m.rotation,t=m.translation_m
  return new T.Matrix4().set(...R[0],t[0], ...R[1],t[1], ...R[2],t[2], 0,0,0,1)
}
export function handFrames(data,pose,assembly,pods,frame=0) {
  const maps={},zero=transforms(data,data.pose.map(()=>0))
  for(const [s,m] of Object.entries(data.mounts)){
    const link='fore_'+s
    let extra=new T.Matrix4()
    if(assembly==='raw'){
      const rest=zero.get(link)
      extra=mul(rest.clone().invert(),dockTransform(m).invert(),rest)
    }else if(assembly==='apart'){
      extra=translate(m.axis.map((v,i)=>v*2.05+(i===1?(s==='l'?1.45:-1.45):0)))
    }else if(pods?.[s]){
      // A free, independent rigid body. The simulator supplies the frame
      // at the same local origin used to draw the docked arm.
      const row=pods[s][frame]
      const free=new T.Matrix4().compose(V(row.slice(0,3)),new T.Quaternion(...row.slice(3)).normalize(),new T.Vector3(1,1,1))
      extra=mul(pose.get(link).clone().invert(),free)
    }
    maps[s]={matrix:mul(pose.get(link),extra),extra,visible:true}
  }
  return maps
}

export function positionBlocks(boxes,pose,overlay,hands) {
  for (const link of boxes.children) {
    link.matrix.copy(pose.get(link.name))
    link.matrixWorldNeedsUpdate=true
    const unit=link.name.startsWith('fore_') && hands[link.name.at(-1)]
    for(const [i,box] of link.children.entries()){
      if(unit && i>0){
        box.visible=unit.visible
        box.matrixAutoUpdate=false
        box.matrix.copy(mul(unit.extra,translate(box.position.toArray())))
        box.matrixWorldNeedsUpdate=true
      }
      box.material.transparent=overlay;box.material.opacity=overlay?.16:1
      box.material.depthWrite=!overlay;box.material.needsUpdate=true
      box.children[0].material.color.setHex(overlay?0x64ffee:0xd4edf5)
    }
  }
}

export async function inflate(bytes,format) {
  const stream=new Blob([bytes]).stream().pipeThrough(new DecompressionStream(format))
  return new Response(stream).arrayBuffer()
}
export const sha=async(bytes)=>Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',bytes)),x=>x.toString(16).padStart(2,'0')).join('')

// Browser folder selection returns one common root and relative member paths.
// Only read the body, gear and shield GLBs listed in the survey.
export async function directory(files,dataset){
  const entries=new Map(), cache=new Map()
  for(const f of files){
    const name=f.webkitRelativePath.split('/').slice(1).join('/')
    if(entries.has(name))throw Error('发现重复文件名。请直接选择 test-MS-models 文件夹。')
    entries.set(name,f)
  }
  const selected=dataset.craft.rx78.latest.shieldRig
  if(!entries.has(selected.member)&&entries.has('equipment/RX-78-2.glb')){
    entries.set(selected.member,entries.get('equipment/RX-78-2.glb'))
  }
  for(const vehicle of Object.values(dataset.craft)){
    for(const meta of [vehicle,vehicle.latest.equipment,vehicle.latest.shieldRig].filter(Boolean)){
      if(meta===selected&&!entries.has(meta.member))continue
      const f=entries.get(meta.member)
      if(!f)throw Error('缺少 '+meta.member+'。请直接选择 test-MS-models 文件夹。')
      if(f.size>90*1024*1024)throw Error('文件大小与标定不符。')
      const buf=await f.arrayBuffer()
      if(await sha(buf)!==(meta.sha256||meta.hash))throw Error(meta.member+' 与标定文件不符。')
      cache.set(meta.member,buf)
    }
  }
  return {folder:true,hasGear:k=>!!dataset.craft[k].latest.equipment,
    readShield:cache.has(selected.member)?async()=>cache.get(selected.member).slice(0):null,
    async read(k,gear=false){
    const c=dataset.craft[k]
    return cache.get((gear?c.latest.equipment:c).member).slice(0)
  }}
}

// Only the byte-verified body, hand equipment and shield GLBs are read. The original animation
// clips, separate skeletons and other archive entries are never requested.
export async function archive(file,dataset) {
  if(file.size>90*1024*1024)throw Error("文件与标定包不符，请选原 ZIP 或其中一个 GLB。")
  const buf=await file.arrayBuffer()
  const hash=await sha(buf)
  if(dataset.mounted && hash===dataset.mounted) return {single:"zeong",mounted:true, async read(){return buf.slice(0)}}
  const single=Object.keys(dataset.craft).find(k=>dataset.craft[k].hash===hash)
  if(single) return {single, async read(){return buf.slice(0)}}
  if(!(dataset.archives||[dataset.hash]).includes(hash))throw Error("文件校验不匹配，请选择标定使用的 test-MS-models.zip 或其中的 GLB。")
  const view=new DataView(buf), u16=i=>view.getUint16(i,true), u32=i=>view.getUint32(i,true)
  let end=buf.byteLength-22
  while(end>0&&u32(end)!==0x06054b50)end--
  const entries=new Map()
  let cursor=u32(end+16)
  for(let i=0;i<u16(end+10);i++){
    if(u32(cursor)!==0x02014b50) throw Error("模型包的索引不完整。")
    const name=new TextDecoder().decode(new Uint8Array(buf,cursor+46,u16(cursor+28)))
    const header=u32(cursor+42), start=header+30+u16(header+26)+u16(header+28)
    entries.set(name,{start,size:u32(cursor+20),method:u16(cursor+10)})
    cursor+=46+u16(cursor+28)+u16(cursor+30)+u16(cursor+32)
  }
  const shield=dataset.craft.rx78.latest.shieldRig
  if(!entries.has(shield.member)&&entries.has('equipment/RX-78-2.glb')){
    entries.set(shield.member,entries.get('equipment/RX-78-2.glb'))
  }
  const extract=async meta=>{
    const item=entries.get(meta.member)
    if(!item)throw Error("包中没有对应的装备文件。")
    const bytes=buf.slice(item.start,item.start+item.size)
    const payload=item.method===0?bytes:await inflate(bytes,'deflate-raw')
    if(await sha(payload)!==(meta.sha256||meta.hash))throw Error("所选网格的校验值有变化。")
    return payload
  }
  return {
    hasGear:k=>entries.has(dataset.craft[k].latest.equipment?.member),
    readShield:entries.has(shield.member)?()=>extract(shield):null,
    read(k,gear=false){
      const vehicle=dataset.craft[k]
      return extract(gear?vehicle.latest.equipment:vehicle)
    }
  }
}

function linkName(k,part){
  const [j,s]=part.split('_')
  return ({shoulder:k==='oggo'?'drum':'upper',elbow:'fore',wrist:'fore',hip:'thigh',knee:'shin',ankle:'foot',spread:'upper'})[j]+'_'+s
}

// Split only the selected rigid shaft. Keep the socket skinned to the
// backpack and keep the original indices for every other experiment.
function splitRack(group,mesh,rig){
  const meta=rig.rack,g=mesh.geometry,full=g.index,ids=new Set(meta.indices)
  if(g.getAttribute('position').count!==meta.count)throw Error('刀架顶点编号有变化')
  const stay=[],move=[]
  for(let i=0;i<full.count;i+=3){
    const face=[full.getX(i),full.getX(i+1),full.getX(i+2)]
    if(face.every(k=>ids.has(k)))move.push(...face)
    else if(face.some(k=>ids.has(k)))throw Error('刀架与刀柄尚未分离')
    else stay.push(...face)
  }
  if(move.length!==meta.faces*3)throw Error('左刀柄面数与测量不符')
  const shaft=g.clone()
  // All selected vertices are bound rigidly to one bone. Transform the
  // original normals and UVs along with the calibrated rest position.
  const bone=g.getAttribute('skinIndex').getX(meta.indices[0])
  for(const k of ids)if(g.getAttribute('skinIndex').getX(k)!==bone||g.getAttribute('skinWeight').getX(k)<.99999)
    throw Error('刀柄绑定不是刚体')
  const frame=mul(mesh.matrixWorld,mesh.bindMatrixInverse,mesh.skeleton.bones[bone].matrixWorld,
    mesh.skeleton.boneInverses[bone],mesh.bindMatrix)
  shaft.applyMatrix4(frame)
  shaft.setIndex(move)
  const handle=new T.Mesh(shaft,mesh.material)
  handle.matrixAutoUpdate=false
  handle.frustumCulled=false
  handle.visible=false
  group.add(handle)
  const inverse=dockTransform(rig.rest).invert()
  const base=group.matrix.clone().invert()
  const seat=new T.Uint32BufferAttribute(stay,1)
  let held=false
  return {
    set(pose,active,grasped){
      held=active&&grasped
      handle.visible=active
      g.setIndex(active?seat:full)
      if(active){
        handle.matrix.copy(base)
        if(held)handle.matrix.multiply(pose.get('palm_l')).multiply(inverse)
        handle.matrixWorldNeedsUpdate=true
      }
    },
    check(pose,fromWorld){
      const delta=held?mul(pose.get('palm_l'),inverse):new T.Matrix4()
      let peak=0
      for(const [id,x,y,z] of meta.samples){
        const v=handle.getVertexPosition(id,new T.Vector3()).applyMatrix4(handle.matrixWorld).applyMatrix4(fromWorld)
        peak=Math.max(peak,v.distanceTo(V([x,y,z]).applyMatrix4(delta)))
      }
      return [meta.samples.length,peak]
    }
  }
}

export async function bind(k,data,source){
  const payload=await source.read(k)
  const asset=await new GLTFLoader().parseAsync(payload,'')
  const group=new T.Group()
  const s=data.scale,[x,y,z]=data.origin
  group.matrixAutoUpdate=false
  group.matrix.set(0,0,s,-z*s, s,0,0,-x*s, 0,s,0,-y*s, 0,0,0,1)
  group.add(asset.scene)
  group.updateMatrixWorld(true)
  const byId=new Map()
  group.traverse(obj=>{
    const m=/^Bone_(\d+)$/.exec(obj.name)
    if(m)byId.set(Number(m[1]),obj)
    if(obj.isMesh){
      obj.frustumCulled=false
      if('metalness' in obj.material)obj.material.metalness=.12
    }
  })
  const zero=transforms(data,data.pose.map(()=>0))
  const reference=source.mounted?transforms(data,data.pose):zero
  const binds=[]
  const modules={}
  for(const [s,unit] of Object.entries(data.mounts)) {
    modules[s]=[]
    group.traverse(obj=>{
      if(!obj.isSkinnedMesh)return
      const id=obj.skeleton.bones.indexOf(byId.get(unit.bone))
      const a=obj.geometry.getAttribute('skinIndex')
      if(id>=0 && a.getX(0)===id)modules[s].push(obj)
    })
    if(modules[s].length!==2)throw Error("手部与前臂网格编号有变化。")
  }
  for(const [part,bone] of Object.entries(data.pivots)) {
    const link=linkName(k,part)
    const node=byId.get(bone)
    if(!node)throw Error("未找到模型关节 "+bone)
    const side=Object.keys(data.mounts).find(s=>data.mounts[s].bone===bone)
    const correction=side&&!source.mounted?dockTransform(data.mounts[side]):new T.Matrix4()
    const rest=mul(reference.get(link).clone().invert(),correction,node.matrixWorld)
    binds.push({node,link,rest,side})
  }
  // A shoulder shell is a sibling of its arm, not part of the hull.
  // The older pre-mounted copy also has these siblings in their rest frame.
  for(const {bone,link,parent} of Object.values(data.armour||{})){
    const node=byId.get(bone)
    if(!node||node.parent!==byId.get(parent))throw Error("肩甲与肩关节分支不匹配")
    binds.push({node,link,cap:'shoulder_fore_'+link.at(-1),rest:mul(zero.get(link).clone().invert(),node.matrixWorld)})
  }
  for(const reg of data.latest.marks.filter(t=>t.rear||(data.cant&&t.name.startsWith('main_')))){
    const node=byId.get(reg.bone)
    binds.push({node,swivel:reg,rest:node.matrixWorld.clone(),pivot:reg.pivot_m})
  }
  const eq=data.latest.equipment
  const rig=data.latest.drawRig
  let rackHandle,drawing=false
  if(rig){
    const node=byId.get(rig.rack.wrist)
    if(node?.parent!==byId.get(rig.rack.forearm)||byId.get(rig.rack.anchor)?.parent!==node)
      throw Error('左腕与刀柄挂点层级有变化')
    binds.push({node,link:'fore_l',leftWrist:true,rest:mul(zero.get('fore_l').clone().invert(),node.matrixWorld)})
  }
  const parts=new Map()
  let accessory,selected=null,handle,holding=false
  const leftParts=new Map(), left=data.latest.leftHilt
  if(eq){
    const node=byId.get(eq.wrist)
    if(!node||node.parent!==byId.get(eq.elbow)||byId.get(eq.socket)?.parent!==node)throw Error("手腕和挂点层级有变化")
    binds.push({node,link:'fore_r',wrist:true,rest:mul(zero.get('fore_r').clone().invert(),node.matrixWorld)})
    if(source.hasGear?.(k)){
      const equipment=await new GLTFLoader().parseAsync(await source.read(k,true),'')
      accessory=equipment.scene
      accessory.visible=false
      accessory.matrixAutoUpdate=false
      accessory.traverse(o=>{
        if(!o.isMesh)return
        const tag=equipment.parser.associations.get(o)
        parts.set(tag.meshes+'-'+tag.primitives,o)
        o.frustumCulled=false
        if('metalness'in o.material)o.material.metalness=.12
      })
      for(const meta of Object.values(eq.items)){
        if(!accessory.children.some(child=>child.name===meta.root))throw Error('未找到装备组 '+meta.root)
      }
      if(left){
        // Copy only the rigid hilt. The rifle's group keeps its own wrist transform.
        const root=accessory.children.find(o=>o.name===eq.items.hilt.root)
        const ids=[]
        root.traverse(o=>{
          if(!o.isMesh)return
          const tag=equipment.parser.associations.get(o)
          ids.push(tag.meshes+'-'+tag.primitives)
        })
        handle=new T.Group()
        handle.matrixAutoUpdate=false
        handle.visible=false
        handle.add(cloneSkeleton(root))
        handle.traverse(o=>{if(o.isMesh)leftParts.set(ids.shift(),o)})
      }
    }
  }
  const plate=data.latest.shieldRig
  const plateParts=new Map()
  let shield,referencePlate,livePlate
  if(plate&&source.readShield){
    const bytes=await source.readShield()
    if(await sha(bytes)!==plate.sha256)throw Error('盾牌与测绘记录不符。')
    const glb=await new GLTFLoader().parseAsync(bytes,'')
    shield=glb.scene
    shield.matrixAutoUpdate=false
    shield.visible=false
    shield.traverse(o=>{
      if(!o.isMesh)return
      const id=glb.parser.associations.get(o)
      plateParts.set(id.meshes+'-'+id.primitives,o)
      o.frustumCulled=false
      if('metalness'in o.material)o.material.metalness=.12
    })
    const socket=byId.get(plate.socket)
    if(socket?.parent!==byId.get(plate.elbow))throw Error('左前臂挂点层级与测绘记录不符。')
    const a=plate.scale
    const scale=new T.Matrix4().set(0,0,a,0, a,0,0,0, 0,a,0,0, 0,0,0,1)
    referencePlate=mul(translate(plate.mount_to_center_m.map(x=>-x)),scale,translate(plate.origin.map(x=>-x)))
  }
  const gearPose=(pose,item)=>mul(pose.get('fore_r'),dockTransform({rotation:item.axis,translation_m:item.held_m}))
  const leftPose=pose=>mul(pose.get('fore_l'),dockTransform({rotation:left.axis,translation_m:left.held_m}))
  function bindItem(parent,mount,item){
    const u=item.scale
    const scale=new T.Matrix4().set(0,0,u,0, u,0,0,0, 0,u,0,0, 0,0,0,1)
    parent.matrix.copy(mul(group.matrix.clone().invert(),mount,scale,translate(item.origin.map(v=>-v))))
    parent.matrixWorldNeedsUpdate=true
  }
  function depth(node){let n=0;while(node.parent){node=node.parent;n++}return n}
  binds.sort((a,b)=>depth(a.node)-depth(b.node))
  // The matrices here are rest-to-measured transformations, in body
  // coordinates. Rig nodes without a measured pivot inherit their parent.
  const rebind=(pose,cant,hands,pointing,mounts,item,flight,saber=false,grasped=false)=>{
    selected=item
    drawing=!!(saber&&rig&&pose.has('palm_l'))
    holding=saber&&!drawing
    rackHandle?.set(pose,drawing,grasped)
    if(handle){
      handle.visible=holding
      if(holding)bindItem(handle,leftPose(pose),eq.items.hilt)
    }
    livePlate=null
    if(shield){
      shield.visible=!!flight
      if(flight){
        livePlate=new T.Matrix4().compose(new T.Vector3().fromArray(flight),new T.Quaternion().fromArray(flight,3).normalize(),new T.Vector3(1,1,1))
        shield.matrix.copy(mul(group.matrix.clone().invert(),livePlate,referencePlate))
        shield.matrixWorldNeedsUpdate=true
      }
    }
    if(accessory){
      accessory.visible=!!item
      if(item){
        for(const child of accessory.children)child.visible=child.name===item.root
        bindItem(accessory,gearPose(pose,item),item)
      }
    }
    for(const [s,list] of Object.entries(modules))for(const mesh of list)mesh.visible=hands[s].visible
    group.updateWorldMatrix(true,true)
    const intoWorld=group.parent.matrixWorld
    for(const b of binds) {
      let local
      if(b.swivel){
        const axis=pointing?.get(b.swivel.name)
        const turn=axis?new T.Matrix4().makeRotationFromQuaternion(housing(b.swivel,axis)):rot([0,1,0],cant*Math.PI/180)
        local=mul(translate(b.pivot),turn,translate(b.pivot.map(v=>-v)))
      }else local=b.side?hands[b.side].matrix:pose.get(mounts?.[b.cap]||b.link)
      if(b.wrist&&item){
        const turn=item.wrist_rotation
          ? dockTransform({rotation:item.wrist_rotation,translation_m:[0,0,0]})
          : rot([0,0,1],item.wrist_deg*Math.PI/180)
        local=mul(local,translate(eq.wrist_m),turn,translate(eq.wrist_m.map(v=>-v)))
      }
      if(b.leftWrist&&drawing)local=mul(pose.get('palm_l'),translate(rig.rack.wrist_m.map(v=>-v)))
      const transform=mul(b.node.parent.matrixWorld.clone().invert(),intoWorld,local,b.rest)
      b.node.matrixAutoUpdate=false
      b.node.matrix.copy(transform);b.node.updateMatrixWorld(true)
    }
  }
  // Independent check from GLTFLoader's skinned vertex positions, including
  // the parent/world transform. Do not use joint origins as a stand-in for
  // actual mesh features. Vectoring deflects the jet, not the flange plane.
  const surfaces=new Map()
  group.traverse(obj=>{
    if(!obj.isSkinnedMesh)return
    const tag=asset.parser.associations.get(obj)
    surfaces.set(tag.meshes+'-'+tag.primitives,obj)
  })
  // Add the independent asset after collecting body vertex indices.
  if(rig)rackHandle=splitRack(group,surfaces.get(rig.rack.mesh+'-'+rig.rack.primitive),rig)
  if(accessory)group.add(accessory)
  if(handle)group.add(handle)
  if(shield)group.add(shield)
  function check(markers,pose,hands){
    const fromWorld=group.parent.matrixWorld.clone().invert()
    let peak=0,count=0,handPeak=0,handCount=0,shoulderPeak=0,shoulderCount=0,roundness=0
    for(const g of markers){
      const {p,m,holder}=g
      if(!m)continue
      const hand=m.independent&&hands[p.name.at(-1)]
      if(hand&&!hand.visible)continue
      const dir=g.flange
      const center=holder.position.clone().addScaledVector(dir,m.exit_extension_m)
      const weighted=new T.Vector3()
      const ring=[]
      for(const [i,ref] of m.samples.entries()){
        const surface=surfaces.get(ref[0]+'-'+ref[1])
        if(!surface || !surface.visible)throw Error('找不到喷口的外观顶点')
        const vertex=surface.getVertexPosition(ref[2],new T.Vector3()).applyMatrix4(surface.matrixWorld).applyMatrix4(fromWorld)
        const v=vertex.clone().sub(center)
        if(m.sample_weights)weighted.addScaledVector(vertex,m.sample_weights[i])
        if(m.name.startsWith('barrel_'))ring.push(v)
        const residual=m.sample_weights||ring.length?Math.abs(v.dot(dir)):
          m.corners_m?vertex.distanceTo(V(m.corners_m[i]).sub(V(m.center_m)).applyQuaternion(holder.quaternion).add(center)):
          Math.max(Math.abs(v.dot(dir)),Math.abs(v.length()-m.radius_m))
        peak=Math.max(peak,residual)
        if(hand){handPeak=Math.max(handPeak,residual);handCount++}
        count++
      }
      if(ring.length){
        // The MP-02A rings are polygonal and slightly oval. Fit the
        // registered centre again in the observed plane. Report departure
        // from a circle separately from displacement of that centre.
        const ex=ring[0].clone().projectOnPlane(dir).normalize()
        const ey=dir.clone().cross(ex)
        const rows=ring.map(v=>[v.dot(ex),v.dot(ey)])
        const mean=column=>column.reduce((a,b)=>a+b,0)/column.length
        const u=mean(rows.map(a=>a[0])),v=mean(rows.map(a=>a[1]))
        let a=0,b=0,c=0,d=0,e=0
        for(const [x,y]of rows){
          const r2=(x*x+y*y)/2
          a+=(x-u)**2;b+=(x-u)*(y-v);c+=(y-v)**2;d+=(x-u)*r2;e+=(y-v)*r2
        }
        const det=a*c-b*b,dx=(c*d-b*e)/det,dy=(a*e-b*d)/det
        const radii=rows.map(([x,y])=>Math.hypot(x-dx,y-dy)),rad=mean(radii)
        const spread=Math.max(...radii.map(r=>Math.abs(r-rad)))
        peak=Math.max(peak,Math.hypot(dx,dy),Math.abs(rad-m.radius_m),Math.abs(spread-m.radius_residual_m*data.scale))
        roundness=Math.max(roundness,spread)
      }
      if(m.sample_weights){
        shoulderPeak=Math.max(shoulderPeak,weighted.distanceTo(center))
        peak=Math.max(peak,shoulderPeak)
        shoulderCount++
      }
    }
    let gearPeak=0,gearCount=0,gripError=0
    if(selected){
      const mount=gearPose(pose,selected)
      const socket=new T.Vector3().setFromMatrixPosition(byId.get(eq.socket).matrixWorld).applyMatrix4(fromWorld)
      gripError=socket.distanceTo(new T.Vector3().setFromMatrixPosition(mount))
      if(accessory)for(const [i,j,id,x,y,z] of selected.samples){
        const surface=parts.get(i+'-'+j)
        if(!surface||!surface.visible)throw Error('未找到装备上的测量点')
        const vertex=surface.getVertexPosition(id,new T.Vector3()).applyMatrix4(surface.matrixWorld).applyMatrix4(fromWorld)
        gearPeak=Math.max(gearPeak,vertex.distanceTo(new T.Vector3(x,y,z).applyMatrix4(mount)))
        gearCount++
      }
      peak=Math.max(peak,gripError,gearPeak)
      count+=gearCount
    }
    let hiltCount=0,hiltPeak=0,leftGrip=0
    if(drawing){
      const palm=new T.Vector3().setFromMatrixPosition(byId.get(rig.rack.anchor).matrixWorld).applyMatrix4(fromWorld)
      leftGrip=palm.distanceTo(V(rig.rack.hand_m).applyMatrix4(pose.get('palm_l')))
      const measurement=rackHandle.check(pose,fromWorld)
      hiltCount=measurement[0]
      hiltPeak=measurement[1]
      peak=Math.max(peak,hiltPeak,leftGrip)
      count+=hiltCount
    }
    if(holding){
      const mount=leftPose(pose)
      const palm=new T.Vector3().setFromMatrixPosition(byId.get(left.socket).matrixWorld).applyMatrix4(fromWorld)
      leftGrip=palm.distanceTo(new T.Vector3().setFromMatrixPosition(mount))
      if(handle)for(const [i,j,id,x,y,z] of eq.items.hilt.samples){
        const surface=leftParts.get(i+'-'+j)
        if(!surface||!surface.visible)throw Error('未找到左手刀柄的测点')
        const vertex=surface.getVertexPosition(id,new T.Vector3()).applyMatrix4(surface.matrixWorld).applyMatrix4(fromWorld)
        hiltPeak=Math.max(hiltPeak,vertex.distanceTo(new T.Vector3(x,y,z).applyMatrix4(mount)))
        hiltCount++
      }
      peak=Math.max(peak,hiltPeak,leftGrip)
      count+=hiltCount
    }
    let plateCount=0,platePeak=0,socketError=0
    if(livePlate){
      const sensor=new T.Vector3().setFromMatrixPosition(byId.get(plate.socket).matrixWorld).applyMatrix4(fromWorld)
      socketError=sensor.distanceTo(V(plate.socket_m).applyMatrix4(pose.get('fore_l')))
      for(const [i,j,id,x,y,z] of plate.samples){
        const surface=plateParts.get(i+'-'+j)
        if(!surface||!surface.visible)throw Error('未找到盾牌测量点')
        const vertex=surface.getVertexPosition(id,new T.Vector3()).applyMatrix4(surface.matrixWorld).applyMatrix4(fromWorld)
        platePeak=Math.max(platePeak,vertex.distanceTo(new T.Vector3(x,y,z).applyMatrix4(livePlate)))
        plateCount++
      }
      peak=Math.max(peak,socketError,platePeak)
      count+=plateCount
    }
    return {count,peak,handPeak,handCount,shoulderPeak,shoulderCount,roundness,gearCount,gearPeak,gripError,plateCount,platePeak,socketError,hiltCount,hiltPeak,leftGrip}
  }
  return {group,rebind,check,hasGear:!!accessory,hasShield:!!shield}
}
