import * as T from 'three'

// The rectangle is a measurement overlay on the carrier's frontal plane.
// Its depth is deliberately ignored so that the obscured edges remain visible.
export function guardWindow(hull){
  const group=new T.Group()
  for(const [thickness,color,order] of [[.082,0x0b263b,30],[.039,0x64ffdb,31]]){
    const mat=new T.MeshBasicMaterial({color,depthTest:false,depthWrite:false,transparent:true})
    for(const sign of [-1,1]){
      for(const [y,z,w,h] of [[0,sign*2.25,2.7+thickness,thickness],[sign*1.35,0,thickness,4.5]]){
        const line=new T.Mesh(new T.BoxGeometry(.01,w,h),mat)
        line.position.set(1.18,y,2.5+z)
        line.renderOrder=order
        group.add(line)
      }
    }
  }
  group.visible=false
  hull.add(group)
  return group
}

// Only the carrier side of the lock follows fore_l. The independent box
// shares the detailed skin's measured centre and recorded orientation.
export function testPlate(hull){
  const group=new T.Group(), mount=new T.Group()
  hull.add(group,mount)
  const material=new T.MeshStandardMaterial({color:0x6dd3cc,roughness:.6,transparent:true,depthWrite:false})
  const proxy=new T.Mesh(new T.BoxGeometry(),material)
  proxy.add(new T.LineSegments(new T.EdgesGeometry(proxy.geometry),new T.LineBasicMaterial({color:0xafefe5})))
  group.add(proxy)
  const pad=new T.Mesh(new T.CylinderGeometry(1,1,1,32),material)
  const padOutline=new T.LineSegments(new T.EdgesGeometry(pad.geometry,20),new T.LineBasicMaterial({color:0xfcce61}))
  pad.add(padOutline)
  group.add(pad)
  const block=new T.Mesh(new T.BoxGeometry(),new T.MeshStandardMaterial({color:0x336577}))
  const clamp=new T.Group()
  mount.add(block,clamp)
  function collar(bottom,top,height,y,color){
    const part=new T.Mesh(new T.CylinderGeometry(top,bottom,height,32),new T.MeshStandardMaterial({color,metalness:.4,roughness:.55,flatShading:true}))
    part.position.y=y;clamp.add(part)
    return part
  }
  collar(.5,.45,.32,-.34,0x60738a)
  collar(.41,.41,.68,.16,0x3d4b5d)
  collar(.465,.465,.12,-.095,0x192c40)
  collar(.45,.45,.115,.257,0xe0a535)
  collar(.47,.45,.15,.425,0x697685)
  const bolt=collar(.345,.345,1,.5,0x94a3a9)
  mount.matrixAutoUpdate=false
  return (z,i,pose,rig,style)=>{
    group.visible=mount.visible=!!z?.plate
    if(!group.visible)return null
    const y=z.plate[i],adapter=rig.adapter
    group.position.fromArray(y)
    group.quaternion.fromArray(y,3).normalize()
    proxy.visible=style!=='skin'
    proxy.scale.fromArray(rig.size_m)
    proxy.position.y=0
    pad.visible=proxy.visible&&!!z.summary.impact&&z.free[i]
    if(pad.visible){
      const [x,,height]=rig.mount_to_center_m
      const depth=.30
      proxy.scale.y-=depth;proxy.position.y=depth/2
      pad.scale.set(rig.connector_radius_m,depth,rig.connector_radius_m)
      pad.position.set(-x,(depth-rig.size_m[1])/2,-height)
    }
    material.opacity=style==='overlay'?.18:.72
    block.visible=style!=='skin'
    clamp.visible=style==='skin'
    // Visual pin fills the reserved latch stroke only while locked.
    bolt.visible=!z.free[i]
    bolt.scale.y=rig.gap_m/adapter.size[1]
    bolt.position.y=.5+bolt.scale.y/2
    const joint=pose.get('fore_l')
    mount.matrix.copy(joint).multiply(new T.Matrix4().makeTranslation(...adapter.center)).scale(new T.Vector3(...adapter.size))
    mount.matrixWorldNeedsUpdate=true
    const center=new T.Vector3(...rig.center_m).applyMatrix4(joint)
    const error=center.distanceTo(group.position)
    const turn=group.quaternion.angleTo(new T.Quaternion().setFromRotationMatrix(joint).normalize())
    if(!z.free[i]&&(error>1e-5||turn>1e-5))throw Error('挂盾位姿与左前臂记录不符')
    group.updateWorldMatrix(true,false)
    return {error,turn,free:z.free[i],world:group.getWorldPosition(new T.Vector3()).toArray()}
  }
}
