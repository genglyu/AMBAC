import * as T from 'three'

// Only the carrier side of the lock follows fore_l. The independent box
// shares the detailed skin's measured centre and recorded orientation.
export function testPlate(hull){
  const group=new T.Group(), mount=new T.Group()
  hull.add(group,mount)
  const material=new T.MeshStandardMaterial({color:0x6dd3cc,roughness:.6,transparent:true,depthWrite:false})
  const proxy=new T.Mesh(new T.BoxGeometry(),material)
  proxy.add(new T.LineSegments(new T.EdgesGeometry(proxy.geometry),new T.LineBasicMaterial({color:0xafefe5})))
  group.add(proxy)
  const block=new T.Mesh(new T.BoxGeometry(),new T.MeshStandardMaterial({color:0x336577}))
  const ring=new T.Mesh(new T.CylinderGeometry(.5,.5,1,24),new T.MeshStandardMaterial({color:0x4a5661,metalness:.48}))
  const lip=new T.Mesh(new T.CylinderGeometry(.5,.5,.12,24),new T.MeshStandardMaterial({color:0xdbaa59}))
  lip.position.y=.33
  mount.add(block,ring,lip)
  mount.matrixAutoUpdate=false
  return (z,i,pose,rig,style)=>{
    group.visible=mount.visible=!!z?.plate
    if(!group.visible)return null
    const y=z.plate[i],adapter=rig.adapter
    group.position.fromArray(y)
    group.quaternion.fromArray(y,3).normalize()
    proxy.visible=style!=='skin'
    proxy.scale.fromArray(rig.size_m)
    material.opacity=style==='overlay'?.18:.72
    block.visible=style!=='skin'
    ring.visible=lip.visible=style==='skin'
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
