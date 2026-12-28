import * as T from 'three'
import {makeBlocks,positionBlocks} from './model.js'

const v=row=>new T.Vector3(...row)
const colors=['#f5f7ff','#62dfc7','#ffcc77']
export const gearName=(k,id)=>({
  rifle:k==='rx78'?'光束步枪':'扎古机枪',launcher:'火箭筒',hilt:'军刀柄',chain:'链锤测绘',axe:'热能斧'
})[id]

// All three tracks share one inertial frame. In particular the opaque
// points are COMs. The tips of the cables are different material points.
export function makeTracks(z){
  const group=new T.Group()
  const live=[]
  const bounds=new T.Box3()
  for(const [j,rows] of z.tracks.entries()){
    const color=colors[j]
    const points=rows.map(v)
    for(const p of points)bounds.expandByPoint(p)
    const full=new T.Line(new T.BufferGeometry().setFromPoints(points),
      new T.LineDashedMaterial({color,transparent:true,opacity:.32,dashSize:.49,gapSize:.44,depthWrite:false}))
    full.computeLineDistances()
    const flown=new T.Line(full.geometry.clone(),new T.LineBasicMaterial({color,transparent:true,opacity:.94}))
    const dot=new T.Mesh(new T.SphereGeometry(.31,12,8),new T.MeshBasicMaterial({color,depthTest:false,transparent:true,opacity:.95}))
    dot.renderOrder=15
    group.add(full,flown,dot)
    live.push({points,flown,dot})
  }
  const radius=bounds.getSize(new T.Vector3()).length()*.5
  return {group,center:bounds.getCenter(new T.Vector3()).toArray(),radius,
    update:i=>{
      for(const {points,flown,dot}of live){
        flown.geometry.setDrawRange(0,i+1)
        dot.position.copy(points[i])
      }
    }}
}

export function massView(item){
  if(item.rigid){
    const group=makeBlocks({boxes:{fore_r:item.boxes}})
    for(const box of group.children[0].children)box.material.color.set('#d59d54')
    return {group,update:(pose,overlay)=>positionBlocks(group,pose,overlay,{})}
  }
  // A measured span only. There is no rigid link in the dynamics model.
  const group=new T.Group()
  const ends=item.ends_m.map(v)
  const ruler=new T.Line(new T.BufferGeometry().setFromPoints(ends),
    new T.LineDashedMaterial({color:'#ffd48a',dashSize:.64,gapSize:.22}))
  ruler.computeLineDistances()
  group.add(ruler)
  for(const p of ends){
    const mark=new T.Mesh(new T.SphereGeometry(.38,20,12),new T.MeshBasicMaterial({color:'#ffcc77'}))
    mark.position.copy(p)
    group.add(mark)
  }
  group.matrixAutoUpdate=false
  return {group,update:pose=>{group.matrix.copy(pose.get('fore_r'));group.matrixWorldNeedsUpdate=true}}
}
