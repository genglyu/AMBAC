import * as T from 'three'
import {makeBlocks,positionBlocks} from './model.js'

// One massless, optically active extension on an existing, massive hilt.
// Thrust indicators use a short segment; exhaust checks use the full cone.
export function dashRig(meta){
  const group=new T.Group(), beam=new T.Group(), body=new T.Group()
  const proxy=makeBlocks({boxes:{fore_l:meta.boxes}})
  for(const part of proxy.children[0].children)part.material.color.set('#d9729a')
  group.add(body,proxy)
  body.matrixAutoUpdate=false
  body.add(beam)
  const {length_m:length,radius_m:radius,start_m:start}=meta.beam
  beam.position.fromArray(meta.held_m).x+=start
  beam.rotation.z=-Math.PI*.5
  for(const [k,color,opacity] of [[1,0xffeffa,1],[1.46,0xff4887,.57],[2.25,0xff2677,.18],[3.1,0xff337e,.08]]){
    const mat=new T.MeshBasicMaterial({color,transparent:opacity<1,opacity,depthWrite:opacity===1})
    const shaft=new T.Mesh(new T.CylinderGeometry(radius*.68*k,radius*k,length,20),mat)
    shaft.position.y=length/2
    beam.add(shaft)
    const tip=new T.Mesh(new T.SphereGeometry(radius*.68*k,16,10),mat)
    tip.position.y=length
    beam.add(tip)
  }
  const jets=new Map()
  function plume(g){
    const main=g.p.group==='main', jet=new T.Group()
    const height=main?6.2:3.1
    for(const [frac,color,opacity] of [[1,0x3894ff,.22],[.76,0x39deff,.48],[.46,0xcbfcff,.99]]){
      const mat=new T.MeshBasicMaterial({color,transparent:true,opacity,depthWrite:false,blending:T.AdditiveBlending})
      const w=height*frac
      const cone=new T.Mesh(new T.CylinderGeometry(.01,g.r*frac,w,32,1,true),mat)
      cone.position.y=w/2
      jet.add(cone)
    }
    jets.set(g.p.name,jet);group.add(jet)
    return jet
  }
  return {group,update(pose,skin,boxes,lit,markers){
    body.matrix.copy(pose.get('fore_l'))
    body.matrixWorldNeedsUpdate=true
    proxy.visible=boxes||!skin
    if(proxy.visible)positionBlocks(proxy,pose,skin,{})
    beam.visible=lit
    let count=0
    for(const g of markers){
      if(!['main','sole'].includes(g.p.group))continue
      const jet=jets.get(g.p.name)||plume(g)
      jet.visible=g.force>.001
      if(!jet.visible)continue
      count++
      const axis=g.axis.clone().negate()
      jet.position.copy(g.holder.position).addScaledVector(g.axis,g.m?.exit_extension_m||0)
      jet.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),axis)
    }
    return count
  }}
}

// Compare only accepted integrations at the same forward plane. A changing
// weight never alters a stored trajectory, nor does it silently switch views.
export function rankDashes(data,labels,active,play){
  const el=id=>document.getElementById(id)
  const knobs=Array.from(el('dash-weights').querySelectorAll('input'))
  const distance=el('dash-distance'),remove=el('dash-must-throw')
  const hint=el('dash-hint'),scores=el('dash-scores'),recommend=el('dash-recommend')
  const fixed=(x,n=2)=>Number(x).toFixed(n)
  const [t,m,w]=data.scales
  hint.textContent='只计首次通过目标面前的消耗。各项减去当前候选中的最小值，分别除以 '+t+' 秒、'+m+' kg、'+w+' kJ，再取加权平均。得分越低越好。选一行查看通过时的状态，机体仍在运动。'
  function update(){
    const weight=knobs.map(node=>Number(node.value))
    const total=weight.reduce((a,b)=>a+b)
    for(const node of knobs)node.parentNode.querySelector('output').value=node.value
    const candidates=data.rows.filter(d=>d.distance_m===Number(distance.value)&&(!remove.checked||d.name!=='keep'))
      .map(d=>({...d,cost:[d.time_s,d.fuel_kg,d.work_kJ]}))
    scores.replaceChildren()
    if(!total){
      recommend.textContent='请设置至少一个非零权重'
      recommend.dataset.ref=''
      return
    }
    const low=data.scales.map((_,j)=>Math.min(...candidates.map(d=>d.cost[j])))
    for(const row of candidates)row.loss=row.cost.reduce((sum,v,j)=>sum+weight[j]*(v-low[j])/data.scales[j],0)/total
    candidates.sort((a,b)=>a.loss-b.loss)
    recommend.textContent=distance.value+' 米 · '+labels[candidates[0].name]+' 得分最低'
    recommend.dataset.ref=candidates[0].name
    function add(row,values){
      for(const word of values){
        const c=document.createElement('span');c.textContent=word;row.appendChild(c)
      }
      scores.appendChild(row)
    }
    add(document.createElement('div'),['动作','秒','kg','kJ','偏移 m','得分'])
    for(const c of candidates){
      const node=document.createElement('button')
      node.type='button';node.dataset.name=c.name
      node.setAttribute('aria-pressed',c.name===active)
      node.onclick=()=>play(c.name,c.time_s)
      add(node,[labels[c.name],fixed(c.time_s,3),fixed(c.fuel_kg,1),fixed(c.work_kJ,1),fixed(c.cross_m),fixed(c.loss,3)])
    }
  }
  for(const n of [...knobs,distance,remove])n.oninput=update
  el('dash-equal').onclick=()=>{for(const n of knobs)n.value=1;update()}
  update()
}
