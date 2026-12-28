import * as T from 'three'
import {makeBlocks,positionBlocks} from './model.js'

// One massless, optically active extension on an existing, massive hilt.
// Thrust indicators use a short segment; exhaust checks use the full cone.
export function dashRig(meta,draw){
  const group=new T.Group(), beam=new T.Group(), body=new T.Group()
  const link=draw?'palm_l':'fore_l'
  const proxy=makeBlocks({boxes:{[link]:meta.boxes}})
  const seat=draw&&makeBlocks({boxes:{hull:draw.stored}})
  if(seat)group.add(seat)
  for(const item of [proxy,seat])if(item)for(const part of item.children[0].children)part.material.color.set('#d9729a')
  group.add(body,proxy)
  body.matrixAutoUpdate=false
  body.add(beam)
  const {length_m:length,radius_m:radius,start_m:start}=meta.beam
  beam.position.fromArray(draw?meta.hand_m:meta.held_m).x+=start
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
  return {group,update(pose,skin,boxes,lit,markers,grasped){
    body.matrix.copy(pose.get(link))
    body.matrixWorldNeedsUpdate=true
    proxy.visible=(boxes||!skin)&&(!draw||grasped)
    if(seat)seat.visible=(boxes||!skin)&&!grasped
    if(proxy.visible)positionBlocks(proxy,pose,skin,{})
    beam.visible=lit
    let count=0
    for(const g of markers){
      if(!['main','sole'].includes(g.p.group))continue
      const jet=jets.get(g.p.name)||plume(g)
      jet.visible=g.force>.001
      if(!jet.visible)continue
      jet.scale.y=Math.sqrt(Math.min(1,g.force*1000/g.p.limit))
      count++
      const axis=g.axis.clone().negate()
      jet.position.copy(g.holder.position).addScaledVector(g.axis,g.m?.exit_extension_m||0)
      jet.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),axis)
    }
    return count
  }}
}

// The choices are separate integrations with their own RCS and ignition schedules.
export function turnMenu(data,active,selected,change){
  const extra=data.catalog.filter(c=>c.name===active)
  if(!extra.length)return
  const menu=document.getElementById('dash-turn')
  document.getElementById('dash-turn-label').hidden=false
  const options=[{turn_s:data.baseline[active],id:''},...extra]
  for(const [name,turn_s] of data.unavailable){
    if(name===active)options.push({turn_s,disabled:true})
  }
  menu.replaceChildren()
  for(const item of options.sort((a,b)=>a.turn_s-b.turn_s)){
    const node=document.createElement('option')
    node.disabled=!!item.disabled
    node.value=item.turn_s.toFixed(2)
    node.dataset.ref=item.id||''
    node.textContent=node.value+' s'+(item.disabled?' · 推力不足':!item.id?' · 基准':'')
    node.selected=!item.disabled&&(selected||'')===item.id
    menu.appendChild(node)
  }
  menu.onchange=()=>{
    const choice=menu.selectedOptions[0]
    if(!choice||choice.disabled)return
    document.getElementById('dash-tune').checked=false
    change(choice.dataset.ref)
  }
}

function optionsAt(data,plane,timings,tune){
  const rows=data.rows.filter(d=>d.distance_m===plane&&(tune||!timings[d.name]))
    .map(d=>({...d,turn_s:data.baseline[d.name],id:''}))
  for(const {name,turn_s,rows:series,id} of data.catalog){
    if(tune||timings[name]===id)rows.push({...series.find(r=>r.distance_m===plane),turn_s,id,name})
  }
  return rows
}

// Normalize after enforcing hard requirements. For each action show only
// the best feasible timing; keep the active playback until the user chooses.
export function rankDashes(data,labels,active,timings,play){
  const el=id=>document.getElementById(id)
  const knobs=Array.from(el('dash-weights').querySelectorAll('input'))
  const distance=el('dash-distance'),remove=el('dash-must-throw'),limit=el('dash-cross'),tune=el('dash-tune')
  const ready=el('dash-ready')
  ready.parentElement.hidden=!data.draw
  const hint=el('dash-hint'),scores=el('dash-scores'),recommend=el('dash-recommend'),eligible=el('dash-eligible')
  const fixed=(x,n=2)=>Number(x).toFixed(n)
  const [t,m,w]=data.scales
  for(const field of [tune,remove])field.parentElement.hidden=!!data.draw
  hint.textContent='只计首次通过目标面前的消耗。偏移取通过时离航线的距离。各项减去可行候选的最小值，分别除以 '+t+' 秒、'+m+' kg、'+w+' kJ，再取加权平均。得分越低越好。选择一行回放通过时的状态，机体仍在运动。'
  function update(){
    const weight=knobs.map(node=>Number(node.value))
    const total=weight.reduce((a,b)=>a+b)
    for(const node of knobs)node.parentNode.querySelector('output').value=node.value
    const adjust=!data.draw&&tune.checked
    const options=optionsAt(data,Number(distance.value),timings,adjust)
    const candidates=options.filter(d=>(!remove.checked||d.name!=='keep')&&(!limit.value||d.cross_m<=Number(limit.value))&&
        (!data.draw||!ready.checked||d.time_s>=data.settled[d.name]))
      .map(d=>({...d,cost:[d.time_s,d.fuel_kg,d.work_kJ]}))
    scores.replaceChildren()
    eligible.textContent=candidates.length+' / '+options.length+' 条轨迹符合要求。'+(data.draw?'同一起姿从背包取刀。余量为过线时刻减刀臂配平时刻，负值说明过线时尚未配平。':adjust?'每种动作只列得分最低的已验证时长。':'按各动作当前的回转时长比较。')
    if(data.draw&&options.some(d=>d.time_s<data.settled[d.name]))
      eligible.textContent+='边抽边冲通过 30 米时，刀臂还在前摆，光束尚未点亮。'
    if(!total||!candidates.length){
      recommend.textContent=!total?'请设置至少一个非零权重':'没有符合要求的轨迹'
      recommend.dataset.ref=''
      return
    }
    const low=data.scales.map((_,j)=>Math.min(...candidates.map(d=>d.cost[j])))
    for(const row of candidates)row.loss=row.cost.reduce((sum,v,j)=>sum+weight[j]*(v-low[j])/data.scales[j],0)/total
    candidates.sort((a,b)=>a.loss-b.loss)
    const best=candidates[0]
    recommend.textContent=distance.value+' 米 · '+labels[best.name]+(data.draw?' · 配平余量 '+fixed(best.time_s-data.settled[best.name],3):' · 回转 '+fixed(best.turn_s))+' s'
    recommend.dataset.ref=best.name
    function add(row,values){
      for(const word of values){
        const c=document.createElement('span');c.textContent=word;row.appendChild(c)
      }
      scores.appendChild(row)
    }
    add(document.createElement('div'),['动作',data.draw?'余量 s':'回转 s','用时 s','kg','kJ','偏移 m','得分'])
    const seen=new Set()
    for(const c of candidates){
      if(seen.has(c.name))continue
      seen.add(c.name)
      const node=document.createElement('button')
      node.type='button';node.dataset.name=c.name;node.dataset.turn=fixed(c.turn_s)
      node.setAttribute('aria-pressed',c.name===active&&(timings[active]||'')===c.id)
      node.onclick=()=>play(c.name,c.id,c.time_s)
      add(node,[labels[c.name],data.draw?fixed(c.time_s-data.settled[c.name],3):fixed(c.turn_s),fixed(c.time_s,3),fixed(c.fuel_kg,1),fixed(c.work_kJ,1),fixed(c.cross_m,3),fixed(c.loss,3)])
    }
  }
  for(const n of [...knobs,distance,remove,limit,tune,ready])n.oninput=update
  el('dash-equal').onclick=()=>{for(const n of knobs)n.value=1;update()}
  update()
}
