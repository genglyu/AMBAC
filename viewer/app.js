import { Scene, read } from './scene.js';
import { connectPlanner, spatial, loss, score, comparable } from './mission.js';

const $=id=>document.getElementById(id);
const format=(value,d=2)=>Math.abs(value)<.5*10**(-d)?(0).toFixed(d):value.toFixed(d);
const modeLabels={spatial:'H–12',humanoid:'H–06',platform:'OR–2',wheel:'RW–1'};
const ink=['#ff5b46','#e3e5e6','#6bc5d9','#daa15b'];
let db,scene,current,list,active,playing=false,last=0,u=0,mode='angle',filter='focus',startFrame=0;
function press(id,key,value){
  for(const b of $(id).querySelectorAll('button')){
    b.setAttribute('aria-pressed',String(b.dataset[key]===value));
  }
}
function axis(){
  const c=current;
  if(spatial(c)){
    if(mode==='angle')return [[102,'滚转 X','°/s'],[103,'俯仰 Y'],[104,'偏航 Z']];
    if(mode==='error')return [[0,'目标姿态误差','°']];
    if(mode==='joints')return [[107,'左肘','°'],[110,'右肘'],[113,'左膝'],[116,'右膝']];
    if(mode==='momentum')return [[6,'躯干','kN·m·s'],[-2,'四肢'],[5,'总量']];
  }
  if(mode==='power')return [[3,'关节正功率','kW']];
  if(mode==='momentum')return [[6,c.rig==='humanoid'?'躯干':'本体','kN·m·s'],[-2,c.rig==='wheel'?'转子':c.rig==='platform'?'机械臂':'四肢'],[5,'总量']];
  if(mode==='joints'){
    if(c.rig==='wheel')return [[7,'转子相对角','°']];
    return [[7,c.rig==='platform'?'肩关节':'左肩','°'],[8,c.rig==='platform'?'肘部位移':c.pitch?'左髋俯仰':'双腿外展']];
  }
  return [[0,c.pitch?'俯仰角':'偏航角','°']];
}
const get=(c,t,idx)=>idx===-2?read(c,t,5)-read(c,t,6):read(c,t,idx);
let lines,lo,hi,ticks;
function preparePlot(){
  const c=current, a=axis();lo=0;hi=0;
  lines=a.map(([col,label,unit],i)=>{
    const vals=Array.from({length:c.count+1},(_,j)=>get(c,j/c.count,col));
    lo=Math.min(lo,...vals); hi=Math.max(hi,...vals);
    return {col,label,unit,vals,color:ink[i]};
  });
  if(mode==='angle'&&!spatial(c)&&c.target!==null){lo=Math.min(lo,c.target);hi=Math.max(hi,c.target);}
  if(hi-lo<1e-4){lo=-1;hi=1;}
  if(mode==='momentum'){hi=Math.max(hi,-lo);lo=-hi;}
  const raw=(hi-lo)/4;
  const scale=10**Math.floor(Math.log10(raw));
  const step=[1,2,2.5,5,10].map(i=>i*scale).find(k=>k>=raw*.89)??10*scale;
  lo=Math.floor((lo+1e-8*step)/step)*step;
  hi=Math.ceil((hi-1e-8*step)/step)*step;
  ticks=Math.round((hi-lo)/step);
  $('legend').innerHTML=lines.map(l=>'<span><i style="background:'+l.color+'"></i>'+l.label+'</span>').join('')
    +'<span style="margin-left:auto">'+a[0][2]+'</span>';
}
function plot(){
  if(!lines)return;
  const canvas=$('plot'),rect=canvas.getBoundingClientRect();
  const w=rect.width,h=rect.height,dp=Math.min(2,devicePixelRatio||1);
  if(!w||!h)return;
  if(canvas.width!==Math.round(w*dp)||canvas.height!==Math.round(h*dp)){
    canvas.width=Math.round(w*dp);canvas.height=Math.round(h*dp);
  }
  const ctx=canvas.getContext('2d');ctx.setTransform(dp,0,0,dp,0,0);ctx.clearRect(0,0,w,h);
  const l=43,r=w-7,b=h-24,t=12;
  const px=v=>l+(r-l)*v,py=v=>b-(b-t)*(v-lo)/(hi-lo);
  const c=current, seconds=c.stats.duration_s;
  function rule(x1,y1,x2,y2,color){
    ctx.beginPath();ctx.moveTo(x1,y1);ctx.lineTo(x2,y2);
    ctx.strokeStyle=color;ctx.lineWidth=1;ctx.stroke();
  }
  ctx.font='11px "Liberation Mono",monospace';ctx.fillStyle='#a1a7ac';ctx.textBaseline='middle';
  for(let i=0;i<=4;i++){
    const time=i/4;
    rule(px(time),t,px(time),b,'#292d30');
    ctx.textAlign=i===4?'right':i===0?'left':'center';
    ctx.fillText(i===0?'0':format(seconds*time,seconds<2?2:1)+(i===4?' s':''),px(time),b+15);
  }
  for(let i=0;i<=ticks;i++){
    const val=lo+(hi-lo)*i/ticks;
    rule(l,py(val),r,py(val),Math.abs(val)<1e-5?'#52565b':'#303438');
    ctx.textAlign='right';
    ctx.fillText(Math.abs(val)>=1000?String(+(val/1000).toFixed(2))+'k':String(+val.toFixed(2)),l-7,py(val));
  }
  if(mode==='angle'&&!spatial(c)&&c.target!==null){
    ctx.setLineDash([4,4]);rule(l,py(c.target),r,py(c.target),'#85898e');ctx.setLineDash([]);
  }
  if(c.switchAt){
    ctx.setLineDash([4,4]);rule(px(c.switchAt),t,px(c.switchAt),b,'#efb366');ctx.setLineDash([]);
  }
  rule(px(u),t-4,px(u),b+2,'#93979a');
  for(const line of lines){
    function stroke(){
      ctx.beginPath();ctx.strokeStyle=line.color;ctx.lineWidth=1.9;
      line.vals.forEach((v,i)=>{const x=px(i/c.count); if(i)ctx.lineTo(x,py(v));else ctx.moveTo(x,py(v));});
      ctx.stroke();
    }
    ctx.globalAlpha=.43;stroke();ctx.globalAlpha=1;
    ctx.save();ctx.beginPath();ctx.rect(l-2,0,px(u)-l+2,h);ctx.clip();stroke();ctx.restore();
    ctx.beginPath();ctx.arc(px(u),py(get(c,u,line.col)),3.4,0,2*Math.PI);ctx.fillStyle=line.color;
    ctx.fill();ctx.strokeStyle='#121416';ctx.lineWidth=1.5;ctx.stroke();
  }
}
function render(){
  const c=current;
  scene?.draw(u);
  $('changeTarget').hidden=!c.switchAt;
  if(c.switchAt){
    const before=u<c.switchAt,goal=before?c.priorGoal:c.targetEuler;
    $('goal').textContent=goal.map((angle,i)=>['偏','俯','滚'][i]+' '+Number(angle.toFixed(2))+'°').join('  ');
    $('changeTarget').textContent=before?'原目标 · '+format(c.stats.switch_s-u*c.stats.duration_s)+' s 后切换':'新目标 · '+(u<1?'制动与转向':'已停稳');
  }
  $('time').value=String(Math.round(u*10000));$('time').style.setProperty('--progress',(u*100)+'%');
  $('angle').textContent=format(read(c,u,0),Math.abs(read(c,u,0))>=100?1:2);
  $('rate').textContent=format(read(c,u,1),Math.abs(read(c,u,1))>=100?1:2);
  $('fuel').textContent=format(read(c,u,2),3);
  $('clock').textContent=format(u*c.stats.duration_s);
  plot();
}
function play(on){
  $('coast').hidden=true;
  playing=on;
  $('playBtn').setAttribute('aria-label',playing?'暂停':'播放');
  $('playBtn').querySelector('use').setAttribute('href',playing?'#pause':'#play');
  cancelAnimationFrame(startFrame);
  if(on){
    if(u>.999999)u=0;
    last=performance.now();
    startFrame=requestAnimationFrame(animate);
  }
}
function animate(now){
  if(!playing)return;
  u=Math.min(1,u+(now-last)*Number($('speed').value)/(current.stats.duration_s*1000));
  last=now;render();
  if(u===1&&current.waypoint){
    let remaining=current.stats.hold_s;
    $('coast').hidden=false;
    const wait=stamp=>{
      remaining-=Math.max(0,stamp-last)/1000*(+$('speed').value);
      last=stamp;
      $('coast').textContent=(current.needsCorrection?'待修正':'已停稳')+' · 断控漂浮  '+format(Math.max(0,remaining),1)+' s';
      if(remaining>0){startFrame=requestAnimationFrame(wait);return;}
      const next=current.routeNext, speed=$('speed').value;
      play(false);
      if(next){select(next,0);$('speed').value=speed;play(true);}
    };
    wait(now);
  }else if(u===1)play(false);
  else startFrame=requestAnimationFrame(animate);
}
function seek(fraction){
  play(false);u=Math.max(0,Math.min(1,fraction));render();
}
const oldFoot=$('foot').textContent, oldAssumptions=$('assumptions').textContent;
function table(){
  const rows=$('rows'), so=spatial(current);
  rows.replaceChildren();
  $('ranking').hidden=!so;
  $('filter').firstElementChild.textContent=so?'相同条件':'同目标 15°';
  $('columns').innerHTML=(so?['动作方案','目标转角 / °','用时 / s','推进剂 / kg','关节正功 / kJ','断控误差 / °','损失 J']:
    ['动作方案','用时 / s','净转角 / °','回摆 / °','推进剂 / kg','关节正功 / kJ','峰值扭矩 / kN·m']).map(x=>'<th>'+x+'</th>').join('');
  $('foot').textContent=so?'相同条件指起止朝向、初始角速度、复位状态、喷口结构、关节上限及漂浮时长一致。断控误差为关闭电机和喷口后自由漂浮期间的最大姿态误差。选择表格行切换回放。':oldFoot;
  const hardware=current.stats.fixed_axes?'四个腕踝喷口组各有六个固定方向，同组推力的绝对值之和不超过 1 kN。':'四个腕踝喷口组各有六个可选方向，单组上限 1 kN，理想矢量调节。';
  $('assumptions').textContent=so?hardware+'角动量曲线投影到目标相对转轴。三轴角速度以机体系表示，与欧拉角变化率不同。正功不抵扣制动，喷口比冲假设为 220 秒。':oldAssumptions;
  if(so)score(current);
  const visible=list.filter(item=>filter==='all'||(so?comparable(item,current):item.target===15));
  if(so&&filter!=='all')visible.sort((a,b)=>loss(a)-loss(b));
  for(const c of visible){
    const s=c.stats;
    const row=document.createElement('tr');row.dataset.name=c.name;
    row.classList.toggle('selected',c===current);
    const reverse=c.pitch||so?'—':format(s.reverse_travel_deg,2);
    const fields=so?[format(s.target_angle_deg,2),format(s.duration_s,3),format(s.propellant_kg,3),format(s.positive_work_J/1000,2),s.hold_error_deg.toExponential(1),format(loss(c),3)]:[format(s.duration_s,3),format(c.pitch?s.pitch_deg:s.yaw_deg,3)+(c.pitch?' 俯仰':''),reverse,
      format(s.propellant_kg,3),format(s.positive_work_J/1000,2),format(s.peak_torque_Nm/1000,2)];
    row.innerHTML='<td><button></button></td>'+fields.map(text=>'<td>'+text+'</td>').join('');
    row.querySelector('button').textContent=c.title;
    row.addEventListener('click',()=>{select(c.name,0);$('desk').scrollIntoView({behavior:'smooth'});play(true);});
    rows.append(row);
  }
}
function select(name,progress=0){
  play(false);
  const pick=db.cases.find(c=>c.name===name)??db.cases[0];
  const rigChanged=current?.rig!==pick.rig || !list?.includes(pick);
  current=pick;
  const s=current.stats,rig=current.rig;
  if(rigChanged){
    press('rigs','rig',rig);
    list=db.cases.filter(c=>c.rig===rig);
    $('scenario').replaceChildren(...list.map(c=>new Option(c.title,c.name)));
    $('previous').disabled=$('nextBtn').disabled=list.length<2;
  }
  const so=spatial(pick);
  if(rigChanged||(!so&&pick.target!==15)){filter=so||pick.target===15?'focus':'all';press('filter','filter',filter);}
  if(rigChanged){mode='angle';press('metrics','mode',mode);}
  $('metrics').querySelector('[data-mode=error]').hidden=!so;
  $('metrics').querySelector('[data-mode=angle]').textContent=so?'三轴角速':'姿态角';
  $('metrics').querySelector('[data-mode=joints]').textContent=so?'肘膝':'关节角';
  $('axisLegend').hidden=!so;
  $('ring').title=so?'显示机头与机顶方向':'显示初始标记和当前朝向';
  $('legend').classList.toggle('compact',so);
  active=list.indexOf(current);
  $('counter').textContent=String(active+1).padStart(2,'0')+' / '+String(list.length).padStart(2,'0');
  $('scenario').value=pick.name;
  $('unit').textContent=modeLabels[rig];$('note').textContent=pick.note;
  $('unit').nextElementSibling.textContent=String(+format(s.mass_kg/1000,3))+' t';
  $('angleName').textContent=so?'距目标姿态':pick.pitch?'当前俯仰角':'当前偏航角';
  $('summaryAngle').textContent=so?format(s.positive_work_J/1e3,1)+' kJ  /  '+format(s.propellant_kg,3)+' kg':format(pick.pitch?s.pitch_deg:s.yaw_deg,2)+'°  /  '+format(s.propellant_kg,3)+' kg';
  $('length').textContent=format(s.duration_s,3)+' s';
  $('goal').textContent=so?pick.targetEuler.map((angle,i)=>['偏','俯','滚'][i]+' '+Number(angle.toFixed(2))+'°').join('  '):pick.target===null?'自由响应':'目标 '+pick.target+'°';
  $('viewname').textContent=pick.pitch?'侧视':'斜视';
  const checks=[['RK4 步长',format(s.dt_s*1000,4)+' ms'],['末态角速度',s.final_omega_deg_s.toExponential(2)+' °/s'],
    ['关节复位差',s.joint_closure_deg.toExponential(2)+' °'],['最大质心位移',s.max_com_drift_m.toExponential(2)+' m'],
    ['角动量收支误差',s.H_error_Nms.toExponential(2)+' N·m·s'],['采样最小间隙',s.min_clearance_m===null?'—':format(s.min_clearance_m,3)+' m'],
    ['关节转速峰值',format(s.peak_rate_deg_s,2)+' °/s'],['末端加速度峰值',format(s.peak_tip_acc_g,3)+' g'],['正功率峰值',format(s.peak_power_W/1000,2)+' kW']];
  if(so){
    checks[2][0]=s.closed?'关节复位差':'末端关节偏角';
    checks.unshift(['末态姿态误差',s.attitude_error_deg.toExponential(2)+' °'],
      ['断控 '+s.hold_s+' 秒最大误差',s.hold_error_deg.toExponential(2)+' °'],
      ['末态关节转速',s.final_joint_rate_deg_s.toExponential(2)+' °/s']);
    checks.push(['喷口类型',pick.mount==='off'?'关闭':s.fixed_axes?'六向固定':'理想矢量'],['单组最大推力',format(s.peak_jet_N,1)+' N'],['三轴同时转动占比',format(s.simultaneous_xyz_fraction*100,1)+' %'],
      ['累计转角',format(s.integrated_rotation_deg,2)+' °'],['初始偏航 / 俯仰 / 滚转',pick.startEuler.map(x=>Number(x.toFixed(2))+'°').join(' / ')],
      ['初始角速度 X / Y / Z',pick.initialSpin.map(x=>Number(x.toFixed(2))).join(' / ')+' °/s'],['初始总角动量',format(s.initial_H_Nms/1e3,3)+' kN·m·s'],['末态总角动量',s.final_H_Nms.toExponential(2)+' N·m·s'],['单关节扭矩上限',format(s.torque_cap_Nm/1000,1)+' kN·m'],['单关节转速上限',format(s.rate_cap_deg_s,1)+' °/s']);
  }
  $('checks').innerHTML=checks.map(([k,v])=>'<span>'+k+'<samp>'+v+'</samp></span>').join('');
  $('speed').value=so&&s.duration_s>30?'2':s.duration_s<1?'.25':pick.target===180?'.5':'1';
  scene?.setCase(pick);if(pick.pitch)scene?.reset('side');
  u=progress;preparePlot();render();table();
  if(name && location.hash.slice(1)!==name){
    try{history.replaceState(null,'','#'+name);}catch{}
  }
}
function camera(){
  const models = Array.from($('modelMode').querySelectorAll('button'));
  for (const [i, button] of models.entries()) {
    button.onclick = () => {
      for (const b of models) b.setAttribute('aria-pressed', String(b===button));
      scene.look = button.dataset.look;
      scene.draw(u);
    };
    button.onkeydown = (e) => {
      if (!['ArrowLeft','ArrowRight'].includes(e.key)) return;
      e.preventDefault();
      models[1-i].focus();
      models[1-i].click();
    };
  }
  const canvas=$('space');
  let pointer;
  canvas.addEventListener('pointerdown',e=>{
    pointer={x:e.clientX,y:e.clientY,az:scene.az,el:scene.el};
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener('pointermove',e=>{
    if(!pointer)return;
    scene.az=pointer.az-(e.clientX-pointer.x)*.35;
    scene.el=Math.max(-89.9,Math.min(89.9,pointer.el+(e.clientY-pointer.y)*.35));
    $('viewname').textContent='自由';scene.draw(u);
  });
  canvas.addEventListener('lostpointercapture',()=>{pointer=null;});
  canvas.addEventListener('wheel',e=>{
    e.preventDefault();
    scene.zoom=Math.max(.6,Math.min(3,scene.zoom*Math.exp(-e.deltaY*.001)));
    scene.draw(u);
  },{passive:false});
  $('view').onclick=()=>{$('views').hidden=!$('views').hidden;};
  document.addEventListener('pointerdown',e=>{if(!e.target.closest('.camera'))$('views').hidden=true;});
  $('views').onclick=e=>{
    const btn=e.target.closest('button');if(!btn)return;
    scene.reset(btn.dataset.view);$('viewname').textContent=btn.textContent;$('views').hidden=true;
  };
  $('resetCamera').onclick=()=>{scene.reset();$('viewname').textContent='斜视';};
  for(const [key,flag] of [['ring','showRing'],['trailBtn','showTrail']]){
    $(key).onclick=()=>{scene[flag]=!scene[flag];$(key).setAttribute('aria-pressed',String(scene[flag]));scene.draw(u);};
  }
  new ResizeObserver(()=>{
    const rect=$('stage').getBoundingClientRect();scene.resize(rect.width,rect.height);
  }).observe($('stage'));
}
function download(){
  const c=current;
  const rows=['time_s,angle_deg,rate_deg_s,propellant_kg,positive_kW,positive_work_kJ,system_H_kNms,trunk_H_kNms,q1_deg,q2_deg,com_drift_m,tip_g,peak_motor_kNm'];
  if(spatial(c)){
    const joints=['shoulder_pitch_l','shoulder_spread_l','elbow_l','shoulder_pitch_r','shoulder_spread_r','elbow_r','hip_pitch_l','hip_spread_l','knee_l','hip_pitch_r','hip_spread_r','knee_r'];
    rows[0]=rows[0].replace('angle_deg,rate_deg_s','error_deg,speed_deg_s').replace('q1_deg,q2_deg','left_elbow_deg,left_knee_deg')+',qw,qx,qy,qz,wx_deg_s,wy_deg_s,wz_deg_s,'+joints.map(n=>n+'_deg').join(',');
  }
  for(let i=0;i<=c.count;i++){
    const k=i*c.stride;
    rows.push([(i/c.count*c.stats.duration_s).toFixed(6),...c.frames.slice(k,k+12),...(spatial(c)?[...c.frames.slice(k+18,k+22),...c.frames.slice(k+102,k+117)]:[])].join(','));
  }
  const url=URL.createObjectURL(new Blob([rows.join('\n')],{type:'text/csv'}));
  const a=document.createElement('a');a.href=url;a.download='ambac-'+c.name+'.csv';a.click();
  setTimeout(()=>URL.revokeObjectURL(url),5000);
}
function controls(){
  $('time').oninput=e=>seek(+e.target.value/10000);
  $('playBtn').onclick=()=>play(!playing);
  $('rewind').onclick=()=>seek(0);
  $('scenario').onchange=e=>{select(e.target.value);play(true);};
  $('previous').onclick=()=>{select(list[(active+list.length-1)%list.length].name);play(true);};
  $('nextBtn').onclick=()=>{select(list[(active+1)%list.length].name);play(true);};
  $('rigs').onclick=e=>{
    const btn=e.target.closest('button');
    if(!btn||btn.dataset.rig===current.rig)return;
    select(db.cases.find(c=>c.rig===btn.dataset.rig).name);play(true);
  };
  $('metrics').onclick=e=>{
    const btn=e.target.closest('button');if(!btn)return;
    mode=btn.dataset.mode;press('metrics','mode',mode);preparePlot();plot();
  };
  $('filter').onclick=e=>{
    const btn=e.target.closest('button');if(!btn)return;
    filter=btn.dataset.filter;press('filter','filter',filter);table();
  };
  const plotClick=e=>{const box=$('plot').getBoundingClientRect();seek((e.clientX-box.left-43)/(box.width-50));};
  $('plot').onpointerdown=e=>{$('plot').setPointerCapture(e.pointerId);plotClick(e);};
  $('plot').onpointermove=e=>{if($('plot').hasPointerCapture(e.pointerId))plotClick(e);};
  new ResizeObserver(plot).observe($('plot'));
  $('exportData').onclick=download;
  $('full').onclick=async()=>{
    try{
      if(document.fullscreenElement)await document.exitFullscreen();else await $('desk').requestFullscreen();
    }catch{$('full').hidden=true;}
  };
  document.addEventListener('keydown',e=>{
    if(e.code==='Escape')$('views').hidden=true;
    if(e.target.closest('select,input,button,summary'))return;
    if(e.code==='Space'){e.preventDefault();play(!playing);}
    if(['ArrowLeft','ArrowRight'].includes(e.code)){e.preventDefault();seek(u+(e.code==='ArrowRight'?1:-1)/current.count);}
    if(e.code==='Home'){e.preventDefault();seek(0);}
    if(e.code==='End'){e.preventDefault();seek(1);}
  });
}
async function init(){
  const binary=Uint8Array.from(atob($('records').textContent.trim()),c=>c.charCodeAt(0));
  const decompressed=new Blob([binary]).stream().pipeThrough(new DecompressionStream('gzip'));
  db=await new Response(decompressed).json();
  $('records').remove();
  $('engine').textContent='MuJoCo '+db.engine+'  /  RK4';
  try{scene=new Scene($('space'));camera();$('notice').hidden=true;}
  catch(error){
    $('modelMode').hidden=true;
    $('notice').textContent='三维回放需要 WebGL 2，右侧曲线与数据仍可查看。';
    console.error(error);
  }
  const key=location.hash.slice(1);
  select(key,key||db.cases[0].waypoint||db.cases[0].switchAt?0:.34);
  controls();
  connectPlanner({current:()=>current,pause:()=>play(false),refresh:table,
    insert:item=>{
      db.cases.unshift(item);filter='focus';select(item.name,0);play(true);
      $('desk').scrollIntoView({behavior:'smooth'});
    }});
  window.lab={db,select,seek,scene,get current(){return current;},get u(){return u;}};
}
init().catch(err=>{$('notice').hidden=false;$('notice').textContent='读取失败 '+err.message;console.error(err);});
