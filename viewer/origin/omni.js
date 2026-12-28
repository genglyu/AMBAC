// Body-frame trim envelopes and measured free flight share a playback record.
const poseNames={mixed:'联合待机',home:'原准备姿势',bend:'仅左肘弯到 64°',clear:'短程让盾',rapid:'快速展开',standby:'宽展待机',side:'侧移准备',sphere:'平移优先',moment:'力矩优先',tuck:'深屈肘膝',full90:'大推力姿势'};
const mountNames={arm:'随上臂转动',off:'停用双肩',collar:'固定肩架',no_left:'左肩失效',no_right:'右肩失效'};
const omniNames={
 omni_curve:'连续换向 · 联合待机',omni_curveflat:'连续换向 · 等时分段',omni_curveside:'连续换向 · 侧移准备',
 omni_curveoff:'曲线 · 联合待机关肩',omni_curvematch:'曲线 · 联合待机同速开肩',omni_rapidoff:'曲线 · 快速展开关肩',omni_rapidmatch:'曲线 · 快速展开同速开肩',
 omni_reverse:'掉头 180° · 滑行转向',omni_revlater:'掉头 180° · 先刹车',omni_reveco:'掉头 180° · 节省耗剂',omni_revservo:'掉头 180° · 喷口跟踪',
 omni_mixed:'联合待机后右移',omni_ready6:'联合待机 · 同步平移转向',omni_spare6:'联合待机 · 停用双肩',
 omni_binary:'5 ms 脉冲 · 姿势固定',omni_fine:'5 ms 脉冲 · 末段微调',omni_quiet:'5 ms 脉冲 · 分散微调',omni_bitloss:'10 ms 脉冲 · 左肩失效',
 omni_spread:'边展开边左移',omni_sweep:'边展开边右移',omni_rush:'让盾与点火同步',omni_unfold:'快速展开并右移',omni_oblique:'边展开边斜移',omni_port:'先展开再左移',omni_mid:'展开至宽站姿并右移',
 omni_home:'原姿势右移',omni_bend:'只改左肘 · 预置',omni_rapid:'快速展开后右移',omni_clear:'短程让盾后右移',omni_standby:'宽展待机后右移',omni_side:'先展开再右移',omni_sphere:'平移优先姿势',omni_moment:'力矩优先姿势',omni_tuck:'深屈肘膝后右移',omni_full:'大推力姿势 · 预置',
 omni_fixed:'固定肩架 · 快速展开',omni_off:'停用双肩 · 快速展开',omni_warm:'侧移姿势 · 已就绪',omni_normal:'宽展待机 · 已就绪',omni_failover:'宽展待机 · 停用双肩',
 omni_raw:'单开右肩 1 秒',omni_trim:'配平侧推 1 秒',omni_saving:'时间、耗剂与正功折中',omni_diag:'保持指向斜移',omni_turn:'滑行中用 AMBAC 转向',omni_after:'完成平移后再转向',omni_slowturn:'低耗滑行转向',
 omni_nominal:'六自由度跟踪',omni_blind:'左肩失效 · 开环',omni_feedback:'左肩失效 · 重新分配',omni_limited:'快速姿势 · 推力饱和',omni_replan:'快速姿势 · 放慢恢复',omni_late:'延迟 200 ms 后恢复',omni_prior:'侧移姿势 · 优先保姿态'
};
const phaseCN={prepare:'保持指向展开',unfold:'展开中点火',push:'加速',brake:'反向制动',turn:'AMBAC 转向',coast:'惯性滑行',balanced:'配平点火',unbalanced:'单肩点火',guided:'六自由度跟踪',planned:'开环点火'};
function flightPhase(r,u){
 const s=r.stats,st=r.stages.find(x=>u<x.end_s-1e-7);
 if(!st)return s.arrived&&!s.target_velocity?'断控检查':'自由漂移';
 if(s.bit_ms)return s.kind==='binary'?'开关阀跟踪':u>=s.route_s?'末段校准':'微调喷口方向';
 if(s.route_s&&u>=s.route_s+s.prep_s)return s.tracking?'末段收敛':'无反馈滑行';
 if(s.gate_s&&u>=s.prep_s)return '连续换向 '+s.gate_s.filter(t=>t<=u).length+' / '+(s.gate_s.length-1);
 if(s.fault&&u>=s.fault_s)return s.tracking&&u>=s.fault_s+s.detection_s?(s.replan?'放慢恢复':'重新分配'):'左肩失效';
 return st.cycle&&s.cycles>1?'转向回环 '+st.cycle+' / '+s.cycles:phaseCN[st.phase];
}
function omniColumns(){
 return ',vx_m_s,vy_m_s,vz_m_s,mass_kg,'+DB.omni.ports.arm.map(k=>k.name+'_kN').join(',')+
   ',Fx_kN,Fy_kN,Fz_kN,Mx_kNm,My_kNm,Mz_kNm,L_valve_status,R_valve_status'+
   (view.record.stats.kind==='curve'?',ref_x_m,ref_y_m,ref_z_m,ref_vx_m_s,ref_vy_m_s,ref_vz_m_s,ref_qw,ref_qx,ref_qy,ref_qz,ref_wx_rad_s,ref_wy_rad_s,ref_wz_rad_s,ref_error_m,ref_error_deg,arc_m':'');
}
const mapRecord=(p,m)=>DB.omni.maps[p+'_'+m];
function omniInfo(r){
 const s=r.stats,id=view.id,map=mapRecord(s.stance,s.mount),v=s.target_m,
       dist=100*norm(v),cmd=v.map(x=>fmt(100*x,1)).join('，'),motion=s.route_s,
       trim=!!s.target_velocity,turn=!!s.turn_s,active=s.kind==='unfold',bad=!s.arrived;
 const target=s.goal_zyx?'目标 ZYX ('+s.goal_zyx.map(x=>+x.toFixed(2)+'°').join('，')+')。':'';
 let description,tag,foot;
 if(trim){
    description=bad?'右肩向外排气。单开 1 秒虽能向左推，也会向下推，并在质心上方产生滚转力矩。关机后仍会旋转。':'横向合力同为 0.951 kN。让背部与小腿参与，抵消竖向分力和多余力矩。断控后保持匀速。';
    tag=bad?'单肩偏转':'匀速滑行';
    foot={'初始滚转力矩':fmt(s.moment_body_kNm[0],3)+' kN·m','关机角速度':fmt(s.cutoff_rate_deg_s,4)+'°/s','漂移期间最大角差':fmt(s.hold_error_deg,4)+'°'};
 }else if(s.bit_ms){
    tag=bad?'停车未达标':'离线关节修正';
    description=(bad?'每个喷口只能全开或关闭。固定肢体，按累计需求分配脉冲，残留速度使断控误差超标。':'保持各阀脉冲的顺序、时刻与宽度，用小幅关节动作改变推力方向和力臂。')+
      (s.fault?'左肩在第 '+fmt(s.fault_s)+' s 失效。':'')+'单个脉冲 '+fmt(s.bit_ms,0)+' ms。';
    foot={'最大关节改变量':fmt(s.max_delta_deg,2)+'°','途中最大角差':fmt(s.peak_tracking_deg,4)+'°','断控位置误差':fmt(1000*s.hold_position_m,5)+' mm'};
 }else if(s.kind==='curve'){
    tag=bad?'停车未达标':'连续换向';
    description='沿 '+fmt(s.curve_length_m,3)+' m 空间曲线穿过 '+(s.gates.length-2)+' 个中间点，三轴朝向连续改变。'+
      (s.pace_from_off?'打开肩喷，严格沿用停用双肩时的时间表。':!s.curve_optimized?'所有段用时相同。':mountNames[s.mount]+'，按沿途推力和力矩余量调速。')+target;
    foot={'最慢过点速率':fmt(Math.min(...s.gate_v.slice(1,-1))*100)+' cm/s','最大位置偏差':fmt(s.error_mm*1000,2)+' μm','最大姿态偏差':fmt(s.error_deg*1e6,1)+' μ°'};
 }else if(motion){
    description=(s.fault?'在 '+fmt(s.fault_s)+' s 失去左肩。':s.mount==='off'?'双肩均停用。':s.mount.startsWith('no_')?mountNames[s.mount]+'。':'双肩无故障。')+
      (s.tracking?(s.replan?'检测后接续一条较慢的轨迹，按剩余推力重新分配。':bad?'保持原时间表时推力不足，跟踪偏差逐渐累积。':'每 40 ms 根据位置、姿态和速度分配各阀推力，饱和时优先保力矩。'):'继续下发原命令，缺失的推力使位置和姿态一起偏离。')+'质心移动 ('+cmd+') cm。'+target;
    tag=bad?'停车未达标':s.fault?'故障后停稳':'跟踪停稳';
    foot={'最大跟踪误差':fmt(s.error_mm,3)+' mm','断控位置误差':fmt(1000*s.hold_position_m,3)+' mm','断控姿态误差':fmt(s.hold_error_deg,5)+'°'};
 }else{
    const straight=Math.abs(v[1])>norm(v)-1e-7&&Math.abs(r.frames[0][4])>1-1e-7;
    let what=straight?(v[1]<0?'右移':'左移')+fmt(dist,1)+' cm':'质心移动 ('+cmd+') cm';
    if(turn){
      description=what+'。'+target+(s.kind==='after'?'完成制动，再用关节转向。':'滑行时用肢体转向，按新朝向分配制动推力。')+s.cycles+' 圈共 '+fmt(s.turn_s)+' s。';
      if(['omni_reverse','omni_reveco'].includes(id))description+='掉头后，左肩由加速改为制动。';
      tag='平移与转向';
    }else if(active){
      description=what+'。肩、肘、髋、膝同时展开，每 10 ms 重算推力与遮挡。'+(s.shoulder_on_s!==null?'左肩在 '+fmt(s.shoulder_on_s)+' s 开始点火，背部和小腿配平。':'先用右肩加速，等左肩让开后配合制动。');
      tag='边展开边点火';
    }else{
      description=what+'。'+(s.warm?'已摆好姿势，计时从点火开始。':s.prep_s?'四肢先协调展开，保持机体朝向，随后加速并反向制动。':'左臂盾挡住左肩排气，右移能力受限。')+(s.burn.coast_s>.01?'中间滑行 '+fmt(s.burn.coast_s)+' s。':'全程保持指向。');
      tag=s.warm?'姿势已就绪':'含准备时间';
    }
    foot={'末段制动':fmt(s.burn.brake_kN)+' kN · '+fmt(s.burn.brake_s)+' s','全向保底推力':fmt(map.rF)+' kN',
      '断控位置误差':s.hold_position_m<1e-6?'< 0.001 mm':fmt(1000*s.hold_position_m,4)+' mm'};
 }
 setInfo(names[id],description,tag,[
    ['总用时',fmt(s.total_s)+' s',motion?(s.prep_s?'含准备与收敛':'含 3 s 收敛窗口'):'另做 2 s 断控检查'],
    ['等效耗剂',fmt(s.fuel_kg)+' kg','比冲 220 s'],
    ['关节正功',fmt(s.work_kJ,s.bit_ms?3:1)+' kJ',poseNames[s.stance]],
    [trim?'横向速度':motion?'轨迹时长':'峰值速度',motion?fmt(motion)+' s':fmt(100*(trim?s.end_velocity[1]:s.max_speed_m_s))+' cm/s',motion?'控制 25 Hz':'按整机质心计算']
 ],foot,bad);
}
function showProgress(f){
 const box=el('omniProgress');
 if(!box||box.dataset.id!==view.id)return;
 const r=view.record,s=r.stats,dir=unit(s.target_m);
 const path=s.kind==='curve',d=path?100*f[112]:100*dot(dir,sub(f.slice(32,35),s.initial_com));
 const v=100*(path?norm(f.slice(59,62)):dot(dir,f.slice(59,62))),push=path?norm(f.slice(89,92)):dot(dir,f.slice(89,92));
 if(path)paintCurve(f);
 box.querySelector('strong').textContent=fmt(d)+' cm';
 box.querySelector('span').textContent=fmt(v)+' cm/s';
 box.querySelector('b').textContent=fmt(push)+' kN';
 const end=path?100*s.curve_length_m:norm(s.target_m)*100*(s.target_velocity?5:1),progress=clamp(d/end,0,1);
 box.querySelector('i').style.width=pct(progress,2);
 for(const b of el('omniSegments').children)b.setAttribute('aria-pressed',String(f[0]>=+b.dataset.start-1.e-6&&f[0]<+b.dataset.end-1.e-6));
}
function omniTimeline(){
 const r=view.record,s=r.stats,segments=r.stages.map(st=>[st.cycle&&s.cycles>1?'转向回环 '+st.cycle+' / '+s.cycles:phaseCN[st.phase],st.start_s,st.end_s]);
 if(s.kind==='unfold'&&s.shoulder_on_s){
    segments[0]=['左肩避让',0,s.shoulder_on_s];segments.splice(1,0,['左肩参与',s.shoulder_on_s,s.prep_s]);
 }
 if(s.route_s){
    segments.length=0;
    const t=s.prep_s+s.route_s;
    if(s.prep_s)segments.push([phaseCN.prepare,0,s.prep_s]);
    if(s.fault)segments.push(['正常跟踪',s.prep_s,s.fault_s]);
    if(s.gate_s)s.gate_s.slice(1).forEach((b,i)=>segments.push(['点 '+i+' → '+(i+1),s.gate_s[i],b]));
    else segments.push([s.fault?'失去左肩':'联合跟踪',s.fault_s||s.prep_s,t]);
    segments.push([s.kind==='shaped'?'微调收尾':'收敛窗口',t,s.total_s]);
 }
 segments.push(['断控',s.total_s,s.total_s+s.hold_s+.00001]);
 return '<div class="omniProgress" id="omniProgress" data-id="'+view.id+'"><div>'+(s.gate_s?'路程、速率与合力':'沿指定位移方向')+'　<strong></strong>　<span></span>　<b></b></div><div class="travel"><i></i></div></div><div id="omniSegments">'+
    segments.map(([k,a,b])=>btn(k+'<small>'+fmt(a)+' → '+fmt(b)+' s</small>','data-start="'+a+'" data-end="'+b+'" data-at="'+(a+Math.min(.02,(b-a)/3))+'"')).join('')+'</div>';
}
// Both orthographic projections share the scale and the same measured time.
function paintCurve(f){
 const c=el('curvePath');if(!c)return;
 const {stats:s,frames:F}=view.record,[g,w,h]=surface(c);
 if(!w||!h)return;
 const stacked=w<540, W=stacked?w:w/2, H=stacked?h/2:h;
 const center=[],span=[],points=[];
 for(let i=0;i<3;i++){
   const a=F.map(x=>100*x[97+i]),lo=Math.min(...a),hi=Math.max(...a);
   center.push((lo+hi)/2);span.push(hi-lo);
 }
 const scale=Math.min((W-72)/Math.max(span[0],span[1],1),(H-77)/Math.max(span[1],span[2],1));
 const unit=10**Math.floor(Math.log10(40/scale)),step=[1,2,5,10].map(x=>x*unit).find(x=>x*scale>=40)||10*unit;
 const actual=x=>mul(sub(x.slice(32,35),s.initial_com),100);
 const edge=stacked?[[0,H],[W,H]]:[[W,0],[W,H]];
 line(g,...edge,'#36454e');
 for(let a=0;a<2;a++){
   const b=a+1,ox=stacked?0:W*a,oy=stacked?H*a:0, cx=ox+W/2,cy=oy+H/2+7;
   const X=v=>cx+(v-center[a])*scale,Y=v=>cy-(v-center[b])*scale,xy=p=>[X(p[a]),Y(p[b])];
   g.textAlign='left';g.textBaseline='middle';g.fillStyle=pale;g.font='600 12px monospace';
   g.fillText(a?'Y / Z    cm':'X / Y    cm',ox+15,oy+18);
   g.textAlign='right';g.fillStyle=aqua;g.font='12px monospace';
   g.fillText([a,b].map(i=>'XYZ'[i]+' '+fmt(actual(f)[i],1)).join('    '),ox+W-13,oy+18);
   g.font='10px monospace';g.fillStyle=dim;
   for(const i of [a,b]){
     const left=i===a,c0=center[i],limit=(left?W-60:H-70)/scale/2;
     for(let k=Math.ceil((c0-limit)/step);k<=Math.floor((c0+limit)/step);k++){
       const v=k*step,x=X(v),y=Y(v);
       if(left)line(g,[x,oy+31],[x,oy+H-25],k?'#243038':'#455760');
       else line(g,[ox+29,y],[ox+W-20,y],k?'#243038':'#455760');
       g.textAlign=left?'center':'right';g.fillText(String(+v.toPrecision(4)),left?x:ox+23,left?oy+H-11:y);
     }
   }
   const now=xy(actual(f));
   g.beginPath();
   let started=false;
   for(const r of F){
     if(r[0]<s.prep_s-1e-6||r[0]>s.prep_s+s.route_s+1e-6)continue;
     const p=xy(mul(r.slice(97,100),100));
     points.push([p,r[0]]);
     if(!started)g.moveTo(...p);else g.lineTo(...p);started=true;
   }
   g.setLineDash([4,4]);g.lineWidth=1.8;g.strokeStyle=ice;g.stroke();g.setLineDash([]);
   g.beginPath();g.moveTo(...xy(s.gates[0]));
   for(const r of F){if(r[0]>f[0])break;g.lineTo(...xy(actual(r)))}
   g.lineTo(...now);g.lineWidth=2.8;g.strokeStyle=aqua;g.stroke();
   g.textAlign='center';g.font='600 11px monospace';
   s.gates.forEach((p,i)=>{
      const q=xy(p),color=f[0]>=s.gate_s[i]?aqua:ice;
      const closed=i===s.gates.length-1&&norm(sub(q,xy(s.gates[0])))<1.e-5;
      dot2(g,q,closed?12:8.6,'#101b23',1.3,color);
      g.fillStyle=color;g.fillText(closed?'0/'+i:i,...q);
   });
   dot2(g,now,5,gold,2,'#0d151b');
 }
 c.onclick=e=>{
    const r=c.getBoundingClientRect(),v=[e.clientX-r.left,e.clientY-r.top];
    let best=Infinity,t=0;
    for(const [p,time] of points){
       const d=norm(sub(p,v));if(d<best){best=d;t=time}
    }
    seek(t);
 };
}
function pathTable(){
 const rows=DB.omni.stances.map(name=>{
    const choices=DB.omni.curves.filter(x=>x.stance===name);
    const adaptive=m=>choices.find(x=>x.mount===m&&x.schedule==='adaptive');
    const off=adaptive('off'),match=choices.find(x=>x.schedule==='matched');
    return row(null,[poseNames[name],...['arm','no_left','no_right','collar','off'].map(m=>fmt(adaptive(m).total_s)),
       fmt(off.fuel_kg),fmt(match.fuel_kg),pct(1-match.fuel_kg/off.fuel_kg,1)],view.record.stats.stance===name?'chosen':'');
 });
 return matrix(['就绪姿势','双肩 s','左失效 s','右失效 s','固定架 s','停用 s','停用 kg','同速开启 kg','节省'],rows.join(''));
}
function radiusAt(planes,n){
 let r=Infinity;
 for(const a of planes){
    const t=n[0]*a[0]+n[1]*a[1]+n[2]*a[2];
    if(t>1e-9)r=Math.min(r,-a[3]/t);
 }
 return Math.max(0,r);
}
function omniDirection(az,el){
 const a=az*RAD,e=el*RAD;
 return [Math.cos(e)*Math.cos(a),Math.cos(e)*Math.sin(a),Math.sin(e)];
}
const jetHeat=['#381f3f','#70435c','#c66b58','#f1b470','#8fcec0','#36abac','#137097'];
function mapColor(t){
 const u=clamp(t,0,.9999)*(jetHeat.length-1),k=Math.floor(u),mix=u-k;
 return [1,3,5].map(j=>parseInt(jetHeat[k].slice(j,j+2),16)*(1-mix)+parseInt(jetHeat[k+1].slice(j,j+2),16)*mix);
}
const jetMap={az:-90,el:0,cm:20,pose:'rapid',mount:'arm',torque:false,warm:false,background:null,stamp:''};
function paintEnvelope(){
 const {az,el:e,pose,mount,torque}=jetMap;
 const canvas=el('jetField');
 if(!canvas)return;
 const [c,w,h]=surface(canvas);
 if(!w||!h)return;
 const r=mapRecord(pose,mount),planes=torque?r.moment_planes:r.force_planes,
   key=pose+mount+torque,max=torque?19:3.5;
 if(jetMap.stamp!==key){
    const b=jetMap.background=document.createElement('canvas');
    b.width=480;b.height=240;const ctx=b.getContext('2d'),image=ctx.createImageData(b.width,b.height);
    for(let j=0;j<b.height;j++)for(let i=0;i<b.width;i++){
       let n=omniDirection((i+.5)/b.width*360-180,90-180*(j+.5)/b.height);
       let value=radiusAt(planes,n),level=value/max;
       let rgb=mapColor(level);
       const dist=Math.abs(level*10-Math.round(level*10));rgb=rgb.map(a=>a*(1-.21*Math.max(0,1-dist/.023)));
       image.data.set([...rgb,255],(j*b.width+i)*4);
    }
    ctx.putImageData(image,0,0);jetMap.stamp=key;
 }
 let L=38,T=15,W=w-L-13,H=h-T-33;
 c.drawImage(jetMap.background,L,T,W,H);
 const sx=a=>L+W*(a+180)/360,sy=a=>T+H*(90-a)/180;
 c.textBaseline='middle';c.font='11px "Noto Sans CJK SC", sans-serif';c.fillStyle=pale;
 c.textAlign='right';
 for(const y of [-90,-45,0,45,90]){
    line(c,[L,sy(y)],[L+W,sy(y)],y?'#14243660':'#102433ac',1,[3,4]);
    c.fillText(y===90?'上':y===-90?'下':y+'°',L-7,sy(y));
 }
 c.textAlign='center';
 for(const [k,x] of [-180,-90,0,90,180].entries()){
   line(c,[sx(x),T],[sx(x),T+H],'#10243390',1,[3,4]);
   c.fillText(['后','右','前','左','后'][k],sx(x),T+H+16);
 }
 for(const [a,b,active] of [[az,e,true],[az>0?az-180:az+180,-e,false]]){
    const p=[sx(a),sy(b)],edge='#0d131b',fill=active?'#ffffff':'#ffce87';
    dot2(c,p,8,edge,2,fill);dot2(c,p,3.3,fill);
    const v=fmt(radiusAt(planes,omniDirection(a,b)));
    let u=clamp(p[0]+(p[0]>w*.67?-40:40),L+25,L+W-25),y=clamp(p[1],T+11,T+H-11);
    c.fillStyle='#111a24f0';c.fillRect(u-24,y-10,48,20);c.fillStyle=fill;
    c.font='bold 12px monospace';c.fillText(v,u,y+.5);
 }
}
function jetCost(pose,n){
 const r=mapRecord(pose,jetMap.mount);
 const F=radiusAt(r.force_planes,n),B=radiusAt(r.force_planes,mul(n,-1));
 const wait=jetMap.warm||!r.prep?0:r.prep.seconds;
 const time=Math.sqrt(120*jetMap.cm*.01*(1/F+1/B));
 const K=DB.omni.times.find(x=>x.stance===pose&&x.mount===jetMap.mount);
 return {pose,F,B,time,wait,K,r,total:time+wait};
}
const jetSolvers={hold:'定姿平移',coast:'滑行中用肢体转向',after:'先停下再用肢体转向',servo:'喷口同步跟踪 · 25 Hz'};
const goalAxes=['偏航 Z','俯仰 Y','滚转 X'];
function jetPlan(){
 const mode=el('jetControl').value, hold=mode==='hold',servo=mode==='servo';
 const goal=hold?null:goalAxes.map((_,i)=>el('jetGoal'+i).valueAsNumber);
 return {mode:hold?'coast':mode,goal,balanced:!servo&&el('econJet').checked};
}
function updateJetCommand(){
 const {mode,goal,balanced}=jetPlan(),{pose,mount,az,el:e,cm,warm}=jetMap;
 const offset=mul(omniDirection(az,e),cm*.01).map(x=>fmt(x,7)).join(' ');
 el('jetGoalGroup').hidden=!goal;el('econJet').disabled=mode==='servo';
 el('econJet').parentElement.hidden=mode==='servo';
 el('jetHint').textContent=mode==='servo'?'准备好后，固定肢体。用姿控喷口同时跟踪位置与朝向，含 3 秒收敛时间。':
   goal?'按 ZYX 顺序指定目标角，初始朝向为零。大角度允许分圈，转向段关闭喷口。':'按当前方向与距离移动，保持躯干朝向。';
 const valid=!goal||goal.every((x,i)=>Number.isFinite(x)&&el('jetGoal'+i).checkValidity());
 el('cmdJet').textContent=valid?'python -m ambac.omni --pose '+pose+' --mount '+mount+' --offset '+offset+(warm?' --warm':'')+(goal?' --goal '+goal.join(' '):'')+(mode==='servo'?' --servo':mode==='after'?' --after':'')+(balanced?' --weights 1 1 1':'')+' --html':'请填入 −180° 到 180° 的三个目标角。';
 el('copyJet').disabled=!valid;
}
function updateMap(){
 const {az,el:e,pose,mount,cm,torque}=jetMap,n=omniDirection(az,e),s=jetCost(pose,n),m=s.r;
 const only=s.K.only_warm;
 if(only)jetMap.warm=true;
 el('readyJet').checked=jetMap.warm;el('readyJet').disabled=only;
 el('jetCaption').textContent=torque?'纯转向力矩 · kN·m':'定姿平移推力 · kN';
 el('mapMax').textContent=torque?'19+':'3.5+';
 el('jetAz').value=az;el('jetEl').value=e;
 el('jetAxes').textContent='方位 '+fmt(az,0)+'°　仰角 '+fmt(e,0)+'°';
 el('jetPose').value=pose;
 const a=m.angles_deg;
 const result=torque?[['选定转轴',radiusAt(m.moment_planes,n)],['反向转轴',radiusAt(m.moment_planes,mul(n,-1))],['全向保底',m.rM]]:
    [['加速推力',s.F],['反向制动',s.B],['全向保底',m.rF]];
 el('jetValues').innerHTML=result.map(([key,x])=>'<div>'+key+'<b>'+fmt(x)+'<small> '+(torque?'kN·m':'kN')+'</small></b></div>').join('');
 el('jetSide').textContent=torque?'力矩图要求合力为零。三个轴的转动惯量不同，力矩相等时角加速度也会不同。':
   (jetMap.warm?'已就绪，':s.wait?'先摆姿再推，':'从原姿势直接出发，')+'移动 '+cm+' cm 约需 '+fmt(s.total)+' s，其中准备 '+fmt(s.wait)+' s。若方向未知，最慢 '+fmt(s.wait+s.K.worst_k*Math.sqrt(cm*.01))+' s。';
 const pair=(i,j)=>fmt(a[i],0)+'° / '+fmt(a[j],0)+'°';
 el('jetAngles').innerHTML=list({'肩外展 · 左 / 右':pair(1,5),'肘关节':pair(3,7),'髋外展':pair(9,15),'膝关节':pair(11,17),'最少剩余行程':pct(m.reserve),'可用阀数':m.available+' / 26'});
 const cfg=DB.omni.stances.map(p=>jetCost(p,n)).filter(x=>jetMap.warm||!x.K.only_warm);
 const preview=(id,title,cost)=>{
   const ranking=cfg.map(c=>[c.pose,cost(c)]).sort((a,b)=>a[1]-b[1]);
   const [pose,t]=ranking[0],b=el(id);
   b.innerHTML='<span>'+title+'</span><strong>'+poseNames[pose]+'</strong><b>'+fmt(t)+' s</b>';
   b.dataset.value=pose;b.setAttribute('aria-pressed',String(pose===jetMap.pose));
 };
 const k=Math.sqrt(cm*.01);
 preview('bestJet','已知方向 · 最快',x=>x.total);
 preview('unknownJet','方向未知 · 最慢用时',x=>x.wait+x.K.worst_k*k);
 const robust=['arm','no_left','no_right'].includes(mount);
 el('lossJet').hidden=!robust;
 if(robust)preview('lossJet','未知方向及失效侧 · 最慢用时',x=>x.wait+DB.omni.either[x.pose]*k);
 el('jetListHelp').textContent='按定姿平移比较表内候选。点击只改变姿势。'+(robust?'末项按左右肩任一侧失效取较慢值，点火前已知失效侧。切换肩部配置可分别查看。':'');
 updateJetCommand();
 paintEnvelope();
}
function bindJetMap(){
 const map=el('jetField');
 function locate(e){
    const b=map.getBoundingClientRect();
    jetMap.az=Math.round(clamp((e.clientX-b.left-38)/(b.width-51),0,1)*360-180);
    jetMap.el=Math.round(90-clamp((e.clientY-b.top-15)/(b.height-48),0,1)*180);
    updateMap();
 }
 map.onpointerdown=e=>{map.setPointerCapture(e.pointerId);locate(e)};
 map.onpointermove=e=>{if(map.hasPointerCapture(e.pointerId))locate(e)};
 el('jetPose').onchange=e=>{jetMap.pose=e.target.value;updateMap()};
 el('jetMount').onchange=e=>{jetMap.mount=e.target.value;updateMap()};
 el('jetType').onchange=e=>{jetMap.torque=e.target.value==='moment';updateMap()};
 el('jetAz').oninput=e=>{jetMap.az=+e.target.value;updateMap()};
 el('jetEl').oninput=e=>{jetMap.el=+e.target.value;updateMap()};
 el('jetLength').oninput=e=>{jetMap.cm=+e.target.value;el('distanceCm').textContent=jetMap.cm+' cm';updateMap()};
 el('readyJet').onchange=e=>{jetMap.warm=e.target.checked;updateMap()};
 el('econJet').onchange=el('jetControl').onchange=updateJetCommand;
 for(let i=0;i<3;i++)el('jetGoal'+i).oninput=updateJetCommand;
 el('halfJet').onclick=()=>{
    for(let i=0;i<3;i++)el('jetGoal'+i).value=i?0:180;
    updateJetCommand();
 };
 el('jetCardinal').onclick=e=>{
   const b=e.target.closest('[data-axis]');if(!b)return;
   [jetMap.az,jetMap.el]=b.dataset.axis.split(',').map(Number);updateMap();
 };
 for(const id of ['bestJet','unknownJet','lossJet'])el(id).onclick=e=>{jetMap.pose=e.currentTarget.dataset.value;updateMap()};
 el('copyJet').onclick=async()=>{
    try{await navigator.clipboard.writeText(el('cmdJet').textContent);el('jetNote').textContent='已复制本地求解命令。'}
    catch{getSelection().selectAllChildren(el('cmdJet'));el('jetNote').textContent='请用 Ctrl+C 复制选中的命令。'}
 };
 const submit=el('solveJet');
 if(submit)submit.onclick=async()=>{
    const {pose,mount,az,el:e,cm,warm}=jetMap;
    const params={pose,mount,offset:mul(omniDirection(az,e),cm*.01),warm,...jetPlan()};
    if(params.goal&&!goalAxes.every((_,i)=>el('jetGoal'+i).reportValidity()))return;
    const label=jetSolvers[el('jetControl').value];
    const status=el('jetNote');
    submit.disabled=true;status.textContent='正在用 MuJoCo 推进至停车并断控 2 秒…';
    try{
       const res=await fetch('/omni',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(params)});
       const data=await res.json();if(!res.ok||!data.frames)throw Error(data.error||'未返回轨迹。');
       const id='drive_'+(sets.omni.length+1);R[id]=data;sets.omni.unshift(id);names[id]='自定 · '+label+' '+cm+' cm';
       if(submit.isConnected)goto(id);
    }catch(e){status.textContent='未通过验证。'+e.message}finally{submit.disabled=false}
 };
 updateMap();
}
window.addEventListener('resize',()=>{if(el('jetField'))paintEnvelope();if(el('pairChart'))mixedPanel();if(el('curvePath'))paintCurve(view.current)});
function omniMore(){
 const s=view.record.stats,world=unit(s.target_m),basis=quat(view.record.frames[0].slice(4,8)),v=basis.map(x=>dot(x,world)),local=document.documentElement.dataset.planner==='1';
 Object.assign(jetMap,{pose:s.stance,mount:s.mount,warm:s.warm,az:Math.round(DEG*Math.atan2(v[1],v[0])),
   el:Math.round(DEG*Math.asin(clamp(v[2],-1,1))),cm:s.target_velocity?20:clamp(Math.round(100*norm(s.target_m)),1,300),torque:false});
 const choice=(keys,active,labels,id)=>'<select id="'+id+'">'+choose(keys,active,k=>labels[k])+'</select>';
 const method=s.turn_s?s.kind==='after'?'after':'coast':s.route_s&&!s.bit_ms?'servo':'hold';
 const zyx=s.goal_zyx&&s.rotation_deg?s.goal_zyx:[17,-21,33];
 const inputs=goalAxes.map((k,i)=>'<label>'+k+' / °<input id="jetGoal'+i+'" type="number" min="-180" max="180" step="any" value="'+zyx[i]+'" required></label>').join('');
 const maps='<div class="omniFilters"><label>肢体姿势'+choice(DB.omni.stances,s.stance,poseNames,'jetPose')+'</label><label>肩部配置'+choice(DB.omni.mounts,s.mount,mountNames,'jetMount')+'</label>'+
  '<label>查询工况<select id="jetType"><option value="force">定姿平移</option><option value="moment">原地转向</option></select></label></div>'+
  '<div class="omniGrid"><div class="jetChart"><div class="jetLegend"><strong id="jetCaption"></strong><span>0</span><i></i><span id="mapMax"></span></div>'+
  '<canvas id="jetField" role="img" aria-label="机体系下沿各方向的推力或力矩上限，点击或拖动定位"></canvas>'+
  '<div class="jetLegend"><span id="jetAxes"></span><b>● 指定方向</b><em>● 反向</em></div>'+
  '<div id="jetCardinal" class="group">'+['前','右','后','左','上','下'].map((key,i)=>btn(key,'data-axis="'+[[0,0],[-90,0],[180,0],[90,0],[0,90],[0,-90]][i]+'"')).join('')+'</div>'+
  '<div class="omniRanges"><label>方位<input id="jetAz" type="range" min="-180" max="180"></label><label>仰角<input id="jetEl" type="range" min="-90" max="90"></label></div></div>'+
  '<div><div id="jetValues"></div><p id="jetSide"></p><div id="jetAngles"></div>'+
  '<label class="jetL">直线位移 <b id="distanceCm">'+jetMap.cm+' cm</b><input id="jetLength" type="range" min="1" max="300" value="'+jetMap.cm+'"></label>'+
  '<label class="jetReady"><input id="readyJet" type="checkbox">已摆好姿势，免去准备时间</label>'+
  '</div></div><div class="jetChoices">'+['bestJet','unknownJet','lossJet'].map(k=>btn('','id="'+k+'" class="bestJet"')).join('')+'</div>'+
  '<div class="boxgrid"><p id="jetListHelp"></p>'+
  '<p>拖动上图选方向。左右、前后、上下以躯干为准，横轴环绕一周。保底值取整个球面上的最弱方向。图中的姿势选择只改变查询，回放保留原始测量。时间估计先展开再点火，不含同步动作。</p></div>'+
  '<details class="jetMore" '+(local?'open':'')+'><summary>自定位移与三轴朝向</summary><p>此处求解单段直线任务。使用上方的姿势、方位、仰角和距离。改变目标角或代价权重后，实际时间会与定姿估计不同。'+(local?'':'完整工程可在本地运行下方命令，或执行 ./start.sh --lab 打开求解功能。')+'</p>'+
  '<div class="omniFilters">'+ '<label>执行方式'+choice(Object.keys(jetSolvers),method,jetSolvers,'jetControl')+'</label><span id="jetHint"></span></div>'+
  '<div class="jetTargets" id="jetGoalGroup">'+inputs+btn('掉头 180°','id="halfJet"')+'</div>'+
  '<label class="jetReady"><input id="econJet" type="checkbox" '+(s.weights?.fuel?'checked':'')+'>平衡耗剂、正功与时间</label><div id="cmdJet" class="code"></div>'+
  '<div class="quickEdit">'+btn('复制命令','id="copyJet"')+(local?btn('求解并回放','id="solveJet" class="primary"'):'')+'<span id="jetNote" role="status"></span></div></details>';
 const basics=['home','bend','clear','rapid','standby','side','sphere','moment','mixed','tuck','full90'];
 const jumps=['home','bend','clear','rapid','standby','side','sphere','moment','mixed','tuck','full'];
 const poses=matrix(['展开姿势','准备 s','向左 kN','向右 kN','全向 kN','单肩失效 kN','力矩 kN·m','最慢 20 cm / s'],basics.map((p,i)=>{
    const a=mapRecord(p,'arm'),t=DB.omni.times.find(x=>x.stance===p&&x.mount==='arm');
    return row('omni_'+jumps[i],[poseNames[p],t.only_warm?'预置':fmt(t.prep_s),fmt(a.left),fmt(a.right),fmt(a.rF),fmt(t.one_out_kN),fmt(a.rM),fmt(t.worst_20cm_s)]);
 }).join(''));
 const compare=ids=>matrix(['实测回放','用时 s','耗剂 kg','正功 kJ','断控误差 mm','断控角差 °'],ids.map(k=>{
    const id='omni_'+k,a=R[id].stats;
    const small=x=>x<.0001?'＜0.0001':fmt(x,4);
    return row(id,[names[id],fmt(a.total_s),fmt(a.fuel_kg),fmt(a.work_kJ,1),small(a.hold_position_m*1000),small(a.hold_error_deg)],a.arrived?'':'omniMiss');
 }).join(''));
 const pulseTable=matrix(['实测回放','关节变化 °','关节正功 kJ','途中角差 °','断控角差 °','断控位置误差 mm'],['binary','fine','quiet','bitloss'].map(k=>{
   const id='omni_'+k,a=R[id].stats;
   return row(id,[names[id],fmt(a.max_delta_deg,3),fmt(a.work_kJ,3),fmt(a.peak_tracking_deg,5),fmt(a.hold_error_deg,6),fmt(a.hold_position_m*1000,5)],a.arrived?'':'omniMiss');
 }).join(''));
 const content=wrap('01　/　VALVES','动作分段与质心运动',omniTimeline()+
   (s.gate_s?'<canvas id="curvePath" role="img" aria-label="质心航迹在世界 XY 和 YZ 平面的投影，点击曲线定位"></canvas><p>两个投影共用尺度。青色实线表示走过的路程，蓝色虚线表示后续指令，橙点是当前质心。点击曲线回看对应时刻，也可以点上方的分段按钮。</p>':'')+
   '<div class="boxgrid"><p>左肩向机体左侧排气，反力朝右。先让左肘带开盾牌，肩外展和扭转控制喷口轴线。髋和膝调节小腿喷口力臂，让推力通过质心。金色喷流代表肩部，青色箭头代表合力。蓝色速度箭头平移显示，长度仅示方向。</p><p>六路各限 1 kN，共用 4 kN。主推与脚底关闭。5° 排气锥需离壳 10 mm。切换到包络查看计算几何。原姿势下左肘为 38°，左肩受阻。单独把肘弯到 64° 即可疏通随臂喷口。</p></div>'+
   '<div class="group">'+['omni_raw','omni_trim','omni_sweep','omni_feedback','omni_curve'].map(links).join('')+'</div>')+
   wrap('02　/　DIRECTION','从哪个方向加速，怎么刹住',maps)+
   wrap('03　/　COMBINED','要同时转向，能留下多少平移推力',mixedBlock())+
   wrap('04　/　POSTURE','未知方向时，保留反向推力',poses+'<div class="boxgrid"><p>点击姿势回放右移 20 cm。最慢用时按已就绪计算，考虑加速和反推。全向推力要求力矩为零。力矩列给出合力为零时的全向保底，两项不能相加。单肩失效取左右两种故障中较低的保底推力。</p><p>短程突发可选快速展开。预留准备时间时，宽展待机对单侧失效和喷流展宽更稳健。长时间侧移可把两侧肩喷轴调得接近横向。大推力姿势适合主推和脚底协同，单靠姿控喷口时会损失部分方向。</p></div>')+
   wrap('05　/　TRANSITION','边展开边点火，还是先摆好再推',compare(['home','clear','rush','rapid','unfold','saving','fixed','off','side','sweep','port','spread','warm','mid'])+'<p>每次移动 20 cm。展开中点火会持续重算六维推力分配，制动时参考实际质心位置和速度。表内各项均由积分得到。断控误差取关机后两秒的最大值，时间不含这两秒。</p>')+
   wrap('06　/　COAST','把三轴转向安排在滑行段',compare(['diag','oblique','after','turn','slowturn'])+'<p>位移为 (16, −24, 12) cm。前两项保持指向，其余三项均需转到 ZYX (17°, −21°, 33°)。滑行段没有外部推力，肘、膝等关节做闭合回环。制动根据最终朝向分配。折中算例以 10 kg、250 kJ 和 10 s 分别归一化，再等权相加。</p>')+
   wrap('07　/　REVERSAL','向右移动 20 cm，掉头后仍用左肩刹车',compare(['reverse','revlater','reveco','revservo'])+
    '<div class="boxgrid"><p>四次均从快速展开姿势出发，目标偏航 180°。第一项先用左肩及其他喷口向右加速，滑行中完成两个 90° 回环。朝向反过来，左肩同样的指令正好能向左刹车。点击回放的加速和制动段，对比合力方向。</p><p>末项保持肢体姿势，单靠喷口同时跟踪平移和掉头，含 3 秒收敛时间。另测 140 组肢体转向与位移组合，包括 96 组随机起止朝向。52 组用一圈，88 组用两圈，均通过断控检查。</p></div>')+
   wrap('08　/　FAULT','左肩失效后先保姿态，再检查剩余时间',compare(['nominal','blind','feedback','prior','limited','replan','late'])+'<p>从预置姿势出发，同时要求质心移动 (−9, −20, −6) cm 和 ZYX (1.7°, −2.1°, 3.3°) 转向。25 Hz 控制器先满足角力矩，再分配平移推力。标红项目未通过停稳检查。检测延迟默认 40 ms，延迟对照为 200 ms。假定精确测量和理想阀门。</p>')+
   wrap('09　/　PULSES','开关阀的脉冲相同，关节微调能否提高精度',pulseTable+
     '<div class="boxgrid"><p>前三项的 26 路阀门指令逐时隙相同，每次只能全开 5 ms 或关闭。第一项固定关节，第二项从制动前开始调整，第三项从加速段就分散修正。末项改为 10 ms，且左肩失效。</p><p>微调是使用已知点火序列的离线计算。途中角差对比随时间变化的指令，断控角差对比最终目标。停止检查要求位置误差不超过 0.1 mm，残速不超过 0.01 mm/s，角差与角速率不超过 0.001° 和 0.001°/s。</p></div>')+
   wrap('10　/　CURVE','连续换向时，肩喷能省多少推进剂',compare(['curveflat','curve','curveside','curveoff','curvematch','rapidoff','rapidmatch'])+
     '<div class="boxgrid"><p>五段连起来共 1.644 m，途中经过四个点，位置与朝向一同改变。点击表格回放，再看上方的两个轨迹投影。各次均已摆好姿势，时间含末段 3 秒收敛。</p><p>先停用双肩计算时间表。随后打开肩喷，保持每一时刻的位置、速度与朝向指令一致。快速展开省约 53%，联合待机只省约 1.4%，后者更能靠背部和小腿完成机动。</p></div>'+
     pathTable()+'<p>前五列用时分别按可用喷口调速，预留 20% 前馈余量。最后三列用停用双肩时的同一份时间表比较耗剂。单侧失效从出发前就已知。数据仅适用于这条航迹。</p>');
 el('extra').innerHTML=content;bindJetMap();bindMixed();
}
// The rating is uniform over independent force and moment directions.
function pairForce(r,m){
 if(m>r.rM+1e-9)return null;
 let f=Infinity;
 for(const [a,b] of r.lines)if(a>1e-9)f=Math.min(f,(1-m*b)/a);
 return Math.max(0,f);
}
function mixedPanel(){
 const pose=el('pairPose').value,M=+el('pairM').value,opts=['arm','no_left','no_right','off'];
 const db=DB.omni.coupled,colors=[aqua,gold,ice,'#c9a8ee'];
 const labels=['双肩可用','左肩失效','右肩失效','双肩停用'];
 const points=opts.map(k=>db[pose+'_'+k]);
 el('pairValue').textContent=fmt(M,1)+' kN·m';
 el('pairResults').innerHTML=points.map((r,i)=>{
   let F=pairForce(r,M);
   return '<div><span style="--line:'+colors[i]+'">'+labels[i]+'</span><b>'+(F===null?'力矩不足':fmt(F,3)+' kN')+'</b></div>';
 }).join('');
 const [ctx,w,h]=surface(el('pairChart'));if(!w||!h)return;
 const L=36,T=18,H=h-T-36,W=w-L-16,x=m=>L+m/9*W,y=f=>T+(1-f/2.2)*H;
 ctx.fillStyle=dim;ctx.textAlign='right';ctx.textBaseline='middle';ctx.font='11px monospace';
 for(let j=0;j<=4;j++){
   line(ctx,[L,y(.5*j)],[L+W,y(.5*j)],'#34434b');
   ctx.fillText(fmt(.5*j,1),L-9,y(.5*j));
 }
 ctx.textAlign='center';
 for(let j=0;j<=9;j++){
   line(ctx,[x(j),T],[x(j),T+H],'#24313a');
   ctx.fillText(j,x(j),T+H+18);
 }
 for(let j=3;j>=0;j--){
    let p=points[j].frontier.map(([t,r])=>[x(t),y(r)]);
    if(j===0)polygon(ctx,[[L,T+H],...p,[p.at(-1)[0],T+H]],'#62d9cc0d');
    ctx.beginPath();ctx.moveTo(...p[0]);for(let k of p.slice(1))ctx.lineTo(...k);
    ctx.lineWidth=j===0?2.6:1.8;ctx.strokeStyle=colors[j];
    ctx.setLineDash([[],[6,4],[3,4],[1,3]][j]);ctx.stroke();ctx.setLineDash([]);
 }
 line(ctx,[x(M),T],[x(M),T+H],pale,1.3,[4,4]);
 for(let j=3;j>=0;j--){const f=pairForce(points[j],M);if(f!==null)dot2(ctx,[x(M),y(f)],4,colors[j],1.4,'#071418')}
}
function mixedBlock(){
 return '<div class="mixGrid"><div><div class="jetLegend"><strong>平移推力下限 / kN</strong><span>预留力矩 / kN·m →</span></div><canvas id="pairChart" role="img" aria-label="保留任意方向力矩时可保证的平移推力，可拖动选择力矩"></canvas></div>'+
 '<div><label class="pairChoose">肢体姿势<select id="pairPose">'+choose(DB.omni.stances,'mixed',k=>poseNames[k])+'</select></label>'+
 '<label class="jetL">预留力矩 <b id="pairValue"></b><input id="pairM" type="range" min="0" max="9" step=".1" value="3"></label>'+
 '<div id="pairResults"></div></div></div><p>同时要求任意方向平移和任意轴转动，两个方向独立选择。图线表示静止起步时，两种指令一起给出仍可保证的上限。提高力矩要求会压缩剩余推力。重合的曲线代表某些阀门在最受限方向上没有贡献。</p>'+
 '<div class="group">'+['omni_mixed','omni_ready6','omni_spare6'].map(links).join('')+'</div>';
}
function bindMixed(){
 const chart=el('pairChart'),range=el('pairM');
 const pick=e=>{range.value=clamp(9*(e.clientX-chart.getBoundingClientRect().left-36)/(chart.clientWidth-52),0,9);mixedPanel()};
 chart.onpointerdown=e=>{chart.setPointerCapture(e.pointerId);pick(e)};
 chart.onpointermove=e=>{if(chart.hasPointerCapture(e.pointerId))pick(e)};
 range.oninput=mixedPanel;el('pairPose').onchange=mixedPanel;mixedPanel();
}
