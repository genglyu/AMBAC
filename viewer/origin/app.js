const DB=JSON.parse(el('archive').textContent),R=DB.records;
const fmt=(x,k=2)=>Number(x).toFixed(k),pct=(v,k=0)=>fmt(v*100,k)+'%',sci=x=>Math.abs(x)<.00001?(x===0?'0':Number(x).toExponential(1)):fmt(x,5);
const icon=k=>'<svg><use href="#ico-'+k+'"/></svg>';
const btn=(str,attrs='')=>'<button '+attrs+'>'+str+'</button>';
const choose=(a,id,k)=>a.map(x=>'<option value="'+x+'" '+(x===id?'selected':'')+'>'+k(x)+'</option>').join('');
const names={...courseNames,...omniNames,
 full90:'四组喷口同向全开',near90:'接近平行，提前点火',quick90:'快速屈膝起步',mid90:'折中加速',aligned90:'低能耗准备姿势',high90:'高出力快速展开',limited90:'限制峰值功率',locked90:'锁住脚踝',fixed90:'固定整条腿',raw90:'准备姿势直接点火',main90:'仅背包全开',
 aligned30:'严格平行配平',free30:'允许脚底偏转',early30:'快速对齐脚底',quick30:'最短准备时间样本',blind30:'只把脚底对齐',raw30:'准备姿势全开',aligned50:'严格平行配平',free50:'用夹角换推力',aligned80:'全推力配平',
 cascade:'抛盾制动后全推力加速',reuse:'抛盾后复用持盾姿势',matched:'等时避让后重新配平',brake:'借盾消除三轴自旋',unlatch:'静止松开挂锁',swing:'静止起步挥盾',radial:'沿质心连线送出',yaw:'卸掉偏航自旋',coast:'抛盾后继续转向',correct:'抛盾后同时修正漂移',retain:'保留盾牌，用喷口减速',
 early:'前期型 · 左臂持盾',middle:'中期型 · 左臂持盾',back:'前期型 · 背负盾牌',core:'将外载移至躯干',bare:'轻载 · 43.4 吨',closed:'要求肢体完全复位',bend_locked:'锁定双肘双膝',twist_locked:'锁定肩髋扭转',jets:'仅用姿态喷口',hybrid:'肢体与矢量喷口协同',hybrid_fixed:'肢体与六向固定阀协同',balanced:'耗剂、正功、时间等权',sprint:'提高扭矩和转速',direct_power:'高出力，限制总功率',yaw90:'偏航 90°',pitch90:'俯仰 90°',roll90:'滚转 90° · 重复闭环',half:'偏航 180° · 重复闭环',half_jets:'偏航 180° · 仅喷口',half_openjet:'偏航 180° · 短样条协同',half_power:'偏航 180° · 限功率闭环',orbit:'连续向同侧转动 16 次',
 no_margin:'自由停姿',reserve15:'留 15% 行程',reserve20:'留 20% 行程',bias05:'轻微偏好准备姿势',bias20:'较强偏好准备姿势',bias50:'强烈偏好准备姿势',bias100:'最高复位偏好',
};
for(let a of ['yaw180','roll90'])for(let [s,n] of Object.entries({normal:'普通出力',power:'限制总功率',high:'高出力',assist:'协同喷口',reserve20:'留 20% 行程'}))names[a+'_'+s]=(a==='yaw180'?'偏航 180°':'滚转 90°')+' · '+n;
const carriers={no_margin:'不限余量',early:'留 10%',reserve15:'留 15%',reserve20:'留 20%',bias05:'复位偏好 0.05',bias20:'复位偏好 0.2',bias50:'复位偏好 0.5',closed:'完全复位'};
const directions={'x+':'+X','x-':'−X','y+':'+Y','y-':'−Y','z+':'+Z','z-':'−Z','xyz+':'+XYZ','xyz-':'−XYZ'};
const sets={
 omni:[...DB.omni.cases],
 feedback:[...(DB.feedback||[])],
 switch:DB.edits.map(x=>'edit_'+x.request).concat(editVariants.map(x=>'edit_'+x)),
 course:Object.keys(courseNames),
 boost:['full90','near90','quick90','mid90','aligned90','high90','limited90','locked90','fixed90','raw90','main90','aligned30','free30','early30','quick30','blind30','raw30','aligned50','free50','aligned80'],
 drop:['brake','cascade','reuse','matched','unlatch','swing','radial','yaw','retain','coast','correct'],
 turn:['early','middle','back','core','bare','closed','bend_locked','twist_locked','jets','hybrid','hybrid_fixed','balanced','sprint','direct_power','yaw90','pitch90','roll90_normal','roll90_assist','roll90_power','roll90_high','roll90_reserve20','roll90','yaw180_normal','yaw180_high','yaw180_power','yaw180_reserve20','yaw180_assist','half','half_jets','half_openjet','half_power','no_margin','reserve15','reserve20','bias05','bias20','bias50','bias100'],
 chain:['orbit'],
};
const limbNames={left_arm:'左臂',right_arm:'右臂',left_leg:'左腿',right_leg:'右腿'};
const limbTargets={x_3:'X 轴 3°',y_3:'Y 轴 3°',z_3:'Z 轴 3°',diag_3:'斜轴 3°',mixed:'复合 44.74°'};
for(const key of DB.single||[]){
 const limb=R[key].stats.limb,task=key.slice(('solo_'+limb+'_').length);
 names[key]='只动'+limbNames[limb]+' · '+limbTargets[task];
 sets.turn.push(key);
}
for(let key of sets.feedback) names[key]=feedbackName(R[key].stats);
for(let key of sets.switch){
 const s=R[key].stats;
 names[key]=editAxis[s.axis]+' '+s.angle_deg+'° · '+pct(s.switch_fraction)+' 处'+(editVariants.includes(key.slice(5))?' · '+shortStrategy(s):'改向');
}
for(let root of DB.carriers)for(let d of DB.axes){
 let key=root+'_'+d;sets.chain.push(key);names[key]=carriers[root]+' → '+directions[d]+' 20°';
}
const customMode=DB.customMode||'turn';
if(DB.custom){for(let k of DB.custom){sets[customMode].push(k);names[k]=customMode==='omni'?(R[k].stats.kind==='curve'?'自定曲线 · ':'自定位移 · ')+poseNames[R[k].stats.stance]:customMode==='feedback'?feedbackName(R[k].stats):customMode==='switch'?'改向 '+R[k].stats.angle_deg+'° · '+shortStrategy(R[k].stats):'自定目标 '+k.slice(-2)}document.querySelector('.report').classList.add('hide')}
if(DB.custom)for(const k of DB.custom)if(R[k].stats.limb)names[k]='自定 · 只动'+limbNames[R[k].stats.limb];
const combinedCase=id=>['cascade','matched','reuse'].includes(id);
const active={omni:'omni_sweep',feedback:'track_heavy_80_800_diag3',switch:'edit_diag_3_35',course:'tank_adapt',boost:'full90',drop:'brake',turn:'early',chain:'reserve20_xyz+'};
if(DB.custom)active[customMode]=DB.custom[0];
const view={mode:DB.custom?customMode:'omni',mesh:'skin',az:68,elev:14,zoom:1,trails:true,labels:true,playing:false,metric:'boost',time:0,camIndex:0,manual:false};
const stats=k=>R[k].stats,caseTitle=k=>sets.boost.includes(k)?stats(k).pitch_deg+'°  /  '+names[k]:names[k];
const list=(o)=>Object.entries(o).map(([a,b])=>'<div>'+a+'<span>'+b+'</span></div>').join('');
function setInfo(title,copy,tag,numbers,checks,warn=false){
 el('heading').textContent=title;el('summary').textContent=copy;
 el('tag').textContent=tag;el('tag').classList.toggle('warn',warn);
 el('numbers').innerHTML=numbers.map(([a,b,c])=>'<div><label>'+a+'</label><strong>'+b+'</strong><small>'+c+'</small></div>').join('');
 el('checks').innerHTML=list(checks);
}
const dropInfo={
 brake:'起始角速度为 (1, −1, −1)°/s。挥动左臂，在中段解锁，盾牌以自旋和相对运动带走角动量。机体停转后仍在平移。',
 unlatch:'初始线速度和角速度都为零。松开连接后，两者速度都没变。仅解锁无法让盾主动远离机体。',
 swing:'从静止开始执行同一挥盾指令。盾牌带走角动量，机体出现反向自旋，关机后仍会改变朝向。',
 radial:'用双臂和双腿协调蓄势，让盾以 0.35 m/s 沿质心连线向外离开。机体朝向几乎不变，但仍有反冲。',
 yaw:'以 3°/s 的单轴自旋开始。另求一组肩肘动作，利用盾的角动量带走整机自旋。',
 retain:'保留原盾和相同的起始自旋。用相同挥臂路径，配合四组 1 kN 姿态喷口，匹配制动抛盾的躯干和关节末态。',
 coast:'抛盾卸载自旋后，立即从真实余机状态转至指定三轴姿态。肢体能控制姿态，无法消除质心漂移。',
 correct:'在抛盾后的转向过程中，姿态喷口同时抵消反冲速度。到达指定姿态后，关节、转动和平移均停稳。'
};
function sidePanel(){
 const {mode,id,record}=view,s=record.stats;
 el('caseid').textContent='RUN  /  '+id.toUpperCase();
 if(s.limb){
   const arm=s.limb.endsWith('arm'),which=arm?'肩部俯仰和外展、肘部屈伸':'髋部俯仰和外展、膝部屈伸';
   return setInfo(names[id],which+'构成闭合路径。每圈回到准备姿势，躯干保留净转角。其余 13 轴保持角度，同时承受反力矩。','单肢三轴　/　'+s.cycles+' 个回环　/　无喷口',
    [['转向用时',fmt(s.duration_s),'s'],['目标转角',fmt(s.target_angle_deg),'°'],['推进剂',fmt(s.propellant_kg),'kg'],['关节正功',fmt(s.positive_work_J/1000,1),'kJ']],
    {'保持轴峰值力矩':fmt(s.held_torque_Nm/1000,2)+' kN·m','每圈最大复位误差':sci(s.loop_closure_deg)+' °','关机后最大角差':sci(s.hold_error_deg)+' °','最大断控角速率':sci(s.hold_omega_deg_s)+' °/s'});
 }
 if(mode==='omni')return omniInfo(record);
 if(mode==='course')return courseInfo(record);
 if(mode==='feedback')return feedbackInfo(record);
 if(mode==='switch')return editInfo(record);
 if(mode==='boost'){
   const same=Math.max(s.angle_l_deg,s.angle_r_deg)<.01;
   const notes={
    full90:'双脚喷口与背包平行。髋、膝、踝改变推力方向，双臂调整质心，四组喷口的合力线穿过质心。点火后沿原来的机头方向加速。',
    aligned90:'同样能平行全开，准备姿势更慢，摆姿所需的关节正功更低。适合已经提前做好准备的加速。',
    near90:'两只脚只偏离背包约 2° 和 0.8°。降低背包油门就能提前点火，单位推进剂产生的速度增量接近平行方案。',
    quick90:'优先缩短摆姿时间。允许双脚大角度偏向两侧，用左右不等的背包油门抵消附带力矩。',
    mid90:'快速屈膝，利用脚底推力的横向分量抵消力矩。点火前先计入肢体动作带来的姿态变化。',
    high90:'单关节扭矩上限提高到 1 MN·m，转速提高到 360°/s。加速段的推力预算不变，主要省下的是摆姿时间。',
    limited90:'沿用高出力动作，将合计正机械功率限制为 1.38 MW。需要放慢摆姿，点火后的加速度不变。',
    locked90:'脚踝锁定在中立位，仅用髋、膝和双臂改变方向与质心位置。脚掌和小腿成为刚性组合。',
    fixed90:'双腿和脚踝都保持准备姿势。单用双臂和油门来调整合力与力矩，可用推力明显下降。',
    blind30:'只转脚踝让四组喷口平行，随后全开。合力没有穿过质心，速度上升的同时出现了明显转动。',
    main90:'保持准备姿势，只开两个背包喷口。合力作用线偏离质心，关机时已有残余角速度。',
    raw90:'保持准备姿势，直接全开。脚底推力偏离背包近 75°，合力方向随机体转动，无法保持直线加速。',
    raw30:'保持准备姿势，直接全开。脚底和背包夹角不大，但合力线偏离质心，点火后会带来显著的转动。',
   };
   const copy=notes[id]||(same?'让脚底喷口与背包推力同向，再调整姿势和油门，把合力线移到质心。平行时各组推力大小可以直接相加。':'允许脚底喷口倾斜，利用额外力矩给背包留出更大的油门余地。目标方向和关机不旋转的要求不变。');
   setInfo(names[id],copy,(s.valid?'已配平':'未配平对照')+'　/　背包轴偏离 +Z '+s.pitch_deg+'°',
    [['合推力',fmt(s.net_thrust_N/1e3,1),'kN'],['目标方向 Δv',fmt(s.along_m_s),'m/s'],['摆姿用时',fmt(s.prep_s),'s'],['推进剂',fmt(s.propellant_kg,1),'kg']],
    {'推力利用率  |ΣF| / Σ|F|':pct(s.thrust_efficiency,2),'合力线至质心':s.arm_m<1e-5?'< 0.01 mm':fmt(s.arm_m,3)+' m','关机角速度':s.cutoff_rate_deg_s<1e-4?'< 0.0001 °/s':fmt(s.cutoff_rate_deg_s)+' °/s','左脚 / 右脚夹角':fmt(s.angle_l_deg,1)+'° / '+fmt(s.angle_r_deg,1)+'°'},!s.valid);
 }else if(combinedCase(id)){
    const old=id==='reuse';
    setInfo(names[id],old?'两脚推力与背包平行。沿用持盾时的终点关节角，力线偏离 57 吨余机的新质心，关机后残留自旋。与等时避让组比较。':'先用挥盾卸载三轴自旋。盾离开后，按实际质心和反冲重新摆姿。四组同向全开，目标为惯性系速度 (5, 0, 0) m/s。',
      '连续动作　/　'+(old?'未配平对照':'O-20 · 重新配平'),
      [['全程时间',fmt(s.flight_s,3),'s'],['末速度矢量误差',s.velocity_error_m_s<.0001?'≈ 0':fmt(s.velocity_error_m_s,3),'m/s'],['最小盾距',fmt(s.shield_gap_m,3),'m'],['推进剂',fmt(s.propellant_kg,2),'kg']],
      {'抛盾后避让时间':fmt(s.wait_s,2)+' s','合力线至质心':s.arm_m<1e-5?'< 0.01 mm':fmt(s.arm_m,3)+' m','关机角速度':s.cutoff_rate_deg_s<1e-4?'< 0.0001 °/s':fmt(s.cutoff_rate_deg_s,3)+' °/s','全程关节正功':fmt(s.total_work_J/1000,1)+' kJ'},old);
 }else if(mode==='drop'){
    const keep=id==='retain',hand=id==='coast'||id==='correct';
    const t=keep?s.duration_s:hand?s.total_s:s.flight_s,spin=hand?s.hold_omega_deg_s:s.final_omega_deg_s;
    const drift=hand?s.end_drift_m_s:keep?s.final_com_speed_m_s:s.drift_m_s;
    const checks=hand?{'目标 Z · Y · X':'17° / −21° / 33°','断控最大角差':sci(s.hold_error_deg)+' °','后续转向最小盾间隙':fmt(s.plate_gap_transfer_m,3)+' m','末态最小行程余量':pct(s.slack_fraction,1)}:keep?{'持盾后总质量':'60 t','断控最大角差':sci(s.hold_error_deg)+' °','峰值姿态推力':fmt(s.peak_jet_N,1)+' N','初始角速度':fmt(1.73205,3)+' °/s'}:{'解锁时刻':fmt(s.release_s)+' s','盾相对余机速度':fmt(s.relative_speed_m_s,3)+' m/s','10 秒后最近间隙':fmt(s.final_gap_m,3)+' m','余机 10 秒漂移':fmt(s.coast_distance_m,3)+' m'};
    setInfo(names[id],dropInfo[id],keep?'保留外载　/　60 t':'一次性分离　/　60 t → 57 t + 3 t',
     [['结束角速度',spin<.0001?'≈ 0':fmt(spin,3),'°/s'],['结束漂移速度',fmt(drift*100,2),'cm/s'],['动作时间',fmt(t),'s'],['关节正功',fmt(s.positive_work_J/1e3,2),'kJ']],checks,id==='swing');
 }else if(mode==='chain'){
    if(id==='orbit'){
      setInfo(names[id],'每次偏航增加 22.5°。短动作到第二种构型，长动作沿另一条路径恢复准备姿势。反复 8 轮，每站停稳后断控漂移 2 秒。','两种停姿　/　16 次交接',
      [['累计偏航','360','°'],['动作合计',fmt(s.active_s),'s'],['推进剂','0','kg'],['最小余量',pct(s.min_slack_fraction),'']],{'含漂浮验证':fmt(s.elapsed_s)+' s','最大断控角差':sci(s.max_hold_error_deg)+' °','最小外壳间隙':fmt(s.min_gap_m,3)+' m','末站关节复位误差':sci(s.closure_deg)+' °'});
    }else{
      const first=stats(view.parent),total=first.duration_s+s.duration_s;
      setInfo(names[id],'先完成 44.74° 的复合转向，断控 2 秒。再沿当前机体系指定轴转动 20°，第二站统一要求保留 10% 行程余量。','真实状态交接　/　无重置',
       [['合计动作',fmt(total),'s'],['首站余量',pct(first.slack_fraction,1),''],['第一次转向',fmt(first.duration_s),'s'],['第二次转向',fmt(s.duration_s),'s']],{'首站可用局部转角指标':fmt(first.local_radius_deg)+' °','两段正功':fmt((first.positive_work_J+s.positive_work_J)/1e3,1)+' kJ','末站余量':pct(s.slack_fraction,1),'两段推进剂':'0 kg'});
    }
 }else{
   const kind={hybrid:'协同控制',jets:'姿态喷口',ambac:'纯肢体动作',idle:'静止保持'}[s.mode];
   const msg={
    early:'肩髋各三轴，肘膝各一轴。目标为偏航 17°、俯仰 −21°、滚转 33°。终点允许屈肢，角速度和关节速度必须同时归零。',
    middle:'总质量不变。移除前期型肩部和前臂等非对称附加质量，将余量重新分配给躯干与小腿。',
    back:'把左臂上的 3 吨假设盾重移到背部。手部其他外载保留，重新计算质心与惯量，重新规划动作。',
    core:'把盾与另一手的外载等质量移入躯干。总质量不变，观察质量分布对关节转向能力的影响。',
    bare:'43.4 吨的轻载对照移除了附加挂载和储备，质量参数借自初代机。动作采用中期型的对称布局。',
    jets:'肢体保持不动。四组独立的理想姿态喷口提供力偶，每组推力上限 1 kN，净合力为零。',
    hybrid_fixed:'每组姿态喷口用三对六向固定阀代替理想矢量喷口，按各阀推力大小的总和计算耗剂。',
    balanced:'耗剂、关节正功、时间的归一化权重均为 1。允许更长时间，降低加速和制动的关节能量开销。',
    direct_power:'借用初代机 1.38 MW 作为机械正功率上限实验。没有电池、储能或其他分系统的功率模型。',
    closed:'从准备姿势开始，肢体沿封闭路径回到原构型。去程与回程不同，关节全部复位后躯干仍保留净转角。',
   };
   setInfo(names[id],msg[id]||('起止姿态由四元数指定。'+(s.closed?'每圈都回到初始关节构型。':'允许保留不同的终点关节构型。')+'关机后再自由漂浮 '+fmt(s.hold_s,1)+' 秒，检查能否保持姿态。'),kind+'　/　'+(s.closed?'关节复位':'自由停姿')+'　/　'+s.cycles+' 周期',
    [['转向用时',fmt(s.duration_s),'s'],['目标角差',fmt(s.target_angle_deg),'°'],['推进剂',fmt(s.propellant_kg),'kg'],['关节正功',fmt(s.positive_work_J/1e3,1),'kJ']],
    {'末态最小行程余量':pct(s.slack_fraction,1),'断控最大角差':sci(s.hold_error_deg)+' °','断控最大角速度':sci(s.hold_omega_deg_s)+' °/s','合计峰值正功率':fmt(s.stage_peak_power_W/1e6,3)+' MW'});
 }
}
function animate(t){
 if(!view.playing)return;
 if(view.last===null)view.last=t;
 let dt=(t-view.last)/1000;view.last=t;
 view.time=Math.min(view.end,view.time+dt*Number(el('speed').value));draw();
 if(view.time>=view.end){pause();return}
 view.raf=requestAnimationFrame(animate);
}
function pause(){
 view.playing=false;cancelAnimationFrame(view.raf);el('play').innerHTML=icon('play');el('play').setAttribute('aria-label','播放');
}
function play(){
 if(view.playing){pause();return}
 if(!view.manual||view.time>=view.end-1e-5)view.time=0;
 view.manual=true;view.playing=true;view.last=null;
 el('play').innerHTML=icon('pause');el('play').setAttribute('aria-label','暂停');
 view.raf=requestAnimationFrame(animate);
}
function seek(t){pause();view.manual=true;view.time=clamp(t,0,view.end);draw()}
function sample(t){
 const F=view.record.frames;
 let a=0,b=F.length-1;
 while(b>a+1){let i=(a+b)>>1;if(F[i][0]>t)b=i;else a=i}
 if(F[b][0]<=t)return F[b];
 let fa=F[a],fb=F[b],blend=clamp((t-fa[0])/(fb[0]-fa[0]),0,1),out=fa.slice();
 let flip=dot(fa.slice(4,8),fb.slice(4,8))<0,flipP=dot(fa.slice(39,43),fb.slice(39,43))<0;
 for(let i=0;i<out.length;i++){
    if((view.mode==='omni'&&i>=63&&i<97)||(i>=43&&i<55)||(view.release===fb[0]&&(i===27||i>=31&&i<=35)))continue;
    const s=(flip&&i>=4&&i<8)||(flipP&&i>=39&&i<43)?-1:1;
    out[i]=fa[i]+(s*fb[i]-fa[i])*blend;
 }
 return out;
}
function draw(){
 const f=view.current=sample(view.time),s=view.record.stats,u=view.time;
 renderSpace(view,f);renderPlot(view);
 let title='转向中',name='躯干角速度',value=norm(f.slice(24,27)),units='°/s';
 if(view.mode==='omni'){
   title=flightPhase(view.record,u);
   name='质心位移';value=100*norm(sub(f.slice(32,35),s.initial_com));units='cm';
   if(s.kind==='curve'){name='质心路程';value=100*f[112]}
   if(s.target_velocity){name='质心速率';value=100*f[27];units='cm/s'}
   showProgress(f);
 }else if(view.mode==='course'){
   const stage=view.record.stages.find(a=>u<a.end_s);
   title=stage?phaseName[stage.name]:'断控漂浮';
   name='质心速率';value=f[27];units='m/s';track(f);
 }else if(view.mode==='boost'){
   title=u<s.prep_s?'摆姿':u<s.total_s?'点火':'关机漂浮';
   name='质心速率';value=f[27];units='m/s';
 }else if(combinedCase(view.id)){
   title=u<view.release?'抛盾制动':u<s.throw_s?'盾已分离':u<view.transfer?'避让':u<view.transfer+s.prep_s?'摆姿':u<view.cut?'点火':'关机漂浮';
   name='质心速率';value=f[27];units='m/s';
 }else if(view.mode==='feedback'){
   title=u>=view.cut?'断控漂浮':u>=3.2+s.extra_ms/1000?'关节收敛':u>=3.2?'末段修正':s.offset_deg&&u>=1.12?'目标已更新':s.feedback?'带反馈转向':'按原指令转向';
   if(!s.feedback&&u>=3.2&&u<view.cut)title='关节收敛';
   name='实际角差';value=feedbackAngle(view.record,u);units='°';
 }else if(view.mode==='switch'){
   title=u<view.second?'原定转向':u<view.cut?(view.record.method==='wait'&&u<s.nominal_s?'已收到新目标':'修正转向'):'断控漂浮';
 }else if(view.mode==='drop'){
   title=view.release===null?u<view.cut?'带盾制动':'断控漂浮':u<view.release?'分离前':u<view.transfer?'盾已分离':u<view.cut?'后续转向':'断控漂浮';
   if(view.release!==null&&u>=view.release){name='盾与机体间隙';value=f[35];units='m'}
 }else if(view.id==='orbit'){
   const stop=DB.orbit.find(d=>d.coast_end_s>u)||DB.orbit.at(-1);title='第 '+stop.stop+' 站 · '+(u<stop.cutoff_s?'转向':'断控');
 }else if(view.mode==='chain'){
   title=u<view.firstCut?'第一段':u<view.second?'自由漂浮':u<view.cut?'第二段':'断控漂浮';
 }else if(s.limb&&u<view.cut){
   title='回环 '+Math.min(s.cycles,1+Math.floor(u*s.cycles/view.cut))+' / '+s.cycles;
 }else if(u>=view.cut)title='断控漂浮';
 el('phase').textContent=title;el('signal').style.background=/点火|分离前|转向中/.test(title)?gold:aqua;
 el('meter').innerHTML=name+'<br><b>'+(view.mode==='feedback'?angleText(value):fmt(value))+'</b><small>'+units+'</small>';
 el('clock').innerHTML='<b>'+fmt(u)+'</b> / '+fmt(view.end)+'<span class="secs"> s</span>';
 el('seek').style.setProperty('--done',100*u/view.end+'%');el('seek').value=Math.round(10000*u/view.end);
}
function metric(k){
 view.metric=k;
 for(let b of el('metrics').children)b.setAttribute('aria-pressed',String(b.dataset.metric===k));
 generateChart(view);draw();
}
function select(mode,id,refresh=true){
 pause();active[mode]=id;
 let r=R[id];const s=r.stats;
 const previous=view.mode;
 Object.assign(view,{mode,id,release:null,firstCut:null,second:null,transfer:0,initialGoal:null,manual:false,events:[],cache:new WeakMap()});
 let start=0,cut=s.duration_s,colors=[[pale,'质心'],[aqua,'驱动关节'],[gold,'盾牌']],opts=['omega','bends','power','error'];
 const event=(t,type='mark')=>view.events.push({t,type});
 if(mode==='omni'){
    cut=s.total_s;
    let launch=r.stages.find(q=>q.phase==='push');
    start=s.kind==='unfold'?(s.shoulder_on_s??(s.prep_s*.47))+.26:launch?launch.start_s+launch.duration_s*.64:Math.min(cut*.60,2.1);
    if(s.route_s)start=s.prep_s+Math.min(2.1,s.route_s*.35);
    if(s.bit_ms)start=6.42;
    if(s.turn_s)start=r.stages.find(q=>q.phase==='turn').start_s+s.turn_s*.44;
    if(s.fault&&!s.bit_ms) start=s.fault_s+.42;
    for(const st of r.stages.slice(1))event(st.start_s);
    if(s.fault)event(s.fault_s);if(s.shoulder_on_s)event(s.shoulder_on_s);if(s.route_s)event(s.prep_s+s.route_s);
    event(cut,'cut');
    opts=s.bit_ms?['trackingAngle','trimMove','sides','vector','translation','bends','fuel']:['sides','vector','translation','twist','bends','error','fuel'];
    if(s.kind==='curve'){
       start=s.prep_s+.47*s.route_s;
       for(const t of s.gate_s.slice(1,-1))event(t);
       opts=['translation','pathErr','pathAngle','omega','sides','vector','twist','fuel'];
    }
    colors=[[gold,'肩部侧喷'],[aqua,'合力'],[ice,'速度']];
 }else if(mode==='feedback'){
    start=2.48;
    if(s.offset_deg){view.second=1.12;view.initialGoal=r.first;event(1.12)}
    event(3.2);if(s.feedback&&s.extra_ms)event(3.2+s.extra_ms/1000);event(cut,'cut');
    opts=['residual','omega','bends','power','H'];
    colors=[[gold,'机头'],[aqua,'上方'],[ice,'目标轴']];
 }else if(mode==='switch'){
    view.second=s.switch_s;view.initialGoal=r.first;cut=s.total_s;start=view.second+(cut-view.second)*.37;
    event(view.second);if(cut-s.nominal_s>.002)event(s.nominal_s,'cut');event(cut,'cut');
    colors=[[gold,'机头'],[aqua,'上方'],[ice,'目标轴']];
    opts=['error','omega','bends','power','H'];if(s.propellant_kg>0)opts.push('fuel');
 }else if(mode==='course'){
    cut=s.total_s;
    for(let stage of r.stages)event(stage.end_s,stage.powered?'cut':'mark');
    const fire=r.stages[3];
    start=fire.start_s+.45*fire.duration_s;
    opts=['velocity','force','omega','bends','ankles','power',s.tank?'mass':'fuel','error'];
    colors=[[pale,'质心'],[aqua,'合推力'],[gold,'速度']];
 }else if(mode==='chain'&&id!=='orbit'){
    const parent=id.slice(0,id.lastIndexOf('_')),a=R[parent],end=a.frames.at(-1);
    view.parent=parent;view.firstCut=a.stats.duration_s;
    view.second=end[0];view.initialGoal=a.goal;
    cut=view.second+s.duration_s;
    const frames=a.frames.slice(0,-1).concat(r.frames.map(f=>{
      let q=f.slice();q[0]+=view.second;q[28]+=end[28];q[29]+=end[29];return q;
    }));
    r={...r,frames};event(view.firstCut,'cut');event(view.second);event(cut,'cut');
    start=view.second+.53*s.duration_s;
 }else if(id==='orbit'){
    for(let row of DB.orbit){event(row.cutoff_s,'cut');event(row.start_s)}
    start=DB.orbit[2].cutoff_s;opts=['omega','bends','power'];
 }else if(mode==='boost'){
    start=s.prep_s+.62*s.burn_s;cut=s.total_s;event(s.prep_s);event(cut,'cut');
    opts=['boost','force','omega','bends','ankles','power'];
    colors=[[pale,'质心'],[aqua,'推力与喷流'],[gold,'盾牌']];
 }else if(combinedCase(id)){
    view.release=s.release_s;view.transfer=s.throw_s+s.wait_s;
    start=view.transfer+s.prep_s+.54*s.burn_s;cut=s.flight_s;
    for(let v of [s.release_s,s.throw_s,view.transfer,view.transfer+s.prep_s])event(v);
    event(cut,'cut');opts=['boost','omega','force','gap','bends','ankles','power'];
    colors=[[pale,'质心'],[aqua,'推力与喷流'],[gold,'抛出盾体']];
 }else if(mode==='drop'){
    if(id!=='retain'){
      const t=view.release=s.release_s??.90;event(t);view.transfer=s.flight_s??s.throw_s;
      cut=s.flight_s??s.total_s;if(s.total_s)event(s.throw_s);
      start=id==='unlatch'?1.22:id==='radial'?5.6:s.total_s?2.73:4.60;
      opts=['omega','gap','bends','H','power'];
    }else{start=cut*.42;opts=['omega','bends','fuel','power']}
    if(['coast','correct'].includes(id))opts.push('fuel');
    event(cut,'cut');
 }else{
    if(s.limb){
       start=(Math.floor(s.cycles/2)+.45)*cut/s.cycles;
       for(let j=1;j<s.cycles;j++)event(j*cut/s.cycles);
       opts=['single','error','omega','power','H'];view.metric='single';
    }else start=s.duration_s*.64;
    event(cut,'cut');if(s.propellant_kg>0)opts.push('fuel');
 }
 if(mode==='chain'||mode==='turn')colors=[[gold,'朝向'],[aqua,'机体上方'],[ice,'目标轴']];
 view.record=r;view.end=r.frames.at(-1)[0];view.cut=cut;view.time=clamp(start,0,view.end);
 view.at=f=>{if(!view.cache.has(f))view.cache.set(f,{...geometry(f,view.record.layout),time:f[0]});return view.cache.get(f)};
 view.path=r.frames.map(view.at);
 const list=series(view);
 if(previous!==mode||!opts.includes(view.metric)||!view.chart)view.metric=opts[0];
 el('metrics').innerHTML=opts.map(k=>btn(list[k][0],'data-metric="'+k+'" aria-pressed="'+(view.metric===k)+'"')).join('');
 el('key').innerHTML=colors.map(([c,n])=>'<span><i style="--line:'+c+'"></i>'+n+'</span>').join('');
 el('stamp').textContent=(mode==='boost'||mode==='course'||mode==='omni'||combinedCase(id))?'O-20   /   20 AXES':'O-16   /   16 AXES';
 el('subStamp').textContent=mode==='omni'?'26 阀 · '+mountNames[s.mount]:mode==='course'?(s.tank?'储箱减重':'质量固定')+' · 质心跟随':mode==='boost'?'单向喷口 · 质心跟随':'自由基座 · 质心跟随';
 el('events').innerHTML=view.events.map(({t,type})=>'<i class="'+type+'" style="left:'+pct(t/view.end,4)+'"></i>').join('');
 el('case').innerHTML=choose(sets[mode],id,caseTitle);
 document.querySelectorAll('#rack [data-mode]').forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.mode===mode)));
 const tab=el('rack').querySelector('[aria-pressed=true]');
 if(tab&&(previous!==mode||mode==='omni'))el('rack').scrollLeft=tab.offsetLeft-el('rack').clientWidth/2+tab.clientWidth/2;
 const hash='#'+mode+'/'+encodeURIComponent(id);
 if(location.hash!==hash)try{history.replaceState(null,'',hash)}catch{}
 sidePanel();generateChart(view);if(refresh)extra();
 if(previous!==mode)resetCamera();
 draw();
}
function resetCamera(){
 view.az=view.mode==='omni'?68:view.mode==='drop'?49:view.mode==='course'?53:32;view.elev=view.mode==='drop'?11:14;view.camIndex=0;view.zoom=1;el('camera').lastElementChild.textContent='斜视';
}
function camera(){
 view.camIndex=(view.camIndex+1)%4;
 const [a,e,tag]=[[view.mode==='omni'?68:view.mode==='drop'?49:view.mode==='course'?53:32,14,'斜视'],[0,0,'侧视'],[90,0,'正视'],[0,90,'俯视']][view.camIndex];
 view.az=a;view.elev=e;view.zoom=1;el('camera').lastElementChild.textContent=tag;draw();
}
function updateCase(n){
 const set=sets[view.mode],next=(set.indexOf(view.id)+n+set.length)%set.length;
 select(view.mode,set[next]);
}
const matrix=(head,body,cls='')=>'<div class="matrix"><table class="'+cls+'"><thead><tr>'+head.map(x=>'<th>'+x+'</th>').join('')+'</tr></thead><tbody>'+body+'</tbody></table></div>';
function row(k,items,style=''){
 return '<tr '+(k?'data-key="'+k+'"':'')+' class="'+style+(k===view.id?' chosen':'')+'">'+items.map((v,i)=>'<td>'+(i===0&&k?btn(v,'data-open="'+k+'"'):v)+'</td>').join('')+'</tr>';
}
const wrap=(code,title,content)=>'<article class="detail"><div class="kicker">'+code+'</div><h2>'+title+'</h2>'+content+'</article>';
const links=(k)=>btn(names[k],'data-open="'+k+'"');
let dv=5,warm=false,weights=[1,1,1],dt=50,dm=300;
function boostData(){
 const angle=view.record.stats.pitch_deg;
 const s=view.record.stats;
 const keys=sets.boost.filter(k=>stats(k).pitch_deg===angle&&stats(k).valid&&stats(k).cap_Nm===100000);
 const rows=keys.map(k=>{
   let b=stats(k),t=dv*b.burn_s/b.along_m_s;
   return {k,t:t+(warm?0:b.prep_s),kg:dv*b.propellant_kg/b.along_m_s,work:warm?0:b.work_J/1000};
 }).sort((a,b)=>a.t-b.t);
 const best=rows[0],fast=stats(best.k);
 const sl=warm?'已提前摆好姿势':'从准备姿势开始';
 const compare=matrix(['同一安装角','摆姿 s','点火 s','正功 kJ','推进剂 kg','总用时 s'],rows.map(({k,t,kg,work},i)=>row(k,[names[k],fmt(warm?0:stats(k).prep_s),fmt(t-(warm?0:stats(k).prep_s)),fmt(work,1),fmt(kg,2),fmt(t,3)],i===0?'best':'')).join(''));
 const channels=view.record.levels.map(x=>pct(x)).join(' / ');
 el('comparison').innerHTML='<div class="boxgrid"><div>'+compare+'</div><div><div class="readmore"><h3>'+sl+'</h3><p>普通出力、背包轴 '+angle+'°、目标增速 '+fmt(dv,1)+' m/s。在表内姿势中，<b>'+names[best.k]+'</b> 最快，需 '+fmt(best.t,2)+' s，耗剂 '+fmt(best.kg,2)+' kg。'+(fast.thrust_efficiency<.999?'脚底偏转保留了部分修正力矩。':'合推力大小接近四组推力之和。')+'</p></div><p>当前回放的油门按背包左、右，脚底左、右依次为 <b>'+channels+'</b>。摆姿期间机体转过 '+fmt(s.pre_turn_deg)+'°，点火期间再转 '+fmt(s.burn_turn_deg,5)+'°。</p><p>最小外壳间隙 '+fmt(s.clearance_m,3)+' m，峰值正功率 '+fmt(s.peak_power_W/1e6,3)+' MW。关节静止承力时，轴端正功率为零，仍需保持扭矩。</p></div></div>';
 el('dvValue').textContent=fmt(dv,1)+' m/s';
 document.querySelectorAll('[data-warm]').forEach(x=>x.setAttribute('aria-pressed',String(warm===(x.dataset.warm==='1'))));
}
function boostMore(){
 const angles=[0,10,20,30,40,50,55,60,65,70,75,80,85,90];
 const body=angles.map(a=>{
     const f=DB.boost.find(s=>s.name==='free'+a),p=DB.boost.find(s=>s.name==='aligned'+a);
     return row(null,[a+'°',fmt(p.parallel_bound_m,3),fmt(p.net_thrust_N/1000,1),f.valid?fmt(f.net_thrust_N/1000,1):'喷流干涉',f.valid?pct(f.thrust_efficiency,2):'—',f.valid?fmt(f.angle_l_deg,1)+'° / '+fmt(f.angle_r_deg,1)+'°':'—']);
 }).join('');
 el('extra').innerHTML=wrap('01A  /  IMPULSE','同样的速度增量，选哪种动作？',
 '<p>只比较同一推力方向、通过配平和喷流检查的普通出力样本。目标为 5 m/s 时已另行正向仿真。滑动目标时按相同姿势、恒质量和恒推力换算，表格按完成时间排序。</p>'+
 '<div class="lead"><div class="ctrl" style="min-width:min(385px,100%)"><label for="dv">目标 Δv</label><input id="dv" type="range" min=".5" max="20" step=".5" value="'+dv+'"><b id="dvValue"></b></div><div class="group">'+btn('计入摆姿','data-warm="0"')+btn('已预摆','data-warm="1"')+'</div></div><div id="comparison"></div>')+
 wrap('01B  /  THRUST AXIS','同向与配平是两个约束',
 '<div class="boxgrid"><div><p>平行时，合力大小等于各组推力大小之和。若推力加权中心与质心之间的连线偏离推力方向，机体会同时旋转。30° 安装下，即使让各节刚体独立选取朝向，平行全开的合力线仍至少偏离质心 4.9 cm。</p><p>按两组 235.36 kN 背包与两组 36.77 kN 脚底合力估算。本组关闭小腿和姿态喷口。夹角以机体 +Z 为零，从 +Z 转向 +X。90° 为前向安装的设计对照。不同安装角代表不同试验机，不能在飞行中瞬时切换。</p></div><div class="readmore"><h3>为什么可以提前点火</h3><p>两脚允许倾斜时，小角度的横向分力也能利用长力臂抵消转矩。在 50° 安装样本里，脚底偏约 23°，合推力从 333.8 提升到 411.8 kN。代价是单位推进剂的有效冲量略低。</p></div></div>'+
 '<details><summary>展开 14 个安装角的配平结果 · 局部搜索样本</summary>'+matrix(['轴角','平行全开力臂下界 m','严格平行 kN','允许偏转 kN','偏转方案利用率','左 / 右脚夹角'],body)+'<p>全开下界为零仅表示几何估计没有排除可行性。两组求解分开运行，局部求解可能错过更好的点。40° 偏转方案在半角 0.5° 的喷流采样中扫到脚掌，已排除。</p></details>');
 el('dv').oninput=e=>{dv=Number(e.target.value);boostData()};boostData();
}
function dropMore(){
 const order=['unlatch','swing','radial','brake','yaw','retain','coast','correct'];
 const body=order.map(k=>{
   const a=stats(k),spin=a.final_omega_deg_s??a.hold_omega_deg_s,drift=a.drift_m_s??a.end_drift_m_s??a.final_com_speed_m_s;
   return row(k,[names[k],fmt(a.flight_s??a.total_s??a.duration_s),spin<.0001?'≈ 0':fmt(spin,4),fmt(drift*100,2),fmt(a.propellant_kg,3),fmt(a.positive_work_J/1000,2)]);
 }).join('');
 const K=R.brake.split;
 const vec=(name,x)=>row(null,[name,...x.map(v=>fmt(v/1000,3)),fmt(norm(x)/1000,3)]);
 const moment=[vec('分离前总量',K.before.H),vec('余机自身转动',K.hull.spin),vec('余机轨道项',sub(K.hull.H,K.hull.spin)),vec('盾自旋',K.plate.spin),vec('盾轨道项',sub(K.plate.H,K.plate.spin))].join('');
 const timing=[-100,-50,-20,-10,0,10,20,50,100],weights=[-600,-300,0,300,600];
 function options(k,V,u,label,v){
   return '<div class="ctrl"><label for="'+k+'">'+label+'</label><input id="'+k+'" type="range" min="0" max="'+(V.length-1)+'" value="'+V.indexOf(v)+'" step="1"><b id="'+k+'Val"></b></div><p id="'+k+'Data"></p>';
 }
 const comparisons=DB.recovery.map(a=>row(null,[{coast:'不修正',correct:'标称',early50:'提前 50 ms',late50:'延迟 50 ms',light:'少 300 kg',heavy:'多 300 kg'}[a.name],fmt(a.start_omega_deg_s,4),fmt(a.total_s,3),fmt(a.propellant_kg,3),fmt(a.end_drift_m_s*100,3),fmt(a.plate_gap_transfer_m,3)])).join('');
 el('extra').innerHTML=wrap('02A  /  SEPARATION','同一面盾，四种不同结果',
 '<p>松锁、挥出、径向送离与卸载自旋解决不同问题。点击行可回放。数值中的“≈ 0”表示低于 0.0001°/s，抛盾各行都永久交出了 3 吨载荷。追踪的是余机自身的角速度。</p>'+
 '<div class="boxgrid"><div>'+matrix(['动作','用时 s','角速 °/s','漂移 cm/s','耗剂 kg','正功 kJ'],body)+'</div><div><h3>抛盾时机的影响</h3><p>对制动样本复用同一组关节指令，分别只改解锁时刻或盾的实际质量。滑块的每一档都来自一次独立仿真。</p>'+options('delay',timing,'ms','解锁偏差',dt)+options('massDelta',weights,'kg','质量误差',dm)+'</div></div>')+
 wrap('02B  /  ANGULAR MOMENTUM','角动量去了哪里？',
 '<div class="boxgrid"><div>'+matrix(['制动样本 · kN·m·s','X','Y','Z','模长'],moment)+'</div><div><p>关于分离瞬间原组合体的质心，角动量由每个刚体的自旋项与质心绕该点的轨道项相加。必须分别按 X、Y、Z 三列求和。各项模长通常不能直接相加。</p><p>解锁没有弹射冲量。余机在 10 秒内仍会平移约 0.69 m。盾牌和机体分开传播，检查自由盾体与机体的最近距离。锁止件不计入壳体厚度。</p></div></div>'+
 '<details><summary>查看抛盾后转至复合目标，并消除反冲的代价</summary>'+matrix(['初始情况','抛后角速 °/s','全程 s','耗剂 kg','最终漂移 cm/s','转向时最小盾间隙 m'],comparisons)+'<p>向量喷口每组限 1 kN，同时施加平移所需的合力与姿态控制力矩。假设抛后速度和姿态已知。仅使速度归零，没有要求回到原来的空间位置。</p></details>');
 const combinations=['reuse','matched','cascade'].map(k=>{
    const a=stats(k);
    return row(k,[names[k],fmt(a.wait_s),fmt(a.flight_s,3),fmt(a.shield_gap_m,3),fmt(a.arm_m,3),fmt(a.cutoff_rate_deg_s,3),fmt(a.velocity_error_m_s,3)]);
 }).join('');
 el('extra').insertAdjacentHTML('beforeend',wrap('02C  /  STAGING','抛盾后，平行喷口还会产生力矩吗？',
   '<p>同样等 1.5 秒再摆姿，两种姿势都能避开盾牌。复用原姿势会留下自旋。重算质心、初始漂移和关节运动带来的预转后，可以缩短避让时间。更早的试探中有路径与盾相交，未纳入可行方案。</p>'+
   matrix(['动作','避让 s','总时长 s','盾距 m','偏心 m','关机角速 °/s','速度误差 m/s'],combinations)));
 function update(k,V,u){
   const v=V[Number(el(k).value)],time=k==='delay';
   if(time)dt=v;else dm=v;
   const a=DB.release.find(s=>s.name===(v?(time?'dt':'dm')+(v>0?'+':'')+v:'brake'));
   el(k+'Val').textContent=(v>0?'+':'')+v+' '+u;
   el(k+'Data').textContent='残余角速 '+fmt(a.final_omega_deg_s,4)+' °/s，10 秒后偏转 '+fmt(a.coast_drift_deg,3)+'°。';
 }
 for(const [k,V,u] of [['delay',timing,'ms'],['massDelta',weights,'kg']]){
    el(k).oninput=()=>update(k,V,u);update(k,V,u);
 }
}
const scored=['early','balanced','closed','jets','hybrid','hybrid_fixed','reserve15','reserve20','bend_locked','twist_locked'];
function costTable(){
 const items=scored.map(k=>{
    const s=stats(k),loss=weights[0]*s.propellant_kg/10+weights[1]*s.positive_work_J/250000+weights[2]*s.duration_s/10;
    return {k,s,loss};
 }).sort((a,b)=>a.loss-b.loss);
 el('ranking').innerHTML=matrix(['已验证动作','时间 s','耗剂 kg','正功 kJ','余量','损失 J'],items.map(({k,s,loss},i)=>row(k,[names[k],fmt(s.duration_s,3),fmt(s.propellant_kg,2),fmt(s.positive_work_J/1000,1),pct(s.slack_fraction),fmt(loss,3)],i===0?'best':'')).join(''));
 el('recommend').textContent='现有样本中得分最低的是「'+names[items[0].k]+'」，J = '+fmt(items[0].loss,3)+'。';
 for(let k=0;k<3;k++){el('w'+k).value=weights[k];el('wv'+k).textContent=fmt(weights[k],1)}
}
function singleLimbTable(){
 const active=view.record.stats;
 const body=Object.entries(limbNames).map(([limb,label])=>{
   const cells=Object.keys(limbTargets).map(x=>{
     const key='solo_'+limb+'_'+x,s=stats(key);
     return '<td data-open="'+key+'" class="heat '+(view.id===key?'active':'')+'" style="--heat:'+fmt(.06+.35*Math.sqrt(s.duration_s/(x==='mixed'?120:16)),3)+'">'+btn(fmt(s.duration_s),'aria-label="'+names[key]+'，用时 '+fmt(s.duration_s)+' 秒"')+'</td>';
   }).join('');
   return '<tr><td>'+label+'</td>'+cells+'</tr>';
 }).join('');
 const jump=active.limb?'<div class="group">'+btn('第一圈结束','data-at="'+active.duration_s/active.cycles+'"')+btn('最后一次复位','data-at="'+active.duration_s+'"')+btn('断控 2 秒后','data-at="'+view.end+'"')+'</div>':'';
 return wrap('03C  /  SINGLE LIMB','只让一条手臂或一条腿动，能朝任意方向转吗？',
   '<p>每格显示用时，单位为秒。点击可回放。斜轴取 (1, 1, 1) 方向。最后一列的目标为偏航 17°、俯仰 −21°、滚转 33°，指定做 15 个相同回环。</p>'+
   '<div class="boxgrid"><div id="singleMatrix">'+matrix(['活动部位',...Object.values(limbTargets)],body,'map')+jump+'</div>'+
   '<div class="singleNotes"><p>单侧肩或髋的俯仰、外展配合肘或膝的屈伸，在准备姿势附近能产生三个独立的微小转角。每圈复位并停转，重复执行可累积为任意朝向。前提是处于理想零角动量状态，且不限总用时。</p>'+
   '<p>同一复合目标，'+btn('全身配合并复位','data-open="closed"')+' 用时 '+fmt(stats('closed').duration_s)+' 秒。可弯曲停姿时，'+btn('全身配合并保留行程','data-open="early"')+' 用时 '+fmt(stats('early').duration_s)+' 秒。单肢实验同时限制了活动轴数和动作路径，用时仅代表这些解。</p></div></div>');
}
function turnMore(){
 const settings=['推进剂','关节正功','时间'].map((name,k)=>'<div class="weights"><label for="w'+k+'">'+name+'</label><input id="w'+k+'" data-w="'+k+'" type="range" min="'+(k===2?.1:0)+'" max="6" value="'+weights[k]+'" step=".1"><b id="wv'+k+'"></b></div>').join('');
 const timed=DB.retime.filter(x=>x.path==='yaw180_power').sort((a,b)=>b.duration_s-a.duration_s);
 const limits=matrix(['时间 s','扭矩 MN·m','转速 °/s','正功 MJ','峰值 MW'],timed.map(r=>row(null,[fmt(r.duration_s,3),fmt(r.requested_torque_Nm/1e6,3),fmt(r.peak_rate_deg_s,1),fmt(r.positive_work_J/1e6,2),fmt(r.stage_peak_power_W/1e6,2)])).join(''));
 el('extra').innerHTML=wrap('03A  /  OBJECTIVE','该花多少推进剂来换时间？',
 '<p>同一前期型持盾机、同一 44.74° 目标、100 kN·m 和 90°/s 上限。滑动权重会给已有轨迹重新排序。本地求解器可以按新权重重新规划。表中包含两种喷口与锁关节对照，硬件条件有差别。</p><div class="boxgrid"><div id="ranking"></div><div><div class="group">'+btn('均衡','data-weights="1,1,1"')+btn('时间优先','data-weights="0,0,1"')+btn('能耗优先','data-weights="1,5,1"')+'</div>'+settings+'<p>J = wₘ m / 10 kg + wₑ E⁺ / 250 kJ + wₜ t / 10 s</p><p>正功按每轴正向机械功率累加。制动负功没有抵扣。损失中的时间只计动作本身。</p><div class="readmore"><b id="recommend"></b></div></div></div>')+
 wrap('03B  /  POWER','把 180° 掉头压缩到 1.5 秒',
 '<div class="boxgrid"><div>'+limits+'</div><div><p>对同一条限功率、单段、非复位的偏航轨迹重新定时。时间缩短一半，关节速度约翻倍，峰值扭矩和正功约变为四倍，峰值功率约变为八倍。表中的高速样本放宽了硬件限制，用于测量需求。</p><p>1.5 秒和 1.1 秒仅为压力测试。没有把其他版本的姿态调整时间套用成这台机体的指标。真实机构还受材料、冷却、储能和载荷约束。</p></div></div>'+
 '<details><summary>展开质量敏感性和可达性检查</summary><p>整机同比变重或变轻 20% 时，同一路径的角度基本不变。将假定的 3 吨盾直接卸掉，仍执行旧的持盾轨迹会偏离约 5.10°。重新规划后恢复停稳能力。控制器在这里知道真实惯量。</p><p>42 个方向的 3° 闭合动作、32 个随机 SO(3) 目标和 4 个斜轴 180° 翻转都通过了无推力停稳检查。试验覆盖有限，最小外壳间隙约 4.8 mm。</p></details>');
 if(DB.single?.length===20)el('extra').insertAdjacentHTML(view.record.stats.limb?'afterbegin':'beforeend',singleLimbTable());
 document.querySelectorAll('[data-w]').forEach(b=>b.oninput=()=>{weights[+b.dataset.w]=+b.value;costTable()});costTable();
}
function chainMore(){
 const matrixRows=DB.carriers.map(k=>{
   const first=stats(k),t=first.duration_s,next=DB.axes.map(axis=>stats(k+'_'+axis).duration_s);
   const menu=next.map((v,i)=>{
      let key=k+'_'+DB.axes[i],active=key===view.id;
      return '<td class="heat '+(active?'active':'')+'" style="--heat:'+fmt(.04+Math.min(.46,v/8),3)+'" data-open="'+key+'">'+btn(fmt(v),'aria-label="'+names[key]+'，第二段 '+fmt(v)+' 秒"')+'</td>';
   }).join('');
   return '<tr><td>'+carriers[k]+'</td><td>'+fmt(t)+'</td>'+menu+'<td>'+fmt(t+next.reduce((s,v)=>s+v,0)/next.length)+'</td><td>'+fmt(t+Math.max(...next))+'</td></tr>';
 }).join('');
 el('extra').innerHTML=wrap('04A  /  FOLLOW-UP','给下一次动作留多少余量？',
 '<p>点击色块回放对应的两段连续动作。色块内是第二段用时，越深用时越长。最右两列含第一段时间，单位为秒。第二站的目标是绕指定机体系轴再转 20°，XYZ 表示沿三分量等大的单位轴。</p>'+
 matrix(['首站策略','首段',...Object.values(directions),'平均合计','最坏合计'],matrixRows,'map')+
 '<div class="boxgrid"><div class="readmore"><h3>在这八个方向中，留 20% 最抗最坏情况</h3><p>放弃全部余量要求，第一段约为 2.23 s，最慢的两段合计约 6.30 s。保留 20% 行程后，首段约 2.52 s，最坏合计约 5.82 s。要求每次复位，最坏合计约 8.17 s。结果是有限样本的比较。</p></div><div><p>余量是每个关节离最近限位的距离除以该轴总行程，再取所有轴的最小值。局部转角指标还考虑当前姿势的动量耦合。二者都不能替代真实的后续轨迹验证。</p><p>复位偏好项为各轴偏离准备姿势的归一化平方和乘以系数。它只影响首站姿势选择。时间未计入每站额外两秒的断控检查。</p><div class="group">'+links('orbit')+'</div></div></div>');
}
function extra(){
 ({omni:omniMore,feedback:feedbackMore,switch:editMore,course:courseMore,boost:boostMore,drop:dropMore,turn:turnMore,chain:chainMore})[view.mode]();
}
function goto(k){
 const mode=Object.keys(sets).find(s=>sets[s].includes(k));if(!mode)return;
 select(mode,k);el('rack').scrollIntoView({behavior:'instant',block:'start'});
}
function dialog(title,html){
 pause();el('modalTitle').textContent=title;el('inner').innerHTML='<div class="dialogBody">'+html+'</div>';el('modal').showModal();el('modal').scrollTop=0;
}
function about(){
 dialog('模型边界与参考资料',`
 <h3>肩部侧喷与全向机动</h3>
 <p>在 O-20 上比较肩部随上臂转动、固定肩架及停用三种配置。机体两侧向外排气，反力向内。背部、小腿和肩部分成六路，每路上限 1 kN，共用 4 kN。每次按世界质心计算合力和力矩。主推进和脚底大喷口在这一组关闭。</p>
 <p>半角 5° 的无限长排气锥与 29 件简化外壳之间要求至少 10 mm。无法确认就禁用。外观装甲只做示意，请切换到力学模型查看计算几何。气源、流量、喷口位置和理想连续节流均属假设，未计管路质量、喷流热损伤、阀门延迟与最短脉冲。耗剂由总冲量和假设比冲 220 s 换算，未减重。</p>
 <h3>O-16 和 O-20 是两套惯性模型</h3>
 <p>依据《THE ORIGIN》RX-78-02 的配置关系搭建。几何尺度取头顶高 18 m。采用前期非对称附加件、左臂盾和右手外载，另测中期型与背负盾。只参照外形和装备位置。关节自由度、传动和极限均为独立工程假设。</p>
 <p>+X 向前，+Y 向左，+Z 向上。O-16 的肩髋各三轴，肘膝各一轴。O-20 拆出双脚，每踝再加俯仰与侧倾。全身处于零重力，基座未驱动。MuJoCo RK4 正向积分，所有电机和喷口关断后检查自由漂移。</p>
 ${DB.custom||document.documentElement.hasAttribute('data-replay-only')?'':'<p><a target="_blank" rel="noopener" href="model/index.html">查看单独的静态外形研究 ↗</a>　静态参考模型不参与仿真。</p>'}
 <h3>借用的量级与假设</h3>
 <p>60 t 总重、43.4 t 本体、1.38 MW 和总推力约 544 kN 借用初代 RX-78-2 作为尺度。盾重 3 t、另一手外载 1.5 t、关节等效惯量 25 kg·m²、比冲 220 s 和质量分配均为假设。三维航线中有三组储箱减重试验。其他试验固定各刚体质量，推进剂按冲量估计。</p>
 <p>普通单轴上限为 100 kN·m、90°/s。高出力为 1 MN·m、360°/s。姿态喷口为四组理想的 1 kN 单元。脚底试验把辅助预算全部分给双脚，关闭小腿与姿态喷口。发动机安装轴角是试验自变量。</p>
 <h3>回放如何解读</h3>
 <p>拟真外观使用独立的工程示意外壳。力学模型直接显示 MuJoCo 几何体，骨架模式显示运动轴及连接关系。姿态、间隙和能量均来自物理仿真。画面在记录帧间插值，以质心为视觉参考。喷流仅标方向，长度不代表实际喷流范围。</p>
 <p>外壳检查采用简化盒、球与胶囊，排除同一刚体以及安装球与自身座孔。脚底组还在固定点火姿势检查半角 5° 内的离散射线，排除喷口安装刚体。未计算热流、柔性变形、碰撞响应和锁扣冲击。用时均为仿真时间，不计离线搜索。对照组会保留没有通过验收的轨迹。</p>
 <p>载荷反馈实验的姿态外环每 40 ms 使用一次延迟观测。噪声试验另加独立高斯角误差，关节内环仍使用实时编码器。图上显示仿真真实角差，含噪声的测量仅供控制器使用。</p>
 ${DB.custom?'':'<p><a href="AMBAC-omni.mp4" target="_blank" rel="noopener">全向机动回放 ↗</a>　<a href="AMBAC-reversal.mp4" target="_blank" rel="noopener">掉头制动回放 ↗</a>　<a href="AMBAC-flight.mp4" target="_blank" rel="noopener">综合试验回放 ↗</a>　<a href="report.html" target="_blank" rel="noopener">技术报告网页版 ↗</a></p>'}
 <h3>可核对的资料</h3>
 <p><a href="https://manual.bandai-hobby.net/pdf/89.pdf#page=1" target="_blank" rel="noopener">万代前期型、中期型与盾牌收纳图</a>　<a href="https://manual.bandai-hobby.net/pdf/623.pdf#page=11" target="_blank" rel="noopener">三视图与比例参考</a>　<a href="https://bandaihobbysite.cn/index/index/detail/id/2401" target="_blank" rel="noopener">官方中文配置说明</a></p>
 <p><a href="https://manual.bandai-hobby.net/pdf/221.pdf#page=2" target="_blank" rel="noopener">初代 RX-78-2 参数</a>　<a href="https://gundamunofficial.com/archive/specscomparison.html" target="_blank" rel="noopener">分组推力的历史资料整理</a>　<a href="https://www.robotic.dlr.de/fileadmin/robotic/lampo/ets7-tokyo.pdf#page=7" target="_blank" rel="noopener">DLR 自由漂浮机械臂资料</a></p>
 `);
}
function planner(){
 const live=document.documentElement.dataset.planner==='1';
 const input=(name,label,def,min,max,step='any')=>'<label>'+label+'<input type="number" name="'+name+'" min="'+min+'" max="'+max+'" step="'+step+'" value="'+def+'" required></label>';
 dialog('自定一个三轴目标',`
   <p>从前期或中期准备姿势开始。目标角按内禀 Z → Y → X 顺序输入，完整姿态包含滚转。终点要求全身停稳并断控检查 2 秒。</p>
   <form id="controls"><div class="fields">
   ${input('yaw','偏航 Z · °',17,-360,360)}${input('pitch','俯仰 Y · °',-21,-360,360)}${input('roll','滚转 X · °',33,-360,360)}
   <label>机型<select name="stage"><option value="early">前期型</option><option value="middle">中期型</option></select></label>
   <label>挂载<select name="carry"><option value="arm">左臂持盾</option><option value="back">背负盾</option><option value="core">躯干配重</option></select></label>
   <label>控制方式<select name="mode"><option value="ambac">纯肢体</option><option value="hybrid">协同</option><option value="jets">仅姿态喷口</option><option value="auto">自动选择</option></select></label>
   ${input('slack','最小余量 %',10,0,40)}${input('cap','扭矩 kN·m',100,1,50000)}${input('rate','转速 °/s',90,1,3600)}
   ${input('fuel','耗剂权重',weights[0],0,100)}${input('work','正功权重',weights[1],0,100)}${input('time','时间权重',weights[2],.001,100)}
   ${input('shield','盾质量 kg',3000,100,7000)}${input('power_kw','总功率 kW · 0 不限',0,0,100000)}${input('pod','每组姿态推力 N',1000,1,100000)}
   </div>
   <label><input type="checkbox" name="reset"> 要求肢体复位</label>　<label><input type="checkbox" name="lock_bends"> 锁住肘和膝</label>
   <p style="margin-top:15px">${live?'本地计算期间可以关闭窗口继续查看样本。成功后新动作加入三轴转向列表。':'当前是离线回放。项目目录下启动 ./start.sh --lab 后打开本页的本机入口即可在网页计算，或复制下面的规划命令。'}</p>
   <div id="command" class="code"></div><div id="notice" role="status"></div>
   <div class="actionsBottom">${!live?'<small>从项目根目录运行</small>':''}<button type="button" id="copy">复制命令</button>${live?'<button class="primary" type="submit">规划并验证</button>':'<a class="primary" href="http://127.0.0.1:8765/results/origin/index.html" target="_blank" rel="noopener">本机入口 ↗</a>'}</div>
   </form>`);
 const form=el('controls'),message=el('notice');
 function params(){
   const data=Object.fromEntries(new FormData(form));
   const o={goal:[+data.yaw,+data.pitch,+data.roll],stage:data.stage,carry:data.carry,mode:data.mode,reserve:data.slack/100,cap:+data.cap,rate:+data.rate,weights:[+data.fuel,+data.work,+data.time],power_kw:+data.power_kw,shield:+data.shield,pod:+data.pod,reset:!!data.reset,lock_bends:!!data.lock_bends};
   el('command').textContent='./.venv/bin/python -m ambac origin --goal '+o.goal.join(' ')+' --stage '+o.stage+' --carry '+o.carry+' --mode '+o.mode+' --reserve '+o.reserve+' --cap '+o.cap+' --rate '+o.rate+' --weights '+o.weights.join(' ')+' --power-kw '+o.power_kw+' --shield '+o.shield+' --pod '+o.pod+(o.reset?' --reset':'')+(o.lock_bends?' --lock-bends':'');
   return o;
 }
 form.oninput=params;params();
 el('copy').onclick=async()=>{try{await navigator.clipboard.writeText(el('command').textContent);message.textContent='命令已复制。'}catch{getSelection().selectAllChildren(el('command'));message.textContent='已选中命令，请复制。'}};
 form.onsubmit=async e=>{
   e.preventDefault();if(!live)return;
   const submit=form.querySelector('button[type=submit]');submit.disabled=true;message.textContent='正在规划关节轨迹并验证停稳…';
   const p=params();
   try{
      const res=await fetch('/origin',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(p)});
      const o=await res.json();if(!res.ok||!o.frames)throw Error(o.error||'求解未完成。');
      const k='live_'+(sets.turn.length+1);R[k]=o;sets.turn.unshift(k);names[k]='自定 · '+p.goal.join(' / ')+'°';
      el('modal').close();goto(k);
   }catch(e){message.classList.add('warning');message.textContent='未通过验证。'+e.message}finally{submit.disabled=false}
 };
}
function bind(){
 el('rack').onclick=e=>{const b=e.target.closest('button[data-mode]');if(b)select(b.dataset.mode,active[b.dataset.mode])};
 el('case').onchange=e=>select(view.mode,e.target.value);
 el('prev').onclick=()=>updateCase(-1);el('next').onclick=()=>updateCase(1);
 el('play').onclick=play;el('zero').onclick=()=>seek(0);
 el('seek').oninput=e=>seek(e.target.value/10000*view.end);
 el('metrics').onclick=e=>{const b=e.target.closest('button');if(b)metric(b.dataset.metric)};
 el('extra').onclick=e=>{
    const phase=e.target.closest('[data-at]');if(phase){seek(+phase.dataset.at);el('rack').scrollIntoView();return}
    const button=e.target.closest('[data-open],[data-key],[data-warm],[data-weights]');
    if(!button)return;
    const d=button.dataset;
    if(d.warm!==undefined){warm=d.warm==='1';boostData()}
    else if(d.weights){weights=d.weights.split(',').map(Number);costTable()}
    else goto(d.open||d.key);
 };
 el('plan').onclick=planner;el('scope').onclick=about;el('about').onclick=about;
 el('modal').onclick=e=>{if(e.target===el('modal'))el('modal').close()};
 el('dismiss').onclick=()=>el('modal').close();
 for(let k of ['trails','labels'])el(k).onclick=()=>{view[k]=!view[k];el(k).setAttribute('aria-pressed',String(view[k]));draw()};
 el('mesh').onclick=()=>{
    const labels={skin:'拟真外观',shells:'力学模型',rods:'骨架'};
    view.mesh=({skin:'shells',shells:'rods',rods:'skin'})[view.mesh];el('mesh').textContent=labels[view.mesh];draw();
 };
 el('camera').onclick=camera;el('refit').onclick=()=>{resetCamera();draw()};
 el('expand').onclick=async()=>{
    let v=el('screen');
    if(document.fullscreenElement){await document.exitFullscreen();return}
    try{await v.requestFullscreen()}catch{v.classList.toggle('expanded')}
 };
 let from;
 const canvas=el('space'),plot=el('plot');
 canvas.onpointerdown=e=>{from={x:e.clientX,y:e.clientY,az:view.az,e:view.elev};canvas.setPointerCapture(e.pointerId)};
 canvas.onpointermove=e=>{if(!from)return;view.az=from.az+(e.clientX-from.x)*.36;view.elev=clamp(from.e+(e.clientY-from.y)*.38,-88,89);el('camera').lastElementChild.textContent='自由';draw()};
 canvas.onpointerup=canvas.onpointercancel=canvas.onlostpointercapture=()=>from=null;
 canvas.onwheel=e=>{e.preventDefault();view.zoom=clamp(view.zoom*Math.exp(-e.deltaY*.001),.5,3.5);draw()};
 plot.onpointerdown=e=>{plot.setPointerCapture(e.pointerId);seek(view.pickTime(e.offsetX))};
 plot.onpointermove=e=>{if(plot.hasPointerCapture(e.pointerId))seek(view.pickTime(e.offsetX))};
 window.addEventListener('keydown',e=>{
    if(el('modal').open||/INPUT|SELECT|TEXTAREA|BUTTON/.test(e.target.tagName))return;
    if(e.code==='Space'){e.preventDefault();play()}
    if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();seek(view.time+(e.key==='ArrowLeft'?-1:1)*view.end/100)}
    if(e.key==='Escape')el('screen').classList.remove('expanded');
 });
 document.addEventListener('visibilitychange',()=>{if(document.hidden)pause()});
 el('export').onclick=()=>{
    const labels='t_s,x_m,y_m,z_m,qw,qx,qy,qz,L_arm_pitch_rad,L_arm_spread_rad,L_arm_twist_rad,L_elbow_rad,R_arm_pitch_rad,R_arm_spread_rad,R_arm_twist_rad,R_elbow_rad,L_hip_pitch_rad,L_hip_spread_rad,L_hip_twist_rad,L_knee_rad,R_hip_pitch_rad,R_hip_spread_rad,R_hip_twist_rad,R_knee_rad,wx_deg_s,wy_deg_s,wz_deg_s,COM_speed_m_s,positive_kJ,propellant_kg,power_kW,H_magnitude_kNms,COM_x,COM_y,COM_z,plate_gap_m,plate_x,plate_y,plate_z,plate_qw,plate_qx,plate_qy,plate_qz,F1x_N,F1y_N,F1z_N,F2x_N,F2y_N,F2z_N,F3x_N,F3y_N,F3z_N,F4x_N,F4y_N,F4z_N,L_ankle_roll_rad,L_ankle_pitch_rad,R_ankle_roll_rad,R_ankle_pitch_rad';
    const rcs=view.mode==='omni',extra=view.mode==='course'||rcs,logged=view.mode==='feedback';
    let csv=[labels+(rcs?omniColumns():extra?',vx_m_s,vy_m_s,vz_m_s,mass_kg':logged?',error_deg':''),
      ...view.record.frames.map((f,i)=>f.concat(Array((rcs?view.record.frames[0].length:extra?63:59)-f.length).fill(0),logged?[view.record.errors[i]]:[]).join(','))].join('\n');
    const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([csv],{type:'text/csv'}));a.download='AMBAC_'+view.id+'.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),3000);
 };
}
function route(){
 const [mode,id]=decodeURIComponent(location.hash.slice(1)).split('/');
 if(Object.hasOwn(sets,mode)&&sets[mode].includes(id))select(mode,id);else select(view.mode,active[view.mode]);
}
bind();route();
const ro=new ResizeObserver(()=>{if(view.record)draw()});ro.observe(el('space'));ro.observe(el('plot'));
window.addEventListener('hashchange',route);
