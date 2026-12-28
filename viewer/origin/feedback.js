// The 16-axis outer loop samples delayed orientations at 25 Hz.
// The error plot uses the measured angular channel before pose rounding.
const loadNames={
 rated:'标称装载',light:'左盾 1.5 t',heavy:'左盾 4.5 t',tool:'右臂 2.7 t',
 pack:'背包储备 5.8 t',shins:'余载 60% 分到小腿',arms:'四肢结构增重 12%',core:'四肢结构减重 12%',actual:'混合装载 61.25 t'
};
const loadTag=s=>s.shield_kg?'左盾 '+s.shield_kg+' kg':loadNames[s.load];
const feedbackAxes={x:'X',y:'Y',z:'Z',diag:'(1, −1, 1)',back:'(−1, 1, −1)',skew:'(−2, −3, 1)'};
function feedbackName(s){
 if(s.shield_kg)return loadTag(s)+' · '+(s.feedback?s.delay_ms+' ms / '+s.offset_deg+'°':'原指令');
 let action=!s.feedback?'原指令':s.noise_deg?(s.average?'噪声 · 合并预测':'噪声 · 单次预测'):s.offset_deg?'改向 3°':'反馈';
 return loadNames[s.load]+' · '+action;
}
function angleText(v){
 return v>=.1?fmt(v,2):v>=.001?fmt(v,5):v===0?'0':v.toExponential(2);
}
function feedbackAngle(r,t){
 const f=r.frames,e=r.errors;
 let a=0,b=f.length-1;
 while(b-a>1){let m=(a+b)>>1;if(f[m][0]>t)b=m;else a=m}
 if(f[b][0]<=t)return e[b];
 if(r.stats.offset_deg&&f[b][0]===1.12&&t<1.12)return e[a];
 return e[a]+(e[b]-e[a])*clamp((t-f[a][0])/(f[b][0]-f[a][0]),0,1);
}
function feedbackInfo(r){
 const s=r.stats;
 el('caseid').textContent='O-16   /   '+s.load.toUpperCase()+'   /   '+(s.feedback?'25 Hz':'OPEN');
 let title=s.feedback?s.offset_deg?'带载途中改向':'边转向，边修正':'照原指令执行';
 let copy=s.feedback?'测量延迟 '+s.delay_ms+' ms，40 ms 后开始修正。':'仅关节内环工作，按标称惯量驱动，机身姿态不参与修正。';
 if(s.offset_deg)copy+='在 1.12 s 绕 '+feedbackAxes[s.axis]+' 追加 '+s.offset_deg+'°。';
 if(s.noise_deg&&s.feedback){
   title=s.average?'合并五次预测':'只用当次预测';
   copy+='各轴观测噪声 σ = '+s.noise_deg+'°。';
 }
 const label=(!s.valid?'未通过物理检查':s.arrived?'通过停稳检查':'角差超过 0.001°')+'　/　'+loadTag(s);
 setInfo(title,copy,label,[
   ['断控最大角差',angleText(s.hold_error_deg),'°'],['机动用时',fmt(s.duration_s),'s'],
   ['推进剂',fmt(s.propellant_kg,0),'kg'],['关节正功',fmt(s.positive_work_J/1000,1),'kJ']],
   {'断控残余角速率':sci(s.hold_omega_deg_s)+' °/s','最小行程余量':pct(s.reserve,1),
    '峰值扭矩':fmt(s.requested_torque_Nm/1000,2)+' kN·m','最小包络间隙':fmt(s.min_clearance_m*100,2)+' cm'},!s.arrived);
}
function feedbackMore(){
 const a=DB.tracking,b=DB.timing,c=view.record.stats;
 const table=Object.keys(loadNames).map(k=>{
   const cases=['blind_'+k+'_80_800','track_'+k+'_80_800','track_'+k+'_80_800_diag3'];
   const cells=cases.map(id=>{
      const s=stats(id);
      return '<td class="heat '+(view.id===id?'active':'')+'" style="--heat:'+(s.arrived ? .14 : .02)+'" data-open="'+id+'">'+
          btn(angleText(s.hold_error_deg),'aria-label="'+names[id]+'，角差 '+angleText(s.hold_error_deg)+' 度"')+'</td>';
   }).join('');
   return '<tr><td>'+loadNames[k]+'</td>'+cells+'</tr>';
 }).join('');
 const timing=a.timing.map(s=>row(null,[s.delay_ms+' ms',s.extra_ms+' ms',s.passed+' / '+s.count,angleText(s.worst_deg)])).join('');
 const noiseKeys=DB.feedback.filter(k=>stats(k).noise_deg);
 const noise=noiseKeys.map(k=>{
   const s=stats(k),sample=s.average?a.averaged:a.raw;
   return row(k,[s.average?'合并五次预测':'单次预测',angleText(s.hold_error_deg),angleText(sample.median_deg),angleText(sample.p95_deg),sample.passed+' / '+sample.count,sample.within_01+' / '+sample.count]);
 }).join('');
 el('extra').innerHTML=wrap('06A  /  DELAYED FEEDBACK','不知道实际载荷，还能停准吗？',
  '<div class="quickEdit">'+btn('自定载荷与延迟','id="makeTracking" class="primary"')+btn('定位原动作终点','data-at="3.2"')+btn('查看断控状态','data-at="'+fmt(c.duration_s)+'"')+'</div>'+
  (c.shield_kg?'<p>当前自定义样本　'+loadTag(c)+'，修正时间 '+c.extra_ms+' ms，随机种子 '+c.seed+'。以下表格展示固定试验组。</p>':'')+
  '<div class="boxgrid"><div><p>点击表中角差回放。前两列目标相同，第三列在 1.12 s 追加斜轴 3°。单位为度，取断控 2 s 内的最大值。</p>'+
  matrix(['实际装载','原指令','反馈','反馈并改向'],table,'map feedbackTable')+'</div><div>'+
  '<h3>每 40 毫秒更新一次</h3><p>控制器只用标称质量。姿态外环读取延迟 80 ms 的观测，以已发指令预测最终朝向。修正从下一个控制周期开始。关节内环连续读取编码器。</p>'+
  '<p>原动作长 3.20 s，另给 0.80 s 修正和 0.32 s 电机收敛时间。关节指令连续，基座无驱动。曲线使用原始角差，对数刻度最低显示 1e−7°。</p>'+
  '<h3>积分步长减半复查</h3><p>'+a.refined.count+' 组不重复的无噪声闭环动作中，'+a.refined.passed+' 组通过。样本包括 24 组随机载荷。长延迟和带噪声的挑战另列。</p>'+
  '<p>单进程抽测 '+b.count+' 次外环更新，中位 '+fmt(b.median_ms)+' ms，最慢 '+fmt(b.max_ms)+' ms。这里仅计外环计算，未验证硬实时性。</p></div></div>')+
  wrap('06B  /  LATENCY','测量来晚了，给动作多留多久？',
   '<div class="boxgrid"><div>'+matrix(['测量延迟','修正时间','达标数','最大角差 °'],timing)+'</div>'+
   '<div><h3>同样的九种装载</h3><p>所有行都要求沿斜轴改向 3°，包含 40 ms 计算周期和 320 ms 末段收敛。验收要求断控时角差不超过 0.001°，同时检查驱动、余量和外壳间隙。</p>'+
   '<p>测量延迟越长，最后一次可用的观测越早。留出修正时间，让控制器有机会测到前几次修正后的朝向。</p></div></div>')+
   wrap('06C  /  SENSOR NOISE','姿态测量含噪声时',
    '<p>每轴独立高斯噪声的标准差为 0.005°。点击策略可对比同一组左盾 4.5 吨的轨迹。统计列为九种载荷各六组配对随机序列，角差单位为度。</p>'+
    matrix(['修正策略','回放样例','中位角差','95 分位','≤ 0.001°','≤ 0.01°'],noise)+
    '<p>将最近五个终点预测统一到同一组已发指令下再取均值，'+a.improved_pairs+' / '+a.raw.count+' 组角差减小。0.01° 仅用于展示误差分布，正式验收仍按 0.001° 执行。</p>');
 el('makeTracking').onclick=feedbackForm;
}
function feedbackForm(){
 const s=view.record.stats,local=document.documentElement.dataset.planner==='1';
 const input=(name,tag,value,min,max,step='any')=>'<label>'+tag+'<input type="number" name="'+name+'" min="'+min+'" max="'+max+'" step="'+step+'" value="'+value+'" required></label>';
 dialog('自定载荷与测量延迟',`
 <p>保持总质量 60 吨，左臂盾重的变化由储备配平。控制器始终按盾重 3 吨规划。调整测量延迟、噪声和修正时间，检验实际停姿。全程关闭喷口。</p>
 <form id="feedbackForm"><div class="fields">
 ${input('shield','实际盾重 kg',s.shield_kg||view.record.layout.shield,100,7000)}
 ${input('delay_ms','观测延迟 ms',s.delay_ms,0,2000,40)}
 ${input('extra_ms','末段修正时间 ms',s.extra_ms,0,8000,40)}
 ${input('noise_deg','每轴姿态噪声 σ · °',s.noise_deg,0,1)}
 ${input('seed','噪声种子',s.seed,0,2147483647,1)}
 ${input('offset_deg','1.12 s 时改向 °',s.offset_deg,0,30)}
 <label class="wide">改向轴<select name="axis">${choose(Object.keys(feedbackAxes),s.axis,k=>feedbackAxes[k])}</select></label>
 <label>控制方式<select name="controller">${choose(['track','avg','blind'],!s.feedback?'blind':s.average?'avg':'track',k=>({track:'单次预测',avg:'末段合并五次预测',blind:'关闭姿态反馈'})[k])}</select></label>
 </div>
 <p>原动作 3.20 秒，另加末段修正时间和 0.32 秒关节收敛。每 40 ms 更新一次，新指令从下一周期开始。关闭姿态反馈可做原目标对照。大幅改向可能超出约束。</p>
 <div class="code" id="trackCommand"></div><div id="trackNotice" role="status"></div>
 <div class="actionsBottom"><button type="button" id="copyTracking">复制命令</button>
 ${local?'<button type="submit" class="primary">运行并检查</button>':'<a class="primary" href="http://127.0.0.1:8765/results/origin/index.html#feedback/track_heavy_80_800_diag3">打开本机服务</a>'}</div>
 ${local?'':'<p>当前是离线预览。可在项目根目录执行上方命令，或运行 ./start.sh --lab 启用网页求解。</p>'}
 </form>`);
 const form=el('feedbackForm'),notice=el('trackNotice');
 function build(){
   const u=form.elements,enabled=u.controller.value!=='blind';
   for(const key of ['noise_deg','seed','offset_deg','axis','delay_ms'])u[key].disabled=!enabled;
   const a={shield:+u.shield.value,delay_ms:enabled?+u.delay_ms.value:0,extra_ms:+u.extra_ms.value,
      axis:u.axis.value,offset_deg:enabled?+u.offset_deg.value:0,noise_deg:enabled?+u.noise_deg.value:0,
      seed:enabled?+u.seed.value:0,feedback:enabled,average:u.controller.value==='avg'};
   el('trackCommand').textContent='OPENBLAS_NUM_THREADS=1 .venv/bin/python -m ambac.tracking --shield '+a.shield+
     ' --delay-ms '+a.delay_ms+' --extra-ms '+a.extra_ms+(enabled?' --axis '+a.axis+' --offset-deg '+a.offset_deg+
     ' --noise-deg '+a.noise_deg+' --seed '+a.seed+(a.average?' --average':''):' --blind')+' --html';
   return a;
 }
 form.oninput=build;build();
 el('copyTracking').onclick=async()=>{
    try{await navigator.clipboard.writeText(el('trackCommand').textContent);notice.textContent='命令已复制。'}
    catch{getSelection().selectAllChildren(el('trackCommand'));notice.textContent='已选中命令，可按 Ctrl+C 复制。'}
 };
 form.onsubmit=async e=>{
   e.preventDefault();if(!local)return;
   const params=build(),submit=form.querySelector('button[type=submit]');
   submit.disabled=true;notice.textContent='正在运行带延迟的姿态控制，随后断控两秒…';
   try{
      const res=await fetch('/tracking',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(params)});
      const data=await res.json();if(!res.ok||!data.frames)throw Error(data.error||'未返回姿态记录。');
      const id='observed_'+(sets.feedback.length+1);
      R[id]=data;sets.feedback.unshift(id);names[id]=feedbackName(data.stats)+' · '+(sets.feedback.length-DB.feedback.length);
      if(form.isConnected)el('modal').close();
      goto(id);
   }catch(e){notice.textContent='本次试验未通过。'+e.message}finally{submit.disabled=false}
 };
}
