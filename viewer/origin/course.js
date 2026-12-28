// Executed after draw.js and before app initialization. All tracks are
// projections of measured centers, with the same time base as the main view.
const phaseName={deploy:'预摆',accelerate:'加速点火',redirect:'第一次换向',divert:'侧向点火',reverse:'第二次换向',brake:'制动点火',settle:'三轴停姿'};
const courseNames={
 tank_adapt:'减重后重新规划',tank_balance:'减重后只配平喷口',tank_blind:'减重后复用满载指令',
 route_fast:'时间优先，滚转自由',route_fixed:'保持最短转角',route_thrifty:'兼顾时间与耗剂',
 route_trade:'时间、正功与耗剂等权',route_limited:'高出力，限制总功率',route_heavy:'高出力，放宽功率',
 route_fast_closed:'时间优先，肢体复位',route_flat:'同一轨迹，均匀定时',route_same_trade:'同一轨迹，节能定时',
 route_quick90:'三次快速屈膝',route_near90:'三次近似平行',route_full90:'三次严格平行',
 route_trade_closed:'等权，肢体复位',route_thrifty_closed:'兼顾耗剂，肢体复位',
 route_heavy_closed:'高出力，肢体复位',route_limited_closed:'高出力，限功率并复位',
};
function courseInfo(r){
 const id=view.id,s=r.stats;
 const desc={
   tank_adapt:'先沿 +X 加速到 5 m/s，再转向左上方，制动后停在指定三轴姿态。随推进剂消耗更新惯量、喷口推力和肢体路径。',
   tank_balance:'随储箱减重调整点火时长和推力分配。继续沿用满载时的关节曲线，检查机身朝向与速度能否同时达标。',
   tank_blind:'让储箱实际变轻，仍按满载时的关节曲线、油门和点火时间飞行。喷口合力逐渐偏离质心，机身在断控后仍会自旋。',
   route_fast:'起步时允许脚底喷口偏转，换向和制动时让四组喷口平行。两次转身都可绕合力轴自由滚转，最终停姿锁定三轴。',
   route_flat:'与时间优先方案沿同一条关节曲线运动，只将每段的路径参数改为随时间均匀变化。路径参数匀速并不要求电机匀速。',
   route_same_trade:'保持时间优先方案的空间路径，重新优化关节快慢，给机械正功和时间相同的归一化权重。',
   route_fixed:'两次推力换向各选机身最短转角，不允许绕目标推力轴额外滚转。最终停姿与自由滚转组相同。',
 };
 const label=s.tank?'储箱减重　/　每次点火 24 段':(s.reset?'强制复位':'终点留 15% 行程')+'　/　恒质量';
 const bad=s.end_speed_m_s>.001||s.hold_error_deg>.001;
 setInfo(courseNames[id],desc[id]||'三次点火依次达到 (5, 0, 0)、(0, 4, 3)、(0, 0, 0) m/s。每次点火之间只用肢体转向，最后停在 ZYX (17°, −21°, 33°)。',label+(bad?'　/　未达标':''),
   [['总用时',fmt(s.total_s),'s'],['零推力转向',fmt(s.total_s-s.burn_s),'s'],['推进剂',fmt(s.propellant_kg),'kg'],['关节正功',fmt(s.work_J/1e6,3),'MJ']],
   {'停姿角差，断控 2 s 后':sci(s.hold_error_deg)+' °','剩余平移速度':sci(s.end_speed_m_s)+' m/s','剩余角速度':sci(s.hold_omega_deg_s)+' °/s','关节峰值正功率':fmt(s.peak_power_W/1e6,3)+' MW'},bad);
}
function track(f){
 const canvas=el('track');if(!canvas||view.mode!=='course')return;
 const [g,w,h]=surface(canvas);if(!w||!h)return;
 const pts=view.record.frames;
 // The +X and (0,.8,.6) axes span the commanded transfer plane.
 const place=a=>[a[32]-pts[0][32],.8*(a[33]-pts[0][33])+.6*(a[34]-pts[0][34])];
 const points=pts.map(place),size=Math.min((w-76)/Math.max(...points.map(p=>p[0]),1),(h-66)/Math.max(...points.map(p=>p[1]),1));
 const dx=(w-points.at(-1)[0]*size)*.5,dy=h-38;
 const map=p=>[dx+size*p[0],dy-size*p[1]];
 g.font='11px monospace';g.lineWidth=1;g.textAlign='center';g.fillStyle=dim;
 for(let i=0;i<20;i++){
   const step=10*Math.max(1,Math.ceil(3.5/size));
   const x=dx+i*size*step,y=dy-i*size*step;
   if(x<w-12){line(g,[x,19],[x,dy],'#2c3b43');g.fillText(i*step+'',x,dy+16)}
   if(y>15){line(g,[dx,y],[w-14,y],'#2c3b43');g.fillText(i*step+'',dx-15,y+4)}
 }
 g.textAlign='right';g.fillStyle=pale;g.fillText('+X / m',w-11,h-5);g.textAlign='left';g.fillText('0.8 Y + 0.6 Z / m',10,12);
 const stage=view.record.stages;
 for(let i=1;i<points.length;i++){
   const p=map(points[i-1]),q=map(points[i]);
   let t=pts[i-1][0],color=norm(pts[i-1].slice(43,55))>1?gold:aqua;
   line(g,p,q,t>f[0]?color+'66':color,3);
 }
 for(let j of [0,2,4,6]){
   const p=map(place(sample(stage[j].start_s)));dot2(g,p,3.25,'#101820',1.5,pale);
 }
 const p=map(place(f));dot2(g,p,5,'white',2,'#071521');
 const delta=[f[59],-.8*f[60]-.6*f[61]];
 if(norm(delta)>.055)arrow(g,p,add(p,mul(delta,4.8)),gold,1.8);
 const x=place(f),z=-.6*(f[33]-pts[0][33])+.8*(f[34]-pts[0][34]);
 el('offplane').textContent='X '+fmt(x[0],1)+' m　Y '+fmt(f[33]-pts[0][33],1)+' m　Z '+fmt(f[34]-pts[0][34],1)+' m　离面 '+fmt(z,3)+' m';
 const j=stage.findIndex(a=>f[0]<a.end_s);
 document.querySelectorAll('[data-stage]').forEach(b=>b.classList.toggle('lit',+b.dataset.stage===j));
}
function courseMore(){
 const r=view.record,s=r.stats;
 const sequence=r.stages.map((a,i)=>'<tr data-stage="'+i+'"><td>'+btn('0'+(i+1)+'  '+phaseName[a.name],'data-at="'+(a.start_s+.5*a.duration_s)+'"')+'</td><td>'+fmt(a.duration_s)+'</td><td>'+a.velocity_m_s.map(v=>fmt(Math.abs(v)<.005?0:v,2)).join('　')+'</td><td>'+fmt(a.positive_work_J/1e3,1)+'</td><td>'+fmt(a.propellant_kg,2)+'</td></tr>').join('');
 const table=matrix(['阶段','秒','末速度 X / Y / Z 　m/s','正功 kJ','耗剂 kg'],sequence);
 const tank=matrix(['控制方式','时间 s','推进剂 kg','余速 m/s','角速度 °/s','停姿角差 °'],['tank_blind','tank_balance','tank_adapt'].map(k=>{
    const a=stats(k);return row(k,[names[k],fmt(a.total_s,3),fmt(a.propellant_kg,3),sci(a.end_speed_m_s),sci(a.hold_omega_deg_s),sci(a.hold_error_deg)]);
 }).join(''));
 const strategies=matrix(['方案','时间 s','合计点火 s','耗剂 kg','关节正功 MJ','峰值 MW','余量','最小间隙 cm'],sets.course.filter(k=>k.startsWith('route_')).map(k=>{
    const a=stats(k);return row(k,[names[k],fmt(a.total_s),fmt(a.burn_s),fmt(a.propellant_kg,3),fmt(a.work_J/1e6,3),fmt(a.peak_power_W/1e6,3),pct(a.slack_fraction),fmt(a.clearance_m*100,1)]);
 }).join(''));
 el('extra').innerHTML=wrap('00A  /  FLIGHT PATH','航向改变 90°，推力方向要转 135°',
 '<p>先向前飞，再向左上方飞。第二次点火要同时抵消原速度和建立新速度，所需 Δv 为 (−5, 4, 3) m/s。最后一次点火制动，关节再把机身转至 ZYX (17°, −21°, 33°)。所有阶段在同一个自由基座上连续积分。</p>'+
 '<div class="routeGrid"><div class="plotbox"><canvas id="track" aria-label="轨迹在目标航线平面上的投影"></canvas><div id="offplane"></div></div><div>'+table+'</div></div>'+
 '<p>点阶段名称跳至对应时刻。平面图显示系统质心的位移，青色为无推力运动，橙色为点火。图中只约束速度与最终朝向，没有指定终点位置。总用时不含最后 2 秒断控检查。</p>')+
 wrap('00B  /  MASS CHANGE','消耗约 473 kg 推进剂，原先的动作还能用吗？',
 '<p>起飞质量 60 t，推进剂从背包储箱扣除。三个对照都使用平行喷口与同一套关节起止角。第一行沿用恒质量方案，第二行更新油门和燃烧时间，第三行再按剩余质量与实测姿态修正关节路径。</p>'+tank+
 '<p>质量变化按每次点火 24 个中点区间近似。储箱减重会移动质心并改变惯量，推进剂离机带走自身随动动量。喷口配平能消除外力矩，无法单独纠正肢体引起的累计转角偏差。假设知道剩余燃料量和质量分布，未模拟晃动与喷口延迟。</p>')+
 wrap('00C  /  CONTROL TRADE-OFF','同一速度任务，不同的时间和能耗',
 '<p>为单独比较控制策略，下表把质量固定在 60 t，推进剂按冲量与 220 s 比冲估算。第一段和最后一段允许不同构型，三次点火必须停稳关节。点表格可以回放各个实测方案。</p>'+strategies+
 '<p>在恒质量、无侧向浪费时，速度增量之和约为 17.07 m/s，对应推进剂下界 474.754 kg。高出力把单轴限制提高到 1 MN·m 和 360°/s，限功率组额外要求合计正功率不超过 1.38 MW。结果只代表这批候选和硬件假设。</p>');
}
