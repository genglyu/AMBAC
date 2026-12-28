const editAxis={x:'绕 X',y:'绕 Y',z:'绕 Z',diag:'斜轴 A',back:'斜轴 B',skew:'斜轴 C'};
const editMethods={tail:'改写剩余动作',overlap:'叠加关节修正',curve:'关节曲线重规划',wait:'原动作结束后再转'};
const editLevels=[15,35,55,75,90],editAngles=[1,3,6,12];
const editVariants=['diag_3_35_95','diag_3_35_75','diag_3_35_0','wait_diag_3','diag_6_35_95','diag_6_35_75','diag_6_35_0','wait_diag_6'];
const shortStrategy=s=>s.share===0?'关节路径不变，喷口修正':s.share==null?'先停后转':s.share===1?'纯肢体改向':'肢体 '+pct(s.share)+'，喷口补差';
const editKey=(axis,angle,fraction)=>'edit_'+axis+'_'+angle+'_'+fraction;
function editInfo(r){
 const s=r.stats;
 const shift=s.angle_deg+'°',tag=(editAxis[s.axis]||"自定义轴")+' '+shift+'　/　'+pct(s.switch_fraction)+' 时切换';
 let title=editMethods[r.method];
 let copy='原定动作长 '+fmt(s.nominal_s)+' s。第 '+fmt(s.switch_s)+' 秒收到新目标，躯干和关节都还在转动。保持关节位置、速度和加速度连续，把终点再偏转 '+shift+'。';
 if(s.share<1){
    title=shortStrategy(s);
    copy=s.share===0?'保持原来的关节空间路径，用姿态喷口修正目标。重新分配后段时间，使每组喷口的力不超过 1 kN。':'关节先承担目标角偏移的 '+pct(s.share)+'，剩余误差由姿态喷口补齐。喷口同时满足合力为零和关机时净角动量回零。';
 }
 if(r.method==='wait')copy='收到新目标后继续按原指令运动，等 3.20 s 时全身停住，再用肢体完成第二段转向。两段之间直接交接物理状态。';
 const ref=DB.edits.find(a=>a.request===s.axis+'_'+s.angle_deg+'_'+Math.round(s.switch_fraction*100));
 setInfo(title,copy,tag,
  [['总用时',fmt(s.total_s,3),'s'],['延长',fmt(s.extra_s,3),'s'],['推进剂',fmt(s.propellant_kg,3),'kg'],['关节正功',fmt(s.work_J/1000,1),'kJ']],
  {...(ref?{'先停后转总用时':fmt(ref.wait_s,3)+' s'}:{'归一化损失 J':fmt(s.loss,4)}),'终点最小行程余量':pct(s.reserve,1),'断控最大角差':sci(s.hold_error_deg)+' °','最小采样间隙':fmt(s.clearance_m*100,2)+' cm'});
}
let correctionMetric='time';
function editTable(){
 const current=view.record.stats;
 const matrixRows=Object.entries(editAxis).map(([k,name])=>{
    const body=editAngles.map((a,j)=>{
       const cell=editLevels.map(f=>{
          const key=editKey(k,a,f),r=stats(key);
          const tag=correctionMetric==='time'?r.extra_s:correctionMetric==='work'?r.work_J/1000:r.reserve*100;
          const heat=correctionMetric==='time'?Math.min(1,r.extra_s/2):correctionMetric==='work'?Math.min(1,tag/500):Math.min(1,tag/24);
          return '<td data-open="'+key+'" class="heat '+(key===view.id?'active':'')+'" style="--heat:'+(heat*.46+.045)+'">'+btn(fmt(tag,correctionMetric==='time'?2:1),'aria-label="'+names[key]+'"')+'</td>';
       }).join('');
       return '<tr class="'+(j===0?'edge':'')+'"><td>'+(j===0?name:'')+'</td><td>'+a+'°</td>'+cell+'</tr>';
    }).join('');
    return body;
 }).join('');
 el('editGrid').innerHTML=matrix(['机体系','偏角',...editLevels.map(k=>k+'%')],matrixRows,'map');
 document.querySelectorAll('[data-column]').forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.column===correctionMetric)));
 const selectAxis=el('editAxis');
 if(selectAxis&&current.axis!=='custom')selectAxis.value=current.axis;
}
function editMore(){
 const a=view.record.stats,info=DB.retarget;
 const list=editAngles.slice(1,3).map(angle=>{
    const set=[editKey('diag',angle,35),...editVariants.filter(key=>key.startsWith('diag_'+angle+'_35')||key==='wait_diag_'+angle).map(k=>'edit_'+k)];
    return set.map(k=>{
        const s=stats(k);
        return row(k,[angle+'°　'+shortStrategy(s),fmt(s.total_s,3),fmt(s.propellant_kg,3),fmt(s.work_J/1000,1),fmt(s.peak_force_N,0),pct(s.reserve,1)]);
    }).join('');
 }).join('');
 const chooseNow='<div class="quickEdit"><label>改向轴<select id="editAxis">'+choose(Object.keys(editAxis),a.axis,k=>editAxis[k])+'</select></label>'+
    '<label>改向角度<select id="editAngle">'+choose(editAngles,a.angle_deg,k=>k+'°')+'</select></label>'+
    '<label>收到指令<select id="editLevel">'+choose(editLevels,Math.round(a.switch_fraction*100),k=>k+'% · '+fmt(.032*k)+' s')+'</select></label>'+btn('定位指令时刻','id="editJump"')+btn('自定途中改向','id="makeSwitch" class="primary"')+'</div>';
 el('extra').innerHTML=wrap('05A  /  REDIRECTION','动作还没做完，目标就变了',
 (view.record.custom_axis?'<div class="readmore">自定转轴 ('+view.record.custom_axis.map(x=>fmt(x,4)).join(', ')+')，动作时长 '+fmt(a.nominal_s)+' s。下表显示标准试验。</div>':'')+'<p>先计划 3.20 秒转到 ZYX (17°, −21°, 33°)，收到改向指令后，在原目标机体系上追加一次轴角旋转。指令到达之前的运动保持不变。目标虚线和角差曲线在同一个时刻切换。</p>'+chooseNow+
 '<div class="boxgrid"><div><div class="group">'+btn('延长时间 s','data-column="time"')+btn('关节正功 kJ','data-column="work"')+btn('关节余量 %','data-column="room"')+'</div><div id="editGrid"></div></div>'+
 '<div><h3>点击表格，回放任意一条已验证的动作</h3><p>列是原动作已过去的百分比。行是改向角和方向。斜轴 A、B、C 分别与 (1, −1, 1)、(−1, 1, −1)、(−2, −3, 1) 平行。</p>'+
 '<div class="readmore"><h3>'+info.verified+' / '+info.requests+' 项纯肢体修正通过</h3><p>'+info.before_deadline+' 项保住原截止时间，'+info.faster_than_wait+' 项比先停后转更快。余下请求有时适合先停再修正。表内只比较实际搜索过的动作。</p></div>'+
 '<p>先尝试改变未完成路径的终点。时间太紧时，让修正动作和原动作重叠，必要时允许肘膝先绕过障碍，再靠近最终角度。</p>'+
 '<p>原动作特意留出了速度和扭矩余量。所有入选指令都从相同的前段状态分叉。关节正功含切换之前的部分。动作时间不计规划耗时，未模拟通信延迟。</p>'+
 '<p>各轴扭矩上限 100 kN·m，速度上限 90°/s。手臂、腿和盾的最小采样间隙为 '+fmt(info.clearance_m*100,2)+' cm。对控制曲线按速度界加密检查后，剩余段包络间隙下界为 '+fmt(info.tail_bound_m*100,2)+' cm。</p></div></div>')+
 wrap('05B  /  RCS ASSIST','把多少角度留给姿态喷口？','<p>同样在第 1.12 秒，沿斜轴 A 改向。比例代表由肢体负责的目标角偏移。每组姿态喷口最大推力 1 kN，四组配合提供纯力偶。另有先停后转作为对照。</p>'+
 matrix(['角度 / 策略','总用时 s','推进剂 kg','正功 kJ','单组峰值 N','余量'],list)+
 '<p>在这次参数扫描里，有 '+info.faster_with_rcs+' 个目标的协同样本比所选纯肢体动作至少快 1 毫秒。单轴力矩、剩余时间和喷口供给上限都会影响结果。</p>');
 editTable();
 for(let b of document.querySelectorAll('[data-column]'))b.onclick=()=>{correctionMetric=b.dataset.column;editTable()};
 for(let key of ['editAxis','editAngle','editLevel'])el(key).onchange=()=>goto(editKey(el('editAxis').value,+el('editAngle').value,+el('editLevel').value));
 el('makeSwitch').onclick=switchForm;
 el('editJump').onclick=()=>{seek(a.switch_s);el('rack').scrollIntoView()};
}
function switchForm(){
 const local=document.documentElement.dataset.planner==='1',s=view.record.stats;
 const field=(name,label,v,min,max)=>'<label>'+label+'<input required type="number" name="'+name+'" step="any" value="'+v+'" min="'+min+'" max="'+max+'"></label>';
 const u=view.record.custom_axis||({x:[1,0,0],y:[0,1,0],z:[0,0,1],diag:[1,-1,1],back:[-1,1,-1],skew:[-2,-3,1]})[s.axis];
 dialog('自定途中改向',`
 <p>以 ZYX (17°, −21°, 33°) 为原目标，在原目标机体系中绕指定轴追加一次转动。轴向量会自动归一化。沿用持盾机体、100 kN·m、90°/s 和 10% 末端行程余量要求。</p>
 <form id="editForm"><div class="fields">
 ${u.map((x,i)=>field('axis'+i,'轴向量 '+('XYZ'[i]),+x.toFixed(7),-1000,1000)).join('')}
 ${field('angle','追加转角 °',s.angle_deg,.001,180)}
 ${field('switch','切换进度 %',s.switch_fraction*100,2,98)}
 ${field('nominal','原计划时长 s',s.nominal_s,2.52,30)}
 ${field('fuel','耗剂权重',1,0,100)}${field('work','正功权重',1,0,100)}${field('time','时间权重',1,.001,100)}
 <label class="wide">控制方式<select name="mode"><option value="ambac">纯肢体</option><option value="auto">自动比较</option><option value="hybrid">协同</option><option value="jets">原关节路径 + 姿态喷口</option></select></label>
 </div>
 <p>${local?'本机将从切换时刻的实际状态求解并验证。计算可能比动作本身更久，结果不会自动写入磁盘。':'当前是离线回放。要在本机求解，请在项目目录执行 ./start.sh --lab，或复制下方命令。'}</p>
 <div class="code" id="switchCommand"></div><div id="editNotice" role="status"></div>
 <div class="actionsBottom"><button type="button" id="copySwitch">复制命令</button>${local?'<button type="submit" class="primary">规划并验证</button>':'<a class="primary" href="http://127.0.0.1:8765/results/origin/index.html#switch/edit_diag_3_35" target="_blank" rel="noopener">本机入口 ↗</a>'}</div></form>`);
 const form=el('editForm'),note=el('editNotice');
 function build(){
   const a=Object.fromEntries(new FormData(form)),p={axis:[+a.axis0,+a.axis1,+a.axis2],angle:+a.angle,switch:+a.switch/100,nominal:+a.nominal,weights:[+a.fuel,+a.work,+a.time],mode:a.mode};
   el('switchCommand').textContent='OPENBLAS_NUM_THREADS=1 .venv/bin/python -m ambac.retarget --axis '+p.axis.join(' ')+' --angle '+p.angle+' --switch '+p.switch+' --nominal '+p.nominal+' --mode '+p.mode+' --weights '+p.weights.join(' ');
   return p;
 }
 form.oninput=build;build();
 el('copySwitch').onclick=async()=>{try{await navigator.clipboard.writeText(el('switchCommand').textContent);note.textContent='命令已复制。'}catch{getSelection().selectAllChildren(el('switchCommand'));note.textContent='已选中命令，可手动复制。'}};
 form.onsubmit=async e=>{
    e.preventDefault();if(!local)return;
    const p=build(),submit=form.querySelector('button[type=submit]');
    if(norm(p.axis)<1e-8){note.textContent='请输入非零转轴。';return}
    submit.disabled=true;note.textContent='正在计算改向并验证扭矩、间隙和断控停稳…';
    try{
       const resp=await fetch('/retarget',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(p)}),data=await resp.json();
       if(!resp.ok||!data.frames)throw Error(data.error||'没有返回轨迹');
       const key='redirect_'+(sets.switch.length+1);
       names[key]='自定 · '+data.stats.angle_deg+'° · '+pct(data.stats.switch_fraction,1)+' 改向';
       R[key]=data;sets.switch.unshift(key);if(form.isConnected)el('modal').close();goto(key);
    }catch(e){note.textContent='未通过验证。'+e.message}finally{submit.disabled=false}
 };
}
