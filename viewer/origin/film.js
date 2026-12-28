// Silent technical film, using the same MuJoCo recordings as the laboratory.
// No interpolation between trials. Only the presentation clock changes.
(()=>{
const chapters=globalThis.omniChapters||[
 {duration:8,mode:'turn',id:'early',title:'不用推进剂，能转向并停住吗？',code:'INTERNAL MOMENTUM',az:63,elev:10,span:3.75,
  track:'bends',legends:['左肘','右肘','左膝','右膝'],axis:'关节角度  /  °',
  stat:['转向用时','2.37','s'],cap:'目标为偏航 17°、俯仰 −21°、滚转 33°',
  notes:[[0,'外力矩为零，肘膝运动时，机身也会转动。'],[2.37,'四肢停在新的构型，机身也已停转。锁住肘膝的对照用时 4.84 秒。']]},
 {duration:9,mode:'switch',id:'edit_x_12_90',title:'原计划经过九成时，再改向 12°',code:'LATE REDIRECTION',az:62,elev:13,span:7.2,
  track:'error',legends:['到当前目标的角差'],axis:'姿态误差  /  °',
  stat:['额外耗时','2.60','s'],cap:'在原目标的机体 X 轴上追加滚转',
  notes:[[0,'原计划 3.20 秒停稳。躯干、肩髋和肘膝都还在运动。'],[2.88,'新指令到达。目标轴跳变，所有关节的位置、速度与加速度保持连续。'],[5.8,'第 5.80 秒停稳，全程零耗剂。终点各轴还留有至少 10% 行程。']]},
 {duration:8,mode:'switch',id:'edit_diag_6_35_95',title:'用姿态喷口补足最后的角差',code:'RCS ASSIST',az:44,elev:7,span:4.6,
  track:'fuel',legends:['四组喷口合计'],axis:'累计推进剂  /  kg',
  stat:['加快','49','ms'],cap:'同一改向任务，比较纯肢体与协同控制',
  notes:[[0,'这次在第 1.12 秒沿斜轴改向 6°。纯肢体方案需要 3.310 秒。'],[1.12,'肢体承担 95% 的追加角度，四组姿态喷口合力为零，只产生力矩。'],[3.26,'协同方案用时 3.261 秒，代价是约 1.65 公斤推进剂。']]},
 {duration:8,mode:'boost',id:'full90',title:'双脚与背包同向点火',code:'THRUST ALIGNMENT',az:28,elev:9,span:4.,
  track:'boost',legends:['质心速率'],axis:'速率  /  m·s⁻¹',
  stat:['四组合推力','544.3','kN'],cap:'60 吨恒质量试验，四组喷口全开 0.60 秒',
  notes:[[0,'屈髋、屈膝和转踝对齐脚底喷口。双臂同时调整质心位置。'],[2.13,'点火。四组推力平行，合力线穿过质心。'],[2.74,'质心增速 5.44 m/s。喷口关闭后，机体保持速度和朝向。']]},
 {duration:18,mode:'course',id:'tank_adapt',title:'沿三维航线加速、换向、制动',code:'VARIABLE MASS',az:53,elev:11,
  track:'velocity',legends:['世界 X','世界 Y','世界 Z'],axis:'速度分量  /  m·s⁻¹',
  stat:['储箱减重','472.88','kg'],cap:'每段继承全部位姿和速度，储箱质量随点火更新',
  notes:[[0,'三次点火改变速度。点火之间只用肢体转向，推进剂消耗保持不变。'],[2.42,'从前进改成朝左上方飞行。速度转 90°，下一次推力要转 135°。'],[13.16,'第二次点火抵消原有前向速度，同时建立向左和向上的速度。'],[13.96,'按剩余质量更新惯量和喷口配平，避免合力线偏离质心。'],[21.97,'第三次点火制动，最后靠肢体转到指定的三轴姿态。'],[28.74,'已停稳。只约束最终朝向和速度，终点位置没有预先指定。']]},
 {duration:9,mode:'drop',id:'brake',title:'抛盾能带走已有的自旋吗？',code:'MOMENTUM TRANSFER',az:59,elev:12,span:9.,
  track:'omega',legends:['机体 X','机体 Y','机体 Z'],axis:'角速度  /  °·s⁻¹',
  stat:['抛弃质量','3.0','t'],cap:'初始三轴角速度为 (1, −1, −1) °/s',
  notes:[[0,'整机已有角动量。挥动左臂，在第 0.90 秒解除连接。'],[.90,'盾牌带走自旋和轨道角动量。解锁瞬间没有凭空增加冲量。'],[1.8,'余机停转，仍以 0.069 m/s 漂移。抛盾是一次性的质量交换。'],[5.,'零外力矩可以改姿态。若要改变整个系统的动量，就要与外界交换动量。']]}
];
let active=-1,clips,ctx,img;
const sand='#ffb45e',sea='#66e2ce',cloud='#eaf1f4',azure='#89baff',muted='#91a7b5',bg='#091219';
const measure=(v,p=2)=>Number(Math.abs(v)<.5*10**(-p)?0:v).toFixed(p);
const atTime=(screen,clock,t)=>{
 let i=0;while(i<screen.length-2&&t>screen[i+1])i++;
 const ratio=(clock[i+1]-clock[i])/(screen[i+1]-screen[i]);
 return [clock[i]+(t-screen[i])*ratio,ratio];
};
function type(t,x,y,px,col=cloud,weight=450,align='left',mono=false){
 ctx.font=weight+' '+px+'px '+(mono?'"DejaVu Sans Mono","Noto Sans CJK SC"':'"Noto Sans CJK SC",sans-serif');
 ctx.fillStyle=col;ctx.textAlign=align;ctx.textBaseline='alphabetic';ctx.fillText(t,x,y);
}
function box(x,y,w,h,color){ctx.fillStyle=color;ctx.fillRect(x,y,w,h)}
function number(x,y,name,v,unit){
 type(name,x,y,20,muted);
 type(v,x,y+60,x>1300?42:47,cloud,600,'left',true);
 const delta=ctx.measureText(v).width;
 type(unit,x+delta+12,y+59,21,sea,500,'left',true);
}
function plot(shot,f){
 const frames=view.record.frames;
 const funcs=series(view)[shot.track][2],colors=[sea,sand,azure,'#f29ec2'];
 if(!clips){
    const lines=funcs.map(fn=>frames.map(fn)),vals=lines.flat();
    let lo=Math.min(0,...vals),hi=Math.max(.0001,...vals);
    clips={lo,hi,lines};
 }
 const {lo,hi,lines}=clips;
 const x=t=>1149+t/view.end*385,y=v=>669-(v-lo)/(hi-lo)*134;
 type(shot.axis,1111,505,19,muted);
 for(let i=0;i<4;i++)box(1149,535+134*i/3,385,1,'#29404b');
 for(const {t} of view.events)line(ctx,[x(t),535],[x(t),674],'#647981',1.2,[4,5]);
 type(measure(hi,hi<5?1:0),1140,541,15,muted,400,'right',true);
 type(measure(lo,lo===0?0:1),1140,672,15,muted,400,'right',true);
 type(measure(f[0],2)+' / '+measure(view.end,2)+' s',1533,505,16,sea,450,'right',true);
 const now=x(f[0]);
 for(let j=0;j<lines.length;j++){
    ctx.lineWidth=2.5;ctx.strokeStyle=colors[j];ctx.beginPath();
    for(let i=0;i<frames.length;i++){
       const t=x(frames[i][0]),v=y(lines[j][i]);if(i){if(['sides','vector'].includes(shot.track))ctx.lineTo(t,y(lines[j][i-1]));ctx.lineTo(t,v)}else ctx.moveTo(t,v);
    }
    ctx.stroke();
    const left=1111+j*109;
    box(left,699,17,3,colors[j]);type(shot.legends[j],left+25,708,17,cloud,400);
 }
 line(ctx,[now,529],[now,676],cloud,1.4);
 for(let j=0;j<funcs.length;j++)dot2(ctx,[now,y(funcs[j](f))],5,colors[j],1.6,bg);
}
function install(){
 const canvas=el('space');
 document.body.appendChild(canvas);
 canvas.style='position:absolute;top:0;left:0;width:1000px;height:604px;display:block;';
 img=document.createElement('canvas');img.width=1600;img.height=900;ctx=img.getContext('2d');
}
function frame(i,u){
 if(!img)install();
 const shot=chapters[i];
 if(i!==active){
    select(shot.mode,shot.id,false);
    view.az=shot.az;view.elev=shot.elev;view.zoom=1.03;view.labels=shot.mode==='omni';view.trails=true;
    active=i;clips=null;
 }
 const s=view.record.stats,events=view.record.stages;
 let [time,rate]=shot.points?atTime(shot.points,[0,...events.map(a=>a.end_s),view.end],u):shot.mode==='course'?atTime([0,1.5,2.7,6.0,7.5,10.3,11.5,16,18],
   [0,...events.map(a=>a.end_s),view.end],u):shot.mode==='drop'?atTime([0,2.15,4.30,9],[0,.9,1.8,9.],u):[u*shot.span/shot.duration,shot.span/shot.duration];
 const f=sample(time),stage=shot.mode==='course'?events.find(a=>time<a.end_s):null;
 const status=shot.mode==='omni'?flightPhase(view.record,time):shot.mode==='course'?(stage?phaseName[stage.name]:'断控验证'):time>=view.cut?'断控验证':
    shot.mode==='boost'?(time<s.prep_s?'配平准备':'点火加速'):
    shot.mode==='drop'?(time<.9?'挥臂':'已解锁'):shot.mode==='switch'?(time<view.second?'原动作':'改向中'):'纯肢体转向';
 renderSpace(view,f);
 box(0,0,1600,900,bg);
 box(0,0,1600,7,'#20333d');box(0,0,1600*(chapters.slice(0,i).reduce((v,c)=>v+c.duration,0)+u)/chapters.reduce((v,c)=>v+c.duration,0),7,sand);
 type('AMBAC',54,56,30,cloud,700,'left',true);
 type('零重力机动实验室',182,55,23,sea,500);
 type('0'+(i+1)+'   /   '+shot.code,1540,54,20,sand,500,'right',true);
 type(shot.title,51,127,46,cloud,720);
 type('MuJoCo   /   RK4    ·    '+(f.length>=59?'20':'16')+' 轴    ·    '+measure(rate,2)+'×',1540,121,19,muted,450,'right',true);
 box(50,156,1002,606,'#29404b');ctx.drawImage(el('space'),51,157,1000,604);
 box(1073,156,476,606,'#101e28');
 type('T + '+measure(time,3)+' s',76,201,21,cloud,550,'left',true);
 type(status,1021,201,20,sand,600,'right');
 if(shot.points)number(1111,211,'向右位移',measure(100*(s.initial_com[1]-f[33]),2),'cm');
 else number(1111,211,...shot.stat);
 box(1111,296,418,1,'#29404b');
 if(shot.mode==='omni'){
   const spin=!shot.points&&i<2;
   number(1111,336,spin?'角速度':'质心速率',measure(spin?norm(f.slice(24,27)):100*f[27],spin?3:2),spin?'°/s':'cm/s');
   number(1343,336,'已用推进剂',measure(f[29],2),'kg');
 }else if(shot.mode==='course'||shot.mode==='boost'){
   number(1111,336,'质心速率',measure(f[27]),'m/s');
   number(1343,336,'已用推进剂',measure(f[29],1),'kg');
 }else{
   number(1111,336,'机身角速度',measure(norm(f.slice(24,27)),1),'°/s');
   number(1343,336,shot.mode==='drop'?'质心速率':'推进剂',shot.mode==='drop'?measure(f[27],3):measure(f[29],2),shot.mode==='drop'?'m/s':'kg');
 }
 box(1111,429,418,1,'#29404b');plot(shot,f);
 type(shot.cap,53,806,21,muted,450);
 type('自由基座  ·  刚体模型  ·  仿真数据',1540,806,19,muted,450,'right');
 type(shot.notes.filter(a=>a[0]<=time).at(-1)[1],52,861,30,cloud,500);
 return img.toDataURL('image/jpeg',.96).split(',')[1];
}
globalThis.labFilm={chapters,frame};
})();
