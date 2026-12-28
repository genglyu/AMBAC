// Draw a narrated-by-captions comparison film from the same measured poses.
(() => {
  const db=Object.fromEntries(window.lab.db.cases.map(c=>[c.name,c]));
  const canvas=document.createElement('canvas');
  canvas.width=1920;canvas.height=1080;
  const ctx=canvas.getContext('2d',{alpha:false,willReadFrequently:true});
  const bg='#0c0e10',white='#edeff1',red='#ff533b',gray='#aeb5bd',line='#394048';
  const scenes=Array.from({length:3},()=>new lab.scene.constructor(document.createElement('canvas')));
  const cuts=[0,11,22,31,39,48];
  const clamp=x=>Math.min(1,Math.max(0,x));
  const fixed=(n,p=2)=>(Math.abs(n)<.5*10**-p?0:n).toFixed(p);
  const val=(c,u,k=0)=>{
    const n=c.count*clamp(u),f=Math.floor(n)*c.stride;
    const a=c.frames[f+k],b=c.frames[f+c.stride+k]??a;
    return a+(b-a)*(n%1);
  };
  function txt(text,x,y,size,color=white,bold=false,align='left',mono=false){
    ctx.fillStyle=color;ctx.textAlign=align;
    ctx.font=(bold?'700 ':'400 ')+size+'px '+(mono?'"Liberation Mono",monospace':'"Noto Sans CJK SC","Microsoft YaHei",sans-serif');
    ctx.fillText(text,x,y);
  }
  function rule(x,y,x2,y2,color=line,width=1){
    ctx.lineWidth=width;ctx.strokeStyle=color;ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x2,y2);ctx.stroke();
  }
  function head(ch,title,subtitle,time){
    ctx.fillStyle=red;ctx.fillRect(66,53,8,47);
    txt(title,98,95,48,white,true);txt(subtitle,98,145,26,gray);
    txt('AMBAC',1848,91,45,white,true,'right',true);
    txt('0'+(ch+1)+' / 05',1848,140,25,red,false,'right',true);
    rule(66,179,1854,179);
    rule(66,994,1854,994);rule(66,994,66+1788*time/48,994,red,4);
    txt('MuJoCo  '+lab.db.engine+'     /     RK4     /     0 g',68,1044,23,gray,false,'left',true);
    txt('白色标记为初始朝向，红色箭头为当前朝向',1850,1044,23,gray,false,'right');
  }
  function model(i,c,u,x,y,w,h,view={}){
    const s=scenes[i];
    if(s.item!==c)s.setCase(c);
    if(s.width!==w||s.height!==h)s.resize(w,h);
    s.az=view.az??(c.rig==='humanoid'?-37:c.rig==='platform'?-84:-43);
    s.el=view.el??(c.rig==='humanoid'?24:c.rig==='platform'?58:46);
    s.showTrail=view.trail??true;s.zoom=view.zoom??1;
    s.draw(clamp(u));ctx.drawImage(s.canvas,x,y,w,h);
  }
  function plot(c,u,x,y,w,h,min,max,k=0){
    const px=n=>x+w*n,py=a=>y+h-h*(a-min)/(max-min);
    for(let i=0;i<=4;i++)rule(px(i/4),y,px(i/4),y+h,'#282c30');
    for(const a of [min,0,max])rule(x,py(a),x+w,py(a),a===0?'#7b8085':line);
    function path(color,limit){
      ctx.lineWidth=3;ctx.strokeStyle=color;ctx.beginPath();
      for(let i=0;i<=Math.floor(c.count*limit);i++){
        const a=c.frames[c.stride*i+k];ctx.lineTo(px(i/c.count),py(a));
      }
      ctx.stroke();
    }
    path('#61342e',1);path(red,u);
    const xnow=px(u),ynow=py(val(c,u,k));
    rule(xnow,y,xnow,y+h,'#dce1e6',1.3);
    ctx.fillStyle=red;ctx.beginPath();ctx.arc(xnow,ynow,6,0,Math.PI*2);ctx.fill();
    txt('0°',x-12,py(0)+7,20,gray,false,'right',true);
  }
  function timeLabel(c,u,x,y){
    txt(u>=1?'已停稳':fixed(u*c.stats.duration_s)+' s',x,y,24,u>=1?red:gray,false,'right',u<1);
  }
  function pair(time,keys,names,chapter){
    for(let i=0;i<2;i++){
      const c=db[keys[i]],u=clamp(time/c.stats.duration_s);
      const x=68+i*932;
      model(i,c,u,x,250,852,560,{zoom:1.055});
      txt(names[i],x+8,237,30,white,true);
      timeLabel(c,u,x+844,237);
      txt('偏航角',x+8,866,24,gray);
      txt(fixed(val(c,u))+'°',x+6,935,55,white,true,'left',true);
      plot(c,u,x+300,839,540,107,chapter===0?-21:-1,chapter===0?21:17);
      if(chapter===3){
        const str=i===0?'关节正功':'电机正功';
        txt(str+'   '+fixed(val(c,u,4),1)+' kJ',x+10,788,23,gray);
      }
    }
    rule(960,216,960,960);
  }
  function platform(time){
    const c=db.platform,u=clamp(time/c.stats.duration_s);
    model(0,c,u,28,187,1100,797,{zoom:1.06,az:-84,el:58});
    const x=1180;
    txt('平台偏航角',x,290,28,gray);
    timeLabel(c,u,1846,290);
    txt(fixed(val(c,u))+'°',x-5,407,100,white,true,'left',true);
    plot(c,u,x+54,470,608,210,-30,45);
    txt('末端载荷',x,769,27,gray);txt('5 t',1844,769,32,white,true,'right',true);
    txt('推进剂',x,831,27,gray);txt('0 kg',1844,831,32,white,true,'right',true);
    rule(x,865,1844,865);
    txt(u<.4?'肩部先摆动，平台反向转动':u<.83?'伸臂横扫，平台转向目标':'收臂复位，平台停在 15°',x,932,32,red,true);
  }
  function triple(time){
    for(let i=0;i<3;i++){
      const key=['jets','limbs','coast'][i];
      const c=db[key],u=clamp(time/c.stats.duration_s);
      const x=65+607*i;
      const name=['仅用姿态喷口','纯肢体动作','腕部喷口协同'][i];
      model(i,c,u,x,251,576,480,{zoom:.98,el:19});
      txt(name,x+7,238,30,white,true);timeLabel(c,u,x+570,238);
      txt(fixed(val(c,u))+'°',x+7,787,53,white,true,'left',true);
      plot(c,u,x+263,733,302,65,-1,17);
      rule(x+7,826,x+570,826);
      txt('完成用时',x+7,886,25,gray);txt(fixed(c.stats.duration_s,3)+' s',x+568,886,33,i===2?red:white,true,'right',true);
      txt('累计推进剂',x+7,946,25,gray);txt(fixed(val(c,u,2),3)+' kg',x+568,946,33,white,true,'right',true);
      if(i<2)rule(x+592,213,x+592,961);
    }
  }
  function turn(time){
    const c=db.turn,u=clamp(time/6);
    model(0,c,u,22,186,1118,800,{el:31,az:-61,trail:false,zoom:1});
    const x=1180;
    txt('净偏航角',x,276,28,gray);
    txt('0.5×   /   '+fixed(u*3)+' s',1846,276,26,gray,false,'right',true);
    txt(fixed(val(c,u),1)+'°',x-4,390,96,white,true,'left',true);
    plot(c,u,x+48,441,609,146,-8,190);
    const rows=[['单关节峰值扭矩',fixed(c.stats.peak_torque_Nm/1e6,1)+' MN·m'],
                ['电机合计峰值正功率',fixed(c.stats.peak_power_W/1e6,0)+' MW'],
                ['腕端峰值加速度',fixed(c.stats.peak_tip_acc_g,0)+' g']];
    rows.forEach(([label,value],i)=>{
      txt(label,x,681+70*i,26,gray);txt(value,1844,681+70*i,34,white,true,'right',true);
    });
    rule(x,864,1844,864);
    txt('理想刚体试验，未评估材料承载能力',x,928,30,red,true);
  }
  window.film=(time,kind='jpeg')=>{
    ctx.fillStyle=bg;ctx.fillRect(0,0,1920,1080);
    let ch=0;while(ch<4&&time>=cuts[ch+1])ch++;
    const t=time-cuts[ch],local=Math.max(0,t-.4);
    if(ch===0){
      head(ch,'同样的摆臂，两种结局','两侧都关闭喷口。右侧在双臂回摆时展开双腿，改变偏航惯量。',time);
      pair(local,['reciprocal','manual'],['双腿不动  /  原路回摆','配合展腿  /  改变惯量'],ch);
    }else if(ch===1){
      head(ch,'机械臂也能让平台转身','肩、肘沿不同路径展开和收回。载荷可以移动，整机质心保持不动。',time);
      platform(local);
    }else if(ch===2){
      head(ch,'从静止到静止，转过 15°','同一台 60 吨机体，姿态喷口单侧上限 1 kN。允许中途回摆。',time);
      triple(local);
    }else if(ch===3){
      head(ch,'两种不消耗推进剂的转向方式','保持质量、初始偏航惯量和用时相同。四肢回到原位，反作用轮只需停转。',time);
      pair(local,['limbs','wheel'],['多关节循环','反作用轮'],ch);
    }else{
      head(ch,'把 180° 转身压缩到 3 秒','提高关节出力上限，连续执行 8 个循环。无喷射，画面以半速播放。',time);
      turn(local);
    }
    const fade=clamp(Math.min(ch===0?1:t+.02,cuts[ch+1]-time)/.16);
    if(fade<1){ctx.fillStyle='rgba(12,14,16,'+(1-fade)+')';ctx.fillRect(0,0,1920,1080);}
    return canvas.toDataURL('image/'+kind,.966).split(',')[1];
  };
})();
