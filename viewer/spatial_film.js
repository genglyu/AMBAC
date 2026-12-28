// All poses in the film come from verified simulator records.
(() => {
  const db=Object.fromEntries(lab.db.cases.map(c=>[c.name,c]));
  const canvas=document.createElement('canvas');
  canvas.width=1920;canvas.height=1080;
  const g=canvas.getContext('2d',{alpha:false,willReadFrequently:true});
  const red='#ff5943',white='#edeff0',aqua='#80c7d9',gray='#adb6c0',bg='#0c0e10',line='#343b41';
  const cuts=[0,19,29,42,60,76,90],colors=[red,white,aqua];
  const scenes=Array.from({length:3},()=>new lab.scene.constructor(document.createElement('canvas')));
  const clamp=v=>Math.max(0,Math.min(1,v));
  const fmt=(v,d=2)=>(Math.abs(v)<.5*10**-d?0:v).toFixed(d);
  function val(c,u,k){
    const n=c.count*clamp(u),i=Math.floor(n)*c.stride+k;
    return c.frames[i]+((c.frames[i+c.stride]??c.frames[i])-c.frames[i])*(n%1);
  }
  function text(t,x,y,sz,color=white,bold=false,align='left',mono=false){
    g.fillStyle=color;g.textAlign=align;
    g.font=(bold?'700 ':'400 ')+sz+'px '+(mono?'"Liberation Mono",monospace':'"Noto Sans CJK SC",sans-serif');
    g.fillText(t,x,y);
  }
  function rule(x,y,x1,y1,c=line,width=1){
    g.lineWidth=width;g.strokeStyle=c;g.beginPath();g.moveTo(x,y);g.lineTo(x1,y1);g.stroke();
  }
  function heading(ch,title,sub,time,rate=1){
    g.fillStyle=red;g.fillRect(68,53,8,49);
    text(title,100,96,49,white,true);text(sub,100,147,26,gray);
    text('AMBAC',1848,91,45,white,true,'right',true);
    text('H-12     0'+(ch+1)+' / 06',1848,140,23,gray,false,'right',true);
    rule(66,178,1854,178);rule(66,992,1854,992);
    rule(66,992,66+1788*time/cuts.at(-1),992,red,4);
    text('MuJoCo  '+lab.db.engine+'     /     0 g     /     '+rate+'×',68,1043,24,gray,false,'left',true);
    rule(1143,1035,1182,1035,red,4);text('当前',1196,1043,23,white);
    for(let j=0;j<4;j++)rule(1300+j*10,1035,1306+j*10,1035,aqua,4);
    text('目标',1354,1043,23,white);
    text('箭头指向机头，菱形标记机顶',1854,1043,23,gray,false,'right');
  }
  function draw(i,c,u,x,y,w,h,az=42,el=23,trail=false){
    const scene=scenes[i];
    if(scene.item!==c)scene.setCase(c);
    if(scene.width!==w||scene.height!==h)scene.resize(w,h);
    scene.az=az;scene.el=el;scene.showTrail=trail;
    scene.draw(clamp(u));g.drawImage(scene.canvas,x,y,w,h);
  }
  function chart(c,u,x,y,w,h,cols,lo,hi){
    const px=t=>x+w*t,py=v=>y+h*(hi-v)/(hi-lo);
    for(let i=0;i<=4;i++)rule(px(i/4),y,px(i/4),y+h,'#2a3035');
    const vals=lo===0?[0,hi/2,hi]:[lo,0,hi];
    for(const a of vals){
      text(String(a),x-14,py(a)+7,20,gray,false,'right',true);
      rule(x,py(a),x+w,py(a),a===0?'#6a747e':line);
    }
    rule(px(u),y,px(u),y+h,'#8d969d');
    cols.forEach((idx,j)=>{
      const color=colors[j];g.strokeStyle=color;
      function path(){
        g.beginPath();g.moveTo(px(0),py(val(c,0,idx)));g.lineWidth=3;
        for(let i=1;i<=c.count;i++)g.lineTo(px(i/c.count),py(c.frames[i*c.stride+idx]));
        g.stroke();
      }
      g.globalAlpha=.29;path();g.globalAlpha=1;
      g.save();g.beginPath();g.rect(x-2,y-2,w*u+2,h+4);g.clip();path();g.restore();
      g.fillStyle=color;g.strokeStyle=bg;g.lineWidth=2;
      g.beginPath();g.arc(px(u),py(val(c,u,idx)),6,0,2*Math.PI);g.fill();g.stroke();
    });
    text('0',x,y+h+31,20,gray,false,'left',true);
    text(fmt(c.stats.duration_s,2)+' s',x+w,y+h+31,20,gray,false,'right',true);
  }
  function label(c,u,x,y,w){
    const s=c.stats;
    text(u>=1?'已停稳':'运动中',x,y,25,u>=1?aqua:gray);
    text(fmt(u*s.duration_s)+' s',x+w,y,29,white,true,'right',true);
    rule(x,y+20,x+w,y+20,line,3);rule(x,y+20,x+w*u,y+20,u>=1?aqua:red,3);
  }
  function row(k,v,x,y,w,color=white){
    text(k,x,y,26,gray);text(v,x+w,y,31,color,true,'right',true);
  }
  function single(c,t,flip=false){
    const s=c.stats,u=clamp(t/s.duration_s);
    draw(0,c,u,58,186,1028,795,flip?36:42,flip?16:23,true);
    const x=1126,w=714;
    label(c,u,x,249,w);
    text('距目标姿态',x,359,29,gray);text(fmt(val(c,u,0))+'°',x+w,367,80,u>=1?aqua:white,true,'right',true);
    text('机体系角速度',x,435,25,gray);text('°/s',x+w,435,23,gray,false,'right',true);
    for(const [i,k] of ['滚转 X','俯仰 Y','偏航 Z'].entries()){
      text(k,x+i*232,490,24,colors[i],true);
      text(fmt(val(c,u,102+i)),x+209+i*232,490,29,colors[i],false,'right',true);
    }
    const a=flip?15:10;
    chart(c,u,x+58,528,w-58,184,[102,103,104],-a,a);
    row('累计推进剂',fmt(val(c,u,2),3)+' kg',x,821,w);
    row('关节正功',fmt(val(c,u,4),1)+' kJ',x,876,w);
    if(u<1)row('角速度模长',fmt(val(c,u,1),3)+' °/s',x,933,w);
    else row('断控 2 秒最大误差',s.hold_error_deg.toExponential(2)+'°',x,933,w,aqua);
  }
  function pair(t,keys,titles,locked,propellant=false){
    rule(960,202,960,958);
    keys.forEach((k,i)=>{
      const c=db[k],s=c.stats,u=clamp(t/s.duration_s),x=88+i*923,w=815;
      text(titles[i],x,241,34,white,true);
      text(fmt(u*s.duration_s)+' s',x+w,241,31,white,true,'right',true);
      draw(i,c,u,x,259,w,520,locked?41:36,20);
      rule(x,784,x+w,784,line,3);rule(x,784,x+w*u,784,u>=1?aqua:red,3);
      row('目标误差',fmt(val(c,u,0))+'°',x,841,w,u>=1?aqua:white);
      row('关节正功',fmt(val(c,u,4),1)+' kJ',x,898,w);
      if(propellant)row('累计推进剂',fmt(val(c,u,2),3)+' kg',x,953,w);
      else if(locked)row('最大屈膝角',fmt(Math.max(s.knee_l_deg,s.knee_r_deg),1)+'°',x,953,w);
      else row('角速度模长',fmt(val(c,u,1),3)+' °/s',x,953,w);
    });
  }
  function triple(t){
    const keys=['save','light','deep_fast'];
    const labels=['节省推进剂','节省关节正功','时间优先'];
    const sub=['纯肢体','仅用喷口','肢体与喷口'];
    keys.forEach((k,i)=>{
      const c=db[k],s=c.stats,u=clamp(t/s.duration_s),x=83+i*605,w=542;
      if(i>0)rule(x-30,206,x-30,962);
      text(labels[i],x,242,34,white,true);text(sub[i],x+w,242,26,gray,false,'right');
      draw(i,c,u,x,268,w,420,42,23);
      label(c,u,x,733,w);
      row('推进剂',fmt(val(c,u,2),3)+' kg',x,811,w,i===0?aqua:white);
      row('关节正功',fmt(val(c,u,4),1)+' kJ',x,873,w,i===1?aqua:white);
      row('用时',fmt(s.duration_s,3)+' s',x,935,w,i===2?aqua:white);
    });
  }
  window.film=(time,kind='jpeg')=>{
    g.fillStyle=bg;g.fillRect(0,0,1920,1080);
    let ch=0;while(ch<cuts.length-2&&time>=cuts[ch+1])ch++;
    const t=time-cuts[ch],local=Math.max(t-.35,0);
    if(ch===0){
      heading(ch,'一次机动，同时绕三轴转动','目标为偏航 17°、俯仰 −21°、滚转 33°。12 个关节协同，四组腕踝喷口辅助。',time);
      single(db.vector,local);
    }else if(ch===1){
      heading(ch,'停在目标朝向，四肢要复位吗？','目标改为偏航 23°、俯仰 −8°、滚转 6°。两侧均关闭喷口，末态角速度和关节速度均须归零。',time);
      pair(local,['bend','reset'],['允许屈肢停稳','要求四肢复位'],false);
    }else if(ch===2){
      heading(ch,'让肘和膝也参与转向','回到第一组目标。全程关闭喷口，四肢必须复位。单关节上限 100 kN·m，转速上限 90°/s。',time,3);
      pair(local*3,['locked','dry'],['固定肘膝  /  8 个活动关节','肘膝参与  /  12 个活动关节'],true);
    }else if(ch===3){
      heading(ch,'同一个目标，三种权重','分别提高推进剂、关节正功或时间的重要性。按同一仿真时钟对比，结束后保持末帧。',time);
      triple(local);
    }else if(ch===4){
      heading(ch,'手腕和脚踝也在改变喷口指向','两侧都以时间优先，四个喷口组各限 1 kN。右侧每组装六个固定喷口，方向跟随前臂和小腿。',time);
      pair(local,['deep_fast','axes_deep_fast'],['理想矢量喷口','六向固定喷口'],false,true);
    }else{
      heading(ch,'机头朝向相同，姿态仍差 180°','绕机头轴翻转半圈。用完整四元数计算误差，检查机顶方向和停转状态。',time,3);
      single(db.inverted,local*3,true);
    }
    const fade=clamp(Math.min(ch===0?1:t+.02,cuts[ch+1]-time)/.18);
    if(fade<1){g.fillStyle='rgba(12,14,16,'+(1-fade)+')';g.fillRect(0,0,1920,1080);}
    return canvas.toDataURL('image/'+kind,.964).split(',')[1];
  };
})();
