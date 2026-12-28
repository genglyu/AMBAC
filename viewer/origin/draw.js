// Orthographic instrument view. Frame coordinates come from forward dynamics.
const el=id=>document.getElementById(id), RAD=Math.PI/180, DEG=1/RAD;
const pale='#c9d6dc',ice='#87baff',aqua='#60ded0',gold='#ffae59',red='#f68370',dim='#8fa3ae';
const add=(a,b)=>a.map((x,i)=>x+b[i]), sub=(a,b)=>a.map((x,i)=>x-b[i]), mul=(v,f)=>v.map(x=>x*f);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0),norm=v=>Math.hypot(...v),unit=v=>mul(v,1/(norm(v)||1));
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const apply=(m,v)=>add(add(mul(m[0],v[0]),mul(m[1],v[1])),mul(m[2],v[2])), combine=(m,n)=>n.map(x=>apply(m,x));
const clamp=(v,l,h)=>Math.max(l,Math.min(h,v)), at=(o,m,v)=>add(o,apply(m,v));
function quat(q){
  const [w,x,y,z]=unit(q);
  return [[1-2*(y*y+z*z),2*(x*y+z*w),2*(x*z-y*w)],[2*(x*y-z*w),1-2*(x*x+z*z),2*(y*z+x*w)],[2*(x*z+y*w),2*(y*z-x*w),1-2*(x*x+y*y)]];
}
function axis(i,a){
 const u=[[1,0,0],[0,1,0],[0,0,1]],s=Math.sin(a),c=Math.cos(a),j=(i+1)%3,k=(i+2)%3;
 u[j][j]=u[k][k]=c;u[j][k]=s;u[k][j]=-s;return u;
}
function inFrame(m,...axes){return axes.reduce((s,[i,v])=>combine(s,axis(i,v)),m)}
function geometry(f,layout){
 const root=f.slice(1,4),B=quat(f.slice(4,8)),com=f.slice(32,35),plate=f.slice(36,39),P=inFrame(quat(f.slice(39,43)),[2,layout?.carry==="back"?Math.PI/2:0]),j=f.slice(8,24);
 const arms=[],legs=[],pack=[],ankles=f.length>=59?f.slice(55,59):[0,0,0,0];
 for(let l=0;l<2;l++){
    let s=l?-1:1;
    function limb(i,p,h,v,k){
      const A=inFrame(B,[1,j[i]],[0,s*j[i+1]],[2,s*j[i+2]]),D=inFrame(A,[1,k*j[i+3]]);
      const a=at(root,B,p),b=at(a,A,[0,0,-h]),c=at(b,D,[0,0,-v]);
      return {a,b,c,A,D};
    }
    arms.push(limb(4*l,[0,2.97*s,4.8],2.5,3.35,-1));
    const leg=limb(8+4*l,[0,1.24*s,0],3.5,5.35,1);
    leg.F=inFrame(leg.D,[0,s*ankles[2*l]],[1,ankles[2*l+1]]);
    leg.sole=at(leg.c,leg.F,[.80,0,-1.60]);
    leg.calf=at(leg.b,leg.D,[-1.14,0,-2.25]);
    legs.push(leg);pack.push(at(root,B,[-2.53,s*.86,2.70]));
 }
 if(layout?.rcs){
   const ports=DB.omni.ports[layout.collar?'collar':'arm'];
   const axes=[],jets=[],force=[];
   for(const [i,p] of ports.entries()){
     const j=p.group%2;
     const [o,r]=p.body==='trunk'?[root,B]:p.body.startsWith('arm')?[arms[j].a,arms[j].A]:[legs[j].b,legs[j].D];
     axes.push(apply(r,p.push));jets.push(at(o,r,p.outlet));force.push(mul(axes[i],1000*f[63+i]));
   }
   return {root,B,com,arms,legs,pack,plate,P,plateOn:true,jets,axes,force,sum:force.reduce(add,[0,0,0])};
 }
 const jets=pack.concat(legs.map(v=>f.length>=59?v.sole:v.calf));
 const force=jets.map((_,k)=>f.length>43?f.slice(43+k*3,46+k*3):[0,0,0]);
 let sum=force.reduce(add,[0,0,0]);
 return {root,B,com,arms,legs,pack,plate,P,plateOn:norm(f.slice(39,43))>.5,jets,force,sum};
}
function surface(canvas){
 const w=canvas.clientWidth,h=canvas.clientHeight,ratio=Math.min(2,window.devicePixelRatio||1);
 if(canvas.width!==Math.round(w*ratio)||canvas.height!==Math.round(h*ratio)){canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio)}
 const ctx=canvas.getContext('2d');ctx.setTransform(ratio,0,0,ratio,0,0);ctx.clearRect(0,0,w,h);
 return [ctx,w,h];
}
function line(g,a,b,color,width=1,dash=[]){
 g.beginPath();g.setLineDash(dash);g.strokeStyle=color;g.lineWidth=width;g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke();g.setLineDash([]);
}
function dot2(g,p,size,color,outline=0,edge=color){
 g.beginPath();g.arc(p[0],p[1],size,0,Math.PI*2);g.fillStyle=color;g.fill();
 if(outline){g.lineWidth=outline;g.strokeStyle=edge;g.stroke()}
}
function polygon(g,list,color,edge,width=1){
 g.beginPath();list.forEach(([x,y],i)=>i?g.lineTo(x,y):g.moveTo(x,y));g.closePath();
 if(color){g.fillStyle=color;g.fill()}if(edge){g.strokeStyle=edge;g.lineWidth=width;g.stroke()}
}
function arrow(g,p,q,color,width=1.6){
 const v=sub(q,p).slice(0,2),len=norm(v);
 if(len<1.2)return;
 const [a,b]=unit(v),l=clamp(len*.18,3,10);
 const end=[q[0]-a*l,q[1]-b*l];
 line(g,p,end,color,width);
 polygon(g,[q,[end[0]-b*l*.46,end[1]+a*l*.46],[end[0]+b*l*.46,end[1]-a*l*.46]],color);
}
function focus(view,path){
 let p=path.com;
 if(view.mode==='drop'&&path.plateOn){
   const from=sub(path.plate,path.root),weight=.25*clamp((norm(from)-8)/3,0,1);
   p=add(p,mul(from,weight));
 }
 if(view.mode==='boost')p=add(p,[-.25,0,-.55]);
 return p;
}
function framing(view,w,h,ex,ey){
 // Use one projection denominator over the entire recording. The unit scale
 // stays constant as the shield recedes or the limbs spread.
 const key=[view.id,w,h,view.az,view.elev].join('/');
 if(view.fit&&view.fit.key===key)return view.fit;
 let xmin=0,xmax=0,ymin=0,ymax=0;
 for(let i=0;i<view.path.length;i+=Math.max(1,Math.floor(view.path.length/100))){
   const p=view.path[i],center=focus(view,p);
   const bound=(u,r=.4)=>{
      let v=sub(u,center),x=dot(v,ex),y=dot(v,ey);
      xmin=Math.min(xmin,x-r);xmax=Math.max(xmax,x+r);ymin=Math.min(ymin,y-r);ymax=Math.max(ymax,y+r);
   };
   for(let arm of p.arms){bound(arm.b);bound(arm.c,.78)}
   if(!['none','core'].includes(view.record.layout?.carry)){
      bound(at(p.arms[1].b,p.arms[1].D,[.89,-.28,-8.22]),.54);
   }
   if(view.record.layout?.stage!=='middle')bound(at(p.root,p.B,[-2,1.22,8.65]),.61);
   bound(at(p.root,p.B,[0,0,7.61]),.91);
   for(let leg of p.legs){
     bound(leg.b);bound(leg.sole);bound(at(leg.c,leg.F,[2.3,0,-.9]),1);bound(at(leg.c,leg.F,[-.85,0,-.9]),1);
   }
   if(p.plateOn)for(let x of [-2.025,2.025])for(let z of [-5.25,5.25])bound(at(p.plate,p.P,[x,0,z]),.2);
 }
 const small=w<560,padX=small?11:22,padT=small?60:47,padB=small?32:29;
 const size=Math.min((w-2*padX)/Math.max(18,xmax-xmin),(h-padT-padB)/Math.max(19.4,ymax-ymin));
 const cx=clamp(w*.5,padX-xmin*size,w-padX-xmax*size),cy=clamp(h*.539,padT+ymax*size,h-padB+ymin*size);
 return view.fit={key,size,cx,cy};
}
function renderSpace(view,f){
 const [g,w,h]=surface(el('space'));if(!w||!h)return;
 const pose=geometry(f,view.record.layout),{root,B,com,arms,legs,pack,plate,P,plateOn,jets,force,sum}=pose;
 const small=w<560;
 const a=view.az*RAD,e=view.elev*RAD,ex=[Math.cos(a),Math.sin(a),0],ez=[Math.sin(a)*Math.cos(e),-Math.cos(a)*Math.cos(e),Math.sin(e)],ey=cross(ez,ex);
 const center=focus(view,{root,com,plate,plateOn});
 const fit=framing(view,w,h,ex,ey),size=fit.size*view.zoom;
 const pos=p=>{let v=sub(p,center);return [fit.cx+dot(v,ex)*size,fit.cy-dot(v,ey)*size,dot(v,ez)]};
 const xyz=(o,x,y,z)=>at(o,B,[x,y,z]);
 const ground=g.createRadialGradient(w*.49,h*.48,0,w*.49,h*.48,Math.max(w,h)*.72);
 ground.addColorStop(0,'#1c2b35');ground.addColorStop(.54,'#111b23');ground.addColorStop(1,'#0b1117');g.fillStyle=ground;g.fillRect(0,0,w,h);
 g.lineCap='round';g.lineJoin='round';
 const origin=pos(com);
 g.save();
 for(let x=origin[0]%32;x<w;x+=32)for(let y=origin[1]%32;y<h;y+=32){g.fillStyle='#69859a38';g.fillRect(x,y,1.2,1.2)}
 for(const rad of [4,8,12,16,20,24,28,32]){
   g.strokeStyle=rad===8?'#749eb24d':'#5f829931';g.lineWidth=.8;g.beginPath();
   for(let i=0;i<=136;i++){
      let b=i*Math.PI/68,v=pos(add(com,[rad*Math.cos(b),rad*Math.sin(b),0]));
      if(i)g.lineTo(v[0],v[1]);else g.moveTo(v[0],v[1]);
   }g.stroke();
 }
 for(let i=0;i<24;i++){
   const a=i*Math.PI/12,b=[Math.cos(a),Math.sin(a),0];
   line(g,pos(add(com,mul(b,2))),pos(add(com,mul(b,36))),i%6?'#5c7d9021':'#7390a455',.75,i%6?[2,7]:[5,5]);
 }
 for(let k=0;k<120;k++){
   const b=k*Math.PI/60,v=[Math.cos(b),Math.sin(b),0];line(g,pos(add(com,mul(v,k%5===0?7.64:7.84))),pos(add(com,mul(v,8))),k%5===0?'#91aeb780':'#738a974c',.9);
 }
 line(g,pos(add(com,[0,0,-24])),pos(add(com,[0,0,24])),'#8099a650',1,[4,6]);g.restore();
 function path(fn,color,relative=true){
   const source=view.path;
   g.save();g.setLineDash([2,4]);g.strokeStyle=color;g.lineWidth=1.2;g.beginPath();let first=true;
   for(let i=0;i<source.length;i++){
     let u=source[i];if(u.time>f[0]+.001)break;
     let p=fn(u);if(!p)continue;
     let z=pos(relative?add(com,sub(p,u.com)):p);
     if(first){g.moveTo(z[0],z[1]);first=false}else g.lineTo(z[0],z[1]);
   }
   g.stroke();g.restore();
 }
 if(view.trails){
    if(view.record.stats.limb){
        const key=view.record.stats.limb;
        const j=key.startsWith('left')?0:1;
        path(v=>key.endsWith('arm')?v.arms[j].c:v.legs[j].sole,'#60ded0ea');
    }else if(view.mode==='drop')path(v=>v.plateOn?v.plate:null,'#ffbf70d0',false);
    else{
        path(v=>v.legs[0].sole,'#60ded0bd');path(v=>v.legs[1].sole,'#60ded07f');
        if(view.mode!=='boost'){path(v=>v.arms[0].c,'#ffac5cd0');path(v=>v.arms[1].c,'#ffac5c8a')}
    }
 }
 const jobs=[];
 function item(mid,fn,offset=0){jobs.push([pos(mid)[2]+offset,fn])}
 function beam(a,b,r,fill,edge='#0a1219'){
   item(mul(add(a,b),.5),()=>{
     const c=pos(a),d=pos(b),width=Math.max(2,r*size);
     line(g,c,d,edge,width+3);
     line(g,c,d,fill,width);
     line(g,[c[0],c[1]-.13*width],[d[0],d[1]-.13*width],'#ffffff38',Math.max(.7,width*.18));
   });
 }
 function node(p,r,color){
   item(p,()=>{let v=pos(p),k=Math.max(3,r*size);dot2(g,v,k+1.7,'#0b141b');dot2(g,v,k,'#17232c',1.6,color);dot2(g,v,k*.4,color)},.22);
 }
 function prism(p,A,dim,color,sides,edge){
    const pts=[];
    for(let i=0;i<8;i++)pts.push(pos(at(p,A,dim.map((l,j)=>(i&(1<<j)?1:-1)*l*.5))));
    const faces=[[0,2,3,1],[4,5,7,6],[0,1,5,4],[2,6,7,3],[0,4,6,2],[1,3,7,5]];
    let draw=faces.map((v,i)=>({pts:v.map(j=>pts[j]),i}));
    draw.sort((a,b)=>a.pts.reduce((s,p)=>s+p[2],0)-b.pts.reduce((s,p)=>s+p[2],0));
    for(let a of draw)polygon(g,a.pts,a.i===2||a.i===3?color:sides,edge,.83);
 }
 function label(p,text,color,dx,dy){
    if(!view.labels)return;
    const c=pos(p);g.font=(small?'10.5px':'12px')+' "Noto Sans CJK SC",sans-serif';
    const width=g.measureText(text).width+12;
    const x=clamp(c[0]+dx*(small?.64:1)-(dx<0?width:0),8,w-width-8);
    const y=clamp(c[1]+dy*(small?.75:1),small?84:69,h-44);
    line(g,c,[dx>0?x:x+width,y],color+'a9',1);dot2(g,c,1.9,color);
    g.fillStyle='#0d151cf2';g.fillRect(x,y-10,width,20);g.fillStyle=color;g.textBaseline='middle';g.textAlign='left';g.fillText(text,x+6,y);
 }
 const solid=view.mesh!=='rods'&&globalThis.flightModel?.render({g,w,h,center,ez,ey,ex,pose,view,fit,size,ankles:f.length>=59,shells:DB.shells});
 if(!solid&&view.mesh!=='rods'){view.mesh='rods';el('mesh').textContent='骨架';el('mesh').title='当前设备不支持 WebGL 2';el('mesh').disabled=true}
 if(!solid){
 const shoulder=xyz(root,0,0,4.8),port=legs[0].a,star=legs[1].a;
 beam(port,star,.64,'#92a7b1');beam(root,shoulder,.92,'#8499a6');
 beam(arms[0].a,arms[1].a,.67,'#aabdc5');
 item(xyz(root,0,0,2.9),()=>prism(xyz(root,0,0,2.9),B,[1.65,2.58,2.74],'#364e60eb','#22323ffd','#7590a4'));
 let unitPos=xyz(root,-1.95,0,3.75);
 item(unitPos,()=>prism(unitPos,B,[1.32,2.85,2.48],'#3a4b57','#2a3a44','#8295a2'));
 for(let l=0;l<2;l++){
   const brightness=l===0?'#c7d6dd':'#8ca3b0',arm=arms[l],leg=legs[l];
   for(let obj of [arm,leg]){
      const r=obj===arm?.47:.62;
      beam(obj.a,obj.b,r,brightness);beam(obj.b,obj.c,r+.03,l?'#698290':'#9eb8c4');
      node(obj.a,.35,pale);node(obj.b,.41,aqua);node(obj.c,.29,aqua);
   }
   const foot=at(leg.c,leg.F,[.8,0,-.86]);
   item(foot,()=>prism(foot,leg.F,[2.92,1.42,1.08],'#425867','#2a3d48','#a1bac7'));
   beam(leg.c,leg.sole,.18,aqua);node(leg.sole,.21,aqua);
 }
 for(const p of pack)node(p,.25,gold);
 if(plateOn){
  item(plate,()=>{
    prism(plate,P,[4.05,.4,10.5],'#cd843d4e','#ed964448','#ffb360be');
    for(let t of [-3.5,-1.75,0,1.75,3.5])line(g,pos(at(plate,P,[-2.02,.22,t])),pos(at(plate,P,[2.02,.22,t])),'#ffba6d69',.85);
    line(g,pos(at(plate,P,[0,.22,-5.25])),pos(at(plate,P,[0,.22,5.25])),'#ffb25dbb',1);
    const c=pos(plate);dot2(g,c,3.5,'#141a20',1.5,gold);
  });
 }
 }
 // A glow opposite each applied force represents the exhaust direction.
 const scale=norm(sum)>10000?235360:1000;
 for(let i=0;i<force.length;i++){
   const v=force[i],power=norm(v);
   if(power<.01)continue;
   const src=jets[i],p=pos(src),q=pos(add(src,mul(unit(v),-(1.1+4*Math.sqrt(power/scale)))));
   const n=unit([q[1]-p[1],p[0]-q[0]]),r=size*(.18+.12*Math.sqrt(power/scale));
   const grad=g.createLinearGradient(...p.slice(0,2),...q.slice(0,2));
   const side=i>=24;
   grad.addColorStop(0,side?'#fff9c9':'#e0fffb');grad.addColorStop(.19,side?'#ffac46ed':'#61eadfe8');grad.addColorStop(1,side?'#f9771600':'#32c7e300');
   item(src,()=>{polygon(g,[add(p.slice(0,2),mul(n,r)),add(q.slice(0,2),mul(n,1.8*r)),sub(q.slice(0,2),mul(n,1.8*r)),sub(p.slice(0,2),mul(n,r))],grad);line(g,p,q,grad,1.8);dot2(g,p,3,'#d1ffff')},.6);
 }
 jobs.sort((a,b)=>a[0]-b[0]);jobs.forEach(([,draw])=>draw());
 if(norm(sum)>100){
   let tau=jets.reduce((s,p,k)=>add(s,cross(sub(p,com),force[k])),[0,0,0]);
   const pivot=add(com,mul(cross(sum,tau),1/(norm(sum)**2))),s=unit(sum),b=add(pivot,mul(s,7.8));
   line(g,pos(add(pivot,mul(s,-12))),pos(add(pivot,mul(s,14))),'#69d8ca8d',1,[5,5]);
   arrow(g,pos(pivot),pos(b),aqua,2.4);
   if(view.mode!=='omni')label(b,'合力 '+(norm(sum)/1000).toFixed(1)+' kN',aqua,34,-25);
   else if(!small)label(b,'合力 '+(norm(sum)/1000).toFixed(2)+' kN',aqua,pos(b)[0]<pos(com)[0]?-26:26,31);
   if(norm(sub(pivot,com))>.08)line(g,pos(com),pos(pivot),red,1.6,[3,3]);
 }
 const mark=pos(com);
 if(view.mode==='omni'&&view.labels){
    for(let j=0;j<2;j++){
       const level=f[87+j],u=jets[24+j],p=pos(u),mode=f[95+j],dir=p[0]<mark[0]?-1:1;
       const c=mode===-2||mode===0?red:level>.00001?gold:dim;
       const tag=mode===-2?'失效':mode===-1?'关闭':mode===-3?'联锁':mode===0?'遮挡':level>.00001?fmt(level,2)+' kN':'待命';
       dot2(g,p,4.6,'#091017',2,c);
       if(mode===0||mode===-2)line(g,[p[0]-4,p[1]+4],[p[0]+4,p[1]-4],c,1.6);
       label(u,(j?'右肩 ':'左肩 ')+tag,c,dir*68,-34);
    }
    const vel=f.slice(59,62);
    if(norm(vel)>.0005){
       const org=add(com,mul(B[2],-1.3)),end=add(org,mul(unit(vel),4.5));
       arrow(g,pos(org),pos(end),ice,2.1);
       if(!small)label(end,fmt(norm(vel)*100,1)+' cm/s',ice,pos(end)[0]<mark[0]?-24:24,55);
    }
    if(view.record.stats.turn_s||view.record.stats.rotation_deg>10){
        arrow(g,mark,pos(add(com,mul(B[0],5.6))),gold,2.0);
        line(g,mark,pos(add(com,mul(quat(view.record.goal)[0],5.6))),pale,1.6,[5,3]);
    }
 }
 if(view.mode==='course'){
    let v=f.slice(59,62);
    if(norm(v)>.001){
       const point=add(com,mul(v,1.42));
       arrow(g,mark,pos(point),gold,2.3);
       label(point,'速度 '+norm(v).toFixed(2)+' m/s',gold,33,-20);
    }
 }
 if(view.mode==='turn'||view.mode==='chain'||view.mode==='switch'||view.mode==='feedback'||(view.mode==='course'&&f[0]>=view.record.stages[6].start_s)){
    const v=add(com,mul(B[0],6.45));arrow(g,mark,pos(v),gold,2);
    if(view.record.goal){
      const target=quat(view.initialGoal&&f[0]<view.second?view.initialGoal:view.record.goal);
      for(let i of [0,2]){
         let end=pos(add(com,mul(target[i],6.45)));line(g,mark,end,ice,1.35,[5,4]);dot2(g,end,3,ice);
      }
    }
    arrow(g,mark,pos(add(com,mul(B[2],6.45))),aqua);
    label(v,'机头 +X',gold,35,-23);
 }
 dot2(g,mark,6.2,'#12212b',1.8,'#ffffff');dot2(g,mark,2.3,'#ffffff');
 line(g,[mark[0]-11,mark[1]],[mark[0]+11,mark[1]],'#ffffff',1.15);line(g,[mark[0],mark[1]-11],[mark[0],mark[1]+11],'#ffffff',1.15);
 if(view.mode==='boost'){
    label(pack[1],'背包',gold,-50,-46);
    const b=pos(legs[1].sole)[0]>pos(legs[0].sole)[0]?1:0;
    label(legs[b].sole,'脚底',aqua,48,18);
    if(!small)label(com,'质心',pale,-63,35);
 }else if(view.mode==='drop'&&plateOn){
    label(at(plate,P,[0,0,3.2]),view.release!==null&&f[0]>=view.release?'自由盾体':'左臂挂载',gold,42,-29);
    label(com,'质心',pale,-62,26);
 }else if(view.record.stats.limb){
    const k=view.record.stats.limb,arm=k.endsWith('arm'),left=k.startsWith('left'),side=left?'左':'右';
    const joint=(arm?arms:legs)[left?0:1],dir=pos(joint.b)[0]<mark[0]?-1:1;
    label(joint.b,side+(arm?'肘':'膝'),aqua,dir*51,arm?-34:30);
    if(!small)label(joint.a,side+(arm?'肩':'髋'),aqua,dir*74,-52);
 }else if(!small&&view.mode!=='omni'){label(legs[1].b,'右膝',aqua,-48,30);label(arms[0].b,'左肘',aqua,44,-36)}
 let corner=[small?37:54,h-(small?67:73)];
 g.font='10px monospace';g.textAlign='center';g.textBaseline='middle';
 for(let [i,v] of [[0,red],[1,aqua],[2,ice]]){
    const delta=[ex[i]*(small?22:30),-ey[i]*(small?22:30)];
    if(norm(delta)<3)continue;
    arrow(g,corner,add(corner,delta),v,1.3);
    g.fillStyle=v;g.fillText('XYZ'[i],...add(corner,add(delta,mul(unit(delta),8))));
 }
 document.querySelector('.scale').style.width=(size*2)+'px';
}
function series(view){
 const index=(i,k=1)=>f=>f[i]*k;
 const limb=view.record.stats.limb,base=8+4*['left_arm','right_arm','left_leg','right_leg'].indexOf(limb);
 const available={
   trackingAngle:['跟踪角差 / °',['躯干与指令'],[f=>{
      const x=clamp(f[0]/view.record.stats.route_s,0,1),h=x*x*x*(10+x*(-15+6*x)),q=unit(view.record.goal);
      const a=Math.acos(clamp(q[0],-1,1)),v=mul(unit(q.slice(1)),Math.sin(h*a)),p=[Math.cos(h*a),...v];
      return 2*DEG*Math.acos(clamp(Math.abs(dot(unit(f.slice(4,8)),p)),0,1));
   }]],
   trimMove:['关节增量 / °',['左肩俯仰','左髋俯仰','左膝','右膝'],[8,16,19,23].map(j=>f=>DEG*(f[j]-view.record.frames[0][j]))],
   sides:['阀门 / kN',['左肩','右肩','供给总量'],[index(87),index(88),f=>f.slice(63,89).reduce((a,b)=>a+b,0)]],
   vector:['合力 / kN',['世界 X','世界 Y','世界 Z'],[index(89),index(90),index(91)]],
   pathErr:['偏差 / μm',['质心到指令位置'],[index(110,1.e6)]],
   pathAngle:['角差 / μ°',['躯干与指令'],[index(111,1.e6)]],
   translation:['位移 / cm',['世界 X','世界 Y','世界 Z'],[0,1,2].map(k=>f=>100*(f[32+k]-view.record.stats.initial_com[k]))],
   twist:['力矩 / kN·m',['世界 X','世界 Y','世界 Z'],[index(92),index(93),index(94)]],
   single:['关节 / °',['俯仰','外展',limb?.endsWith('arm')?'屈肘':'屈膝'],[0,1,3].map(j=>index(base+j,DEG))],
   residual:['角差 / °',['实测 · 对数轴','0.001° 阈值'],[f=>Math.log10(Math.max(1e-7,feedbackAngle(view.record,f[0]))),()=>-3]],
   velocity:['分速 / m/s',['世界 X','世界 Y','世界 Z'],[index(59),index(60),index(61)]],
   mass:['质量 / t',['机体与剩余装载'],[index(62,.001)]],
   force:['推力 / kN',['合力','背包','脚底'],[f=>norm(view.at(f).sum)/1000,...[0,2].map(i=>f=>view.at(f).force.slice(i,i+2).reduce((s,p)=>s+norm(p),0)/1000)]],
   boost:['速度 / m/s',['质心速度'],[index(27)]],
   omega:['角速 / °/s',['绕 X','绕 Y','绕 Z'],[index(24),index(25),index(26)]],
   bends:['肘膝 / °',['左肘','右肘','左膝','右膝'],[11,15,19,23].map(i=>index(i,DEG))],
   ankles:['踝 / °',['左俯仰','右俯仰','左侧倾','右侧倾'],[56,58,55,57].map(i=>index(i,DEG))],
   power:['功率 / kW',['关节合计正功率'],[index(30)]],
   gap:['间隙 / m',['盾至最近外壳'],[f=>f[0]>=view.release?f[35]:null]],
   H:['角动量',['组合体或余机 · kN·m·s'],[index(31)]],
   fuel:['耗剂 / kg',['累计推进剂'],[index(29)]],
   error:['角差 / °',['至当前目标'],[f=>{
        const goal=(view.second&&f[0]<view.second)?view.initialGoal:view.record.goal;
        return goal?2*DEG*Math.acos(clamp(Math.abs(dot(unit(goal),unit(f.slice(4,8)))),0,1)):0;
   }]],
 };
 return available;
}
function generateChart(view){
 const record=view.record,frames=record.frames;
 const [,labels,channels]=series(view)[view.metric];
 const palette=[aqua,gold,ice,'#e595bd'];
 el('legend').innerHTML=labels.map((a,i)=>'<span><i style="--line:'+palette[i]+'"></i>'+a+'</span>').join('');
 const data=channels.map(fn=>frames.map(fn));
 const values=data.flat().filter(x=>x!=null);
 let top=Math.max(0,...values),low=view.metric==="mass"?Math.min(...values):Math.min(0,...values);
 if(top-low<1e-5){top=.001;low=-.001}
 let raw=(top-low)/4,base=10**Math.floor(Math.log10(raw)),step=[1,2,2.5,5,10].map(x=>x*base).find(x=>x>=raw)||10*base;
 low=Math.floor(low/step)*step;top=Math.ceil(top/step)*step;
 if(view.metric==='residual'){low=-7;top=3;step=2}
 view.chart={labels,channels,data,palette,top,low,step};
}
function renderPlot(view){
 const [g,w,h]=surface(el('plot'));
 if(!w||!h)return;
 const {data,palette,top,low,step,channels}=view.chart;
 const F=view.record.frames;
 const L=49,R=w-15,T=11,H=h-24, x=t=>L+t/view.end*(R-L),y=v=>H-(v-low)/(top-low)*(H-T);
 view.pickTime=a=>view.end*clamp((a-L)/(R-L),0,1);
 g.font='10.5px monospace';g.textBaseline='middle';g.textAlign='right';
 for(let i=0;i<=Math.round((top-low)/step);i++){
    const v=low+i*step;
    line(g,[L,y(v)],[R,y(v)],Math.abs(v)<1e-10?'#46525a':'#2b353c',.9);
    g.fillStyle=dim;g.fillText(valueText(v),L-8,y(v));
 }
 function valueText(v){
    if(view.metric==='residual')return Number.isInteger(v)?'1e'+v:angleText(10**v);
    return Math.abs(v)<1e-8?'0':(Math.abs(v)>=10000?(v/1000).toFixed(0)+'k':Number(v.toFixed(4)).toString())
 }
 const N=clamp(Math.floor((R-L)/90),3,12);
 for(let i=0;i<=N;i++){
    const v=view.end*i/N,xx=x(v);
    line(g,[xx,T],[xx,H],'#303a4077',.75,[3,4]);
    g.textAlign=i===N?'right':i===0?'left':'center';g.fillStyle=dim;
    g.fillText(v.toFixed(view.end>=20?1:2)+(i===N?' s':''),xx,H+14);
 }
 for(let point of view.events){
    if(point.type==='fill')continue;
    const u=x(point.t);
    line(g,[u,T],[u,H],point.type==='cut'?'#92a6b3aa':'#ffba6eaa',1.1,[4,4]);
 }
 data.forEach((seq,i)=>{
   g.strokeStyle=palette[i];g.lineWidth=1.7;g.lineJoin='round';g.beginPath();let open=false;
   for(let j=0;j<seq.length;j++){
     if(seq[j]===null){open=false;continue}
     const xx=x(F[j][0]),yy=y(seq[j]);
     if(open){
        if(['force','sides','vector'].includes(view.metric)||(view.metric==='H'&&F[j][0]===view.release))g.lineTo(xx,y(seq[j-1]));
        g.lineTo(xx,yy);
     }else{g.moveTo(xx,yy);open=true}
   }g.stroke();
 });
 const mark=x(view.time);
 line(g,[mark,4],[mark,H],'#e4ecefad',1.1);
 const numbers=channels.map(fn=>fn(view.current));
 let lengths=numbers.filter(v=>v!=null).map(v=>valueText(Number(v.toFixed(2))).length);
 const bw=Math.max(48,(Math.max(0,...lengths)*7)+28),bx=(mark+bw+8>R?mark-bw-7:mark+7);
 if(lengths.length){
    g.fillStyle='#080f15dd';g.fillRect(bx,T,bw,6+15*lengths.length);
    let row=0;
    numbers.forEach((v,i)=>{
      if(v==null)return;
      dot2(g,[mark,y(v)],3,palette[i],.9,'#132029');
      dot2(g,[bx+8,T+11+row*15],2.4,palette[i]);
      g.textAlign='right';g.fillStyle='#d7e2e7';g.fillText(valueText(Number(v.toFixed(2))),bx+bw-6,T+11+row*15);row++;
    });
 }
}
