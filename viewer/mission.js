const $=id=>document.getElementById(id);
const inputs=['wf','we','wt'];
const color=['#6bc5d9','#e4e7e8','#ff5842'];
export const spatial=c=>c.rig==='spatial';
export function weights(){
  return inputs.map((key,i)=>Math.max(i===2?.01:0,Math.min(100,Number($(key).value)||0)));
}
function cost(c){
  const values=weights();
  const s=c.stats;
  return [values[0]*s.propellant_kg/10, values[1]*s.positive_work_J/250000, values[2]*s.duration_s/10];
}
export const loss=c=>cost(c).reduce((a,b)=>a+b,0);
export function comparable(c,d){
  if(c.switchAt||d.switchAt)return c===d;
  const close=(a,b)=>Math.abs(a.reduce((x,v,j)=>x+v*b[j],0))>1-1e-10;
  return close(c.goalQuat,d.goalQuat)&&close(c.startQuat,d.startQuat)&&
    c.initialSpin.every((v,i)=>Math.abs(v-d.initialSpin[i])<1e-7)&&
    ['torque_cap_Nm','rate_cap_deg_s','closed','fixed_axes','hold_s'].every(k=>c.stats[k]===d.stats[k]);
}
export function score(c){
  const terms=cost(c), total=loss(c);
  $('lossValue').replaceChildren();
  for(let i=0;i<3;i++){
    const e=document.createElement('span');
    e.textContent=terms[i].toFixed(3);e.style.color=color[i];
    $('lossValue').append(e, i===2?' = ':' + ');
    const el=$('costStrip').children[i];
    el.style.width=100*terms[i]/total+'%';el.style.background=color[i];
  }
  $('lossValue').append(total.toFixed(3));
  for(const b of $('presets').querySelectorAll('button')){
    b.setAttribute('aria-pressed',b.dataset.w===weights().join(','));
  }
}
export function connectPlanner({current,insert,refresh,pause}){
  const modal=$('planner'), form=$('flightForm'), fields=form.elements;
  const online=!!document.documentElement.dataset.planner;
  $('offline').hidden=online;
  if(!online)$('solve').textContent='复制命令';
  const setWeights=arr=>inputs.forEach((key,i)=>$(key).value=String(arr[i]));
  inputs.forEach(id=>$(id).addEventListener('input',refresh));
  $('presets').onclick=e=>{
    const b=e.target.closest('button');if(!b)return;
    setWeights(b.dataset.w.split(',').map(Number));refresh();
  };
  function params(){
    const raw=new FormData(form);
    const nums=names=>names.split(' ').map(k=>Number(raw.get(k)));
    return {start:nums('az ay ax'),spin:nums('wx wy wz'),goal:nums('yaw pitch roll'),weights:nums('fuel work seconds'),
            cap:+raw.get('cap'),rate:+raw.get('rate'),mode:raw.get('motor'),reset:raw.get('reset')==='yes',
            lock:raw.has('lock'),fixed_axes:raw.has('fixed'),multistart:raw.has('multi'),refine:+raw.get('refine')};
  }
  function command(){
    const v=params();
    return '.venv/bin/python -m ambac turn --start '+v.start.join(' ')+' --goal '+v.goal.join(' ')+
        ' --omega '+v.spin.join(' ')+' --weights '+v.weights.join(' ')+' --mode '+v.mode+' --cap '+v.cap+' --rate '+v.rate+
        ' --refine '+v.refine+(v.reset?'':' --allow-bent')+(v.lock?' --lock-bends':'')+
        (v.fixed_axes?' --fixed-axes':'')+(v.multistart?' --multistart':'');
  }
  form.oninput=()=>$('command').textContent=command();
  $('openPlanner').onclick=()=>{
    const c=current(); pause();
    if(spatial(c)) {
      const keys='yaw pitch roll az ay ax wx wy wz fuel work seconds cap rate'.split(' ');
      const vals=[...c.targetEuler,...c.startEuler,...c.initialSpin,...weights(),c.stats.torque_cap_Nm/1000,c.stats.rate_cap_deg_s];
      keys.forEach((key,i)=>fields.namedItem(key).value=vals[i]);
      fields.namedItem('reset').value=c.stats.closed?'yes':'no';
      fields.namedItem('lock').checked=c.stats.lock_bends;
      fields.namedItem('fixed').checked=!!c.stats.fixed_axes;
    }
    $('command').textContent=command();
    $('status').textContent='';
    modal.showModal();
  };
  $('dismiss').onclick=()=>modal.close();
  // The directional map links to a prefilled form, never to an automatic run.
  const link=new URLSearchParams(location.hash.slice(1));
  const target=(link.get('aim')||'').split(',').map(Number);
  if(target.length===3&&target.every(Number.isFinite)&&['ambac','hybrid','jets'].includes(link.get('source'))){
    $('openPlanner').click();
    const keys=['yaw','pitch','roll','az','ay','ax','wx','wy','wz','fuel','work','seconds','refine','motor'];
    const vals=[...target,0,0,0,0,0,0,0,0,1,link.get('refine')==='36'?36:0,link.get('source')];
    keys.forEach((key,i)=>fields.namedItem(key).value=String(vals[i]));
    $('command').textContent=command();
  }
  form.onsubmit=async e=>{
    e.preventDefault();
    if(!online){
      try{await navigator.clipboard.writeText(command());$('status').textContent='命令已复制';}
      catch{
        const r=document.createRange();r.selectNodeContents($('command'));
        getSelection().removeAllRanges();getSelection().addRange(r);
        $('status').textContent='命令已选中，可手动复制';
      }
      return;
    }
    const request=params();
    $('solve').disabled=true;
    $('status').textContent='正在规划动作并用 MuJoCo 验证停稳状态…';
    try{
      const res=await fetch('/solve',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(request)});
      const data=await res.json();
      if(!res.ok)throw new Error(data.error||'本次动作没有通过验证');
      setWeights(request.weights);
      insert(data);modal.close();
    }catch(err){$('status').textContent='求解失败，'+err.message;}
    finally{$('solve').disabled=false;}
  };
}
