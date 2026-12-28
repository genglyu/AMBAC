import * as T from 'three'
import {gearName} from './motion.js'
import {testPlate} from './plate.js'


export const labs={
  turn:{turn:'双手异向',wide:'快速转体',economy:'低耗',split:'高低分离',swap:'交叉换手',failure:'三口失效',redirect:'临时改向',inbound:'收缆改向',reserve:'反向放缆',via:'双手再展开',margin:'20 秒变向'},
  gear:{rifle:true,launcher:true,hilt:true,chain:true,axe:true},
  armed:{rifle:true,launcher:true,hilt:true},
  rush:{oblique:'斜后抛',side:'正侧抛',back:'甩向机背',gentle:'轻推',drop:'抬臂松盾',keep:'带盾对照',draw:'先取刀',powered:'边抽边冲',quick:'近距配平'},
  trim:{screen:'复合制动',spin:'消除自旋',brief:'允许短时擦流',deployed:'展开后舱'},
  guard:{ambac:'全身补偿',isolated:'只动左臂',rcs:'姿态喷口补偿',branch:'肩甲两轴 · 全身',branch_rcs:'肩甲两轴 · 喷口'},
  tether:{dual:'双手 24 m',left:'仅左手',economy:'低耗',quick:'快速',reach:'双手 32 m'}
}
export const firstCase=key=>Object.keys(labs[key])[0]
const vec=v=>new T.Vector3(...v)
const green='#62dfc7',yellow='#ffcc77'
const fmt=(v,p=2)=>Number(v).toFixed(p)
const deg=v=>fmt(v,Math.abs(v)<.001?6:Math.abs(v)<.1?4:2)
const trimNotes={
  rx78:'两侧各有前、后两个百叶窗口。同一块斜面上的两个纹理区域分别定位，肩甲和喷口跟随上臂转动。背包喷管绕模型枢轴摆动，离开遮挡区后才能点火。',
  zaku:'两台背包主喷管总摆角上限 15°，同时限制侧偏。左右各一个足底口，箭头表示实际排气方向。辅助口中有两类沿原轴线外移了 22 厘米。',
  zeong:'裙底前二、后五的喷流可分别偏转 3.9°、8°。胸前和背后各两个方口只能前后俯仰。背后方口在收拢位受裙甲遮挡。腰部圆形结构未列为喷口。',
  oggo:'每端三个圆口沿圆周相隔 120°，桶身中央还有两个圆口。端部两口与附件相交，中央两口埋在壁面内。这四处保留标记，默认不点火。',
  ball:'炮座周围有前、后、左、右四个小圆口。后向排气受上方组件遮挡，保留其几何位置并封阀。蓝色小口为上一版的几何候选。'
}
export function note(mode,key,id,s){
  if(mode==='rush'){
    if(id==='quick')return ['短程冲刺，提前稳住刀臂','与边抽边冲一样在 '+fmt(s.grip)+' 秒握柄点火。刀柄出架后，左臂平滑加速、匀速前摆、减速配平。'+fmt(s.settled)+' 秒配平，比通过 30 米早 '+fmt(1000*(s.t30-s.settled),0)+' 毫秒。左脚离盾最近 '+fmt(s.footGap*100,1)+' 厘米。']
    if(id==='powered')return ['握柄点火，推进中抽刀','同样斜后甩盾，伸手时先做小回转。左髋收窄，左右膝分别屈曲约 60° 和 51°。'+fmt(s.grip)+' 秒握柄点火，背包和足底喷口每 40 毫秒调节出力。左脚离盾最近 '+fmt(s.footGap*100,1)+' 厘米。'+fmt(s.settled)+' 秒刀尖指向航线并转为满推，'+fmt(s.t60,3)+' 秒通过 60 米。选择「左肩取刀」近看抽刀。']
    if(id==='draw')return ['斜后抛盾，越肩取刀','左手起初空着。盾向左后方脱开，左腕绕过刀柄，在 '+fmt(s.grip)+' 秒握住它，再沿刀架抽出 '+fmt(s.pull*100,1)+' 厘米。选择「左肩取刀」可近看。用 '+fmt(s.turn)+' 秒转姿并亮刃，背包与足底同时满推，'+fmt(s.t60)+' 秒通过 60 米。腕关节与初始配重均已改变，单列此案。']
    const how={
      oblique:'相对初始航向正后方，向左偏 42° 甩盾，避开左小腿。',
      back:'沿胸口反方向向左偏 25° 甩盾。机体已前倾，机背和航向正后方是两个方向。',
      side:'向左甩盾，关闭会扫到盾的左肩两口及左侧辅助口。',
      gentle:'向左轻推，降低甩臂速度，给盾留出离开脚底尾流的时间。',
      drop:'抬臂屈肘，停稳后开锁。姿态喷口使机体向右让开，随后关闭左肩两口。',
      keep:'不松盾，直接转姿。带盾质量 64.75 吨，重新求解双腿姿势和背包偏转角。'
    }
    return [id==='keep'?'带盾冲刺':labs.rush[id]+'后冲刺',how[id]+'起姿前倾 75°，用 '+fmt(s.turn)+' 秒完成三轴合成转姿 '+fmt(s.target,1)+'°。背包和脚底共六口满推 4.8 秒，沿目标方向加速度 '+fmt(s.accel)+' m/s²。自起点计 '+fmt(s.t60)+' 秒通过 60 米。回转耗剂 '+fmt(s.turnFuel)+' kg，满推段 '+fmt(s.burstFuel,1)+' kg，按恒定质量估算。']
  }
  if(mode==='armed'){
    if(s.impact){
      const a=s.impact
      const recovery=s.braking?'沿用撞击后的关节状态，避盾刹停耗剂 '+fmt(s.stop.fuel,3)+' kg。':'滑行结束时机身偏转 '+fmt(a.residual,2)+'°。勾选接续制动可查看恢复。'
      return ['提前 80 毫秒开锁','盾牌在 '+fmt(a.release,3)+' 秒开锁，约在 '+fmt(a.first,3)+' 秒撞上支架。圆形接头模型收到 '+fmt(a.impulse/1000,3)+' 千牛秒冲量，机体速度矢量改变 '+fmt(a.delta,4)+' m/s。力学视图展示接触代理，最大压入 '+fmt(a.depth,2)+' 毫米，未模拟损伤。'+recovery]
    }
    const action={
      standard:'保留上臂 53° 内旋限制，用较短的护胸路线后大力甩盾。',
      throw:'在甩臂中点开锁，盾牌向左飞出，机身获得向右的速度。',
      gentle:'把机身侧移目标减半，重新求解关节速度，保持同一开锁时刻。',
      keep:'以大力甩盾的动作挥臂，全程锁住盾。收臂后侧移速度归零。',
      open:'手臂静止时开锁，没有额外弹射力。两者速度相同，盾仍停在接口旁。'
    }[s.action]
    const after=s.braking?'滑行 4 秒后启用喷口制动，避开左侧三条能扫到盾的尾流。刹停耗剂 '+fmt(s.stop.fuel,3)+' kg。':'全程不点火。'
    return [gearName(key,id)+'与左臂抛盾',action+'右手装备按 1.5 吨估计。左前臂固定 3 吨盾，惯量按均质包围盒计算。护胸时左上臂内旋 '+fmt(-s.twist,1)+'°，盾的实测网格覆盖测试窗 '+fmt(100*s.cover,1)+'%（包围盒 '+fmt(100*s.proxyCover,1)+'%），不能用来估计防护强度。甩臂阶段关节正功 '+fmt(s.stroke,1)+' kJ，滑行时机身速度 '+fmt(s.recoil,2)+' m/s。'+after]
  }
  if(mode==='turn'){
    const reason=s.via?s.via.direction+(id==='margin'?' 未参与调参。':' 方向。')+fmt(s.update[1])+' 秒接入，用 '+fmt(s.keys[1]-s.update[1],1)+' 秒把速度调整到（'+s.via.velocity.map(v=>fmt(v,3)).join('，')+'）m/s。两手先减速，再放缆，'+fmt(s.via.t)+' 秒通过轴向 '+s.via.offsets.map(x=>fmt(x[0],1)).join('、')+' 米的中间点。左右误差 '+s.via.error.map(e=>fmt(1000*e,2)).join('、')+' 毫米。':
      s.payout?'两手都在回收时，母机在 '+fmt(s.update[1])+' 秒接入新航向，手部关机推迟 '+fmt(s.payout.delay,1)+' 秒。左卷扬在 '+fmt(s.payout.t[0])+' 至 '+fmt(s.payout.t[2])+' 秒重新放出 '+fmt(s.payout.meters)+' 米，保持拉力。此时右侧还在收缆。':
      id==='inbound'?'两侧已开始收缆。'+fmt(s.update[0])+' 秒收到改向指令，'+fmt(s.update[1])+' 秒接入，重算移动接口和两手的关机点。母机在 '+fmt(s.keys[1])+' 秒完成变向。两手先按惯性系规划，分别在 '+s.settle.map(v=>fmt(v)).join('、')+' 秒恢复相对接口跟踪。':
      s.update?'在 '+fmt(s.update[0])+' 秒收到改向指令，'+fmt(s.update[1])+' 秒接入新的速度与角速度目标。两手都重算了关机点。':
      id==='swap'?'原指派会让两条缆线相交。放出前将两个目标互换，目标在母机坐标中的位置不变。':
      id==='failure'?'关闭胸前两个喷口和一个辅助口后重新分配推力。':
      id==='wide'?'将四个手部喷口的预偏角从 27° 调至 28.5°，缩短张力回落时间，避开母机。':''
    return ['母机继续变向，双手分别回收',
      reason+'两臂保持制动。左、右手沿各自轴向伸出 '+s.schedule.l.distance+' 和 '+s.schedule.r.distance+' 米。母机航程 '+fmt(s.arc)+' 米，速度方向改变 '+fmt(s.turn,1)+'°，机身实际转过 '+fmt(s.tilt,1)+'°。手部关阀后滑向预测的接口位置，进入导向套后再锁合。'+
      '两缆净距下界 '+fmt(s.minGap)+' 米，相对绕转最大 '+fmt(s.maxBraid)+'°。红线连接同一时刻的导缆点，线宽已放大。彩色航迹表示三个质心在不同时刻的位置。'+
      (s.stress[1]?'另有 '+s.stress[0]+' / '+s.stress[1]+' 组参数扰动通过。':'')]
  }
  if(mode==='gear'){
    if(s.still)return ['链锤展开尺寸','原模型中的链条呈展开状态。力学视图只画两端的测量标尺。链条未计入刚体惯量，此页没有施力或摆动试验。']
    return [gearName(key,id)+'与无推进剂配平','右手的握持姿势固定，肩、肘用 3 秒抬起装备，0.4 秒后关闭关节驱动，再自由漂移 2 秒。每件装备假设 '+fmt(s.mass/1000,1)+' 吨，以六段包围盒估计惯量。沿用空手动作时机身偏转 '+fmt(s.reuse)+'°，重新配平后峰值 '+fmt(s.corrected,7)+'°。两种动作都关闭所有喷口。握持接触与指节细节未参与计算。']
  }
  if(mode==='tether')return ['有线手部的放出与回收',
    '母机锁住双臂，缆绳只传递拉力。退销后用四个矩形口配合卷扬，沿轴向伸出 '+s.reach+' 米并横移 1 米。先回到轴线，再关手部喷口滑入导向套。最后一帧为机械锁合，随后另验了两秒无动力漂移。连线画出两个导缆点之间的弦，线宽已放大。']
  if(mode==='guard')return [id.startsWith('branch')?'肩甲随俯仰与外展，独立于上臂扭转':'肩甲随上臂旋转，盾牌跟随前臂',
    '这组早期对照保留 3 吨矩形载荷。新盾见「持械抛盾」。先外展绕开躯干，再屈肘和转动前臂。左肩双口在 '+fmt(s.clear)+' 秒后均无遮挡。按初始正前方向投影，终点覆盖 2.7 × 4.5 米测试窗的 '+fmt(100*s.cover,1)+'%。'+
    (id==='ambac'||id==='branch'?'按当前惯量逐步配平角动量，右臂和双腿一同作动，所有喷口关闭。':id==='isolated'?'其余关节保持原角度，机体随之转动，结束时未恢复原朝向。':'其余关节保持原角度，姿态喷口消除转动。该组采用较慢的 10 秒动作。')]
  const check=s?.intercept?'左背包尾流擦过左足。另以 5 ms 步长复算，均匀分布下回传约 '+fmt(s.intercept.uniform_2,3)+' N·s，轴心集中时约 '+fmt(s.intercept.centre_2,3)+' N·s。':''
  return ['修订后的喷口与阀控',trimNotes[key]+(id==='deployed'?'试验性地将后舱展开 48°，再前后微调 12°。':id==='brief'?'允许外缘短暂擦过机体，限制累计阀秒、等效满推时间和峰值。核心区仍禁入，未模拟热传递。'+check:'此工况要求开启的喷口尾流避开机体。')]
}
export function phase(mode,z,i){
  const s=z.summary,t=z.t[i]
  if(mode==='rush'&&s.settled&&t>=s.reach&&t<s.settled)
    return t<s.grip?'伸手与回转':t<s.withdrawn?'点火抽刀':t<s.blade?'加速前摆':'亮刃配平'
  if(mode==='rush'&&s.grip&&t>=s.reach&&t<s.withdrawn)return t<s.grip?'越肩取刀':'握柄抽刀'
  if(mode==='rush')return t<s.release?(s.action==='drop'?'屈肘抬盾':'预摆蓄势'):
    t<s.start?'脱盾收臂':t<s.blade?'复合回转':t<s.ignition?'转腕亮刃':t<s.time?'六口满推':'关机滑行'
  if(mode==='armed'){
    if(t<s.guard)return '屈肘转盾'
    if(t<s.guard+s.hold)return '护住胸前'
    if(t<s.start)return '回到预备位'
    if(s.braking&&t>=s.end)return t>=s.stop.cut?'制动后滑行':'避盾制动'
    if(s.impact&&t>=s.impact.release){
      if(t<s.impact.first)return '提前开锁'
      if(t<=s.impact.last)return '盾牌与支架接触'
      return t<s.time?'二次分离 · 收臂':'撞后滑行'
    }
    if(s.action==='open')return z.free[i]?'已开锁 · 同速漂移':'静止待开锁'
    if(t>=s.time)return s.release?'分离滑行':'带盾静止'
    if(t===s.mid)return s.release?'开锁离臂':'保持锁定'
    return t<s.mid?'甩臂加速':s.release?'收臂配平':'带盾收臂'
  }
  if(mode==='gear')return s.still?'静态标尺':t>=s.time?'无动力保持':t>=s.route?'停止作动':'抬起右臂'
  if(mode==='turn'){
    const a=s.schedule
    if(t>=s.time)return '机械锁合'
    if(t>=s.latch-1e-5)return '双侧捕获'
    if(t>=Math.min(...Object.values(s.capture)))return '单侧捕获'
    if(t>=Math.max(a.l.end,a.r.end)-1e-5)return '关阀滑入'
    if(s.via&&Math.abs(t-s.via.t)<1e-5)return '再次展开'
    if(s.via&&t>=s.update[1]&&t<s.via.t&&z.lines.l.drive[i]>0&&z.lines.r.drive[i]>0)return '两侧放缆'
    if(s.payout&&t>=s.payout.t[0]-1e-5&&t<s.payout.t[2]-1e-5)return '左放右收'
    if(t>=Math.min(a.l.end,a.r.end)-1e-5)return '单侧滑入'
    if(s.settle&&t>=s.settle[0]-1e-5)return t<s.settle[1]-1e-5?'左手跟踪接口':'双手跟踪接口'
    if(t>=s.keys[1]-1e-5)return '旋转回收'
    if(s.update&&t>=s.update[0]-1e-5){
      if(t<s.update[1]-1e-5)return '收到指令'
      if(s.update[1]>=Math.max(a.l.retract,a.r.retract))return '收缆改向'
      if(t<Math.min(a.l.retract,a.r.retract))return '更改航向'
    }
    if(t>=Math.min(a.l.retract,a.r.retract)-1e-5)return '变向收缆'
    if(t>=Math.max(a.l.hold,a.r.hold))return '双侧驻留'
    if(t>=a.l.start)return '异向伸出'
    return t<s.out?'退销':'放缆'
  }
  if(mode==='tether'){
    const a=s.schedule
    if(t>=s.time)return '机械锁合'
    if(t>=s.latch)return '柔性捕获'
    if(t>=a.end)return '关阀滑入'
    if(t>=a.align)return '对准接口'
    if(t>=a.retract)return '收缆返航'
    if(t>=a.hold)return '横移驻留'
    if(t>=a.start)return '矢量推进'
    return t<s.out?'退销':'放缆'
  }
  if(t>=s.time)return '无动力保持'
  if(mode==='guard')return t>=s.route?'消除余速':t<s.route/2?'抬臂外展':'屈肘转盾'
  return grazing(z,i)?'尾流擦过':'姿态制动'
}
export function grazing(z,i){
  if(!z?.summary.hit)return false
  const t=z.t[i]
  return Object.entries(z.summary.hit.pairs).some(([k,p])=>
    p.peak_N>1&&t>=p.first_s-1e-7&&t<p.last_s-1e-7)
}
export function stops(mode,z){
  const s=z.summary
  if(mode==='rush'&&s.settled)return [[s.release,'松盾'],[s.reach,'伸手回转'],[s.grip,'握柄点火'],[s.withdrawn,'抽出'],[s.blade,'亮刃'],[s.settled,'配平'],[s.t30,'30 米'],[s.t60,'60 米'],[s.time,'关机'],[z.t.at(-1),'滑行结束']].sort((a,b)=>a[0]-b[0])
  if(mode==='rush')return [...(s.release==null?[]:[[s.release,'松盾']]),...(s.grip?[[s.reach,'伸手'],[s.grip,'握柄'],[s.start,'抽出']]:[]),[s.start+.36,'回转'],[s.blade,'亮刃'],[s.ignition,'点火'],[s.t30,'30 米'],[s.t60,'60 米'],[s.time,'关机'],[z.t.at(-1),'滑行结束']]
  if(mode==='armed')return [[s.guard,'护胸'],[s.start,'预备'],...(['open','gentle'].includes(s.action)?[]:[[s.nearest,'最近点']]),
    ...(s.impact?[[s.impact.release,'早开'],[s.impact.first,'撞扣'],[s.impact.last,'脱开']]:[[s.mid,s.release?'开锁':'保持锁定']]),
    [s.time,'断力'],[s.end,s.braking?'制动开始':'滑行结束'],
    ...(s.braking?[[s.stop.cut,'关阀'],[z.t.at(-1),'结束']]:[])].sort((a,b)=>a[0]-b[0])
  if(mode==='turn'){
    const {l,r}=s.schedule
    return [[l.start,'点火'],[r.hold,'右驻留'],[l.hold,'左驻留'],...(s.update?[[s.update[0],'新指令'],[s.update[1],'接入']]:[]),[r.retract,'右收缆'],[l.retract,'左收缆'],
      [s.keys[1],'变向完成'],...(s.via?[[s.via.t,'中间点']]:[]),...(s.payout?[[s.payout.t[1],'左放右收'],[s.payout.t[2],'左侧换向']]:[]),...(s.settle?[[s.settle[0],'左跟踪'],[s.settle[1],'右跟踪']]:[]),[l.end,'左滑入'],[r.end,'右滑入'],[s.capture.l,'左捕获'],[s.capture.r,'右捕获'],[s.time,'锁合']].sort((a,b)=>a[0]-b[0])
  }
  if(mode==='gear')return [[1.5,'抬臂'],[s.route,'就位'],[s.time,'关节断力'],[z.t.at(-1),'滑行结束']]
  if(mode==='tether'){
    const a=s.schedule
    return [[s.out,'退销'],[a.start,'点火'],[a.hold,'驻留'],[a.retract,'回收'],[a.end,'滑入'],[s.latch,'捕获'],[s.time,'锁合']]
  }
  const end=[[s.time,'关机'],[z.t.at(-1),'滑行结束']]
  if(mode==='guard')return [[s.clear,'肩口让开'],[s.route/2,'外展'],[s.route*.8,'转盾'],[s.route,'就位'],...end]
  const on=z.t.findIndex((_,i)=>grazing(z,i))
  return [...(on<0?[]:[[z.t[on],'擦流']]),[s.time*.2,'制动'],[s.time*.5,'转姿'],...end]
}
export function measures(mode,z,i,selected){
  const s=z.summary
  if(mode==='rush')return [['机身速度',fmt(z.speed[i]),'m/s'],['沿航向位移',fmt(z.along[i]),'m'],[
    ['左臂 / 左手',(z.free[i]?'已脱盾':'锁盾')+' / '+(z.lit[i]?'亮刃':s.grip?(z.grasped[i]?'握柄':'空手'):'待机')],
    ['盾速 / 盾自旋',z.free[i]?fmt(s.shieldSpeed)+' m/s · '+fmt(s.shieldSpin,1)+'°/s':'随左臂'],
    ['盾至机体及装备（除锁扣）',fmt(z.gap[i],3)+' m'],
    ['姿态误差 / 刀轴偏角',deg(z.error[i])+'° / '+(s.grip&&!z.grasped[i]?'未握柄':deg(z.aim[i])+'°')],
    ['机身角速度',deg(z.spin[i])+' °/s'],
    ['累计推进剂 / 关节正功',fmt(z.fuel[i],1)+' kg / '+fmt(z.work[i],1)+' kJ']
  ]]
  if(mode==='armed'){
    const signed=n=>fmt(Math.abs(n)<.0005?0:n,3)
    return [['机身 Y 速度',signed(z.coreY[i]),'m/s'],['盾 Y 速度',signed(z.shieldY[i]),'m/s'],[
      ['左臂锁扣',z.free[i]?'已开锁':'锁定'],['护胸投影覆盖率',fmt(100*s.cover,1)+'%'],['机身偏转 / 盾自旋',fmt(z.angle[i],2)+'° / '+fmt(z.shieldSpin[i],1)+'°/s'],
      ['盾至机体及装备（除锁扣）',fmt(z.gap[i],3)+' m'],
      ...(s.impact?[['接触净冲量',fmt(z.contact[i],1)+' N·s']]:[]),
      ['肩口畅通 · 左 / 右',z.clear[i].slice(0,2).filter(Boolean).length+' / '+z.clear[i].slice(2).filter(Boolean).length+'（各 2）'],
      ['左肘 / 前臂旋转',fmt(z.q[i][3]*180/Math.PI,1)+'° / '+fmt(z.q[i][4]*180/Math.PI,1)+'°'],
      ['累计关节正功',fmt(z.work[i],1)+' kJ'],['累计推进剂',fmt(z.fuel[i],3)+' kg']
    ]]
  }
  if(mode==='turn'){
    const l=z.lines.l,r=z.lines.r
    return [['母机速度',fmt(z.speed[i],3),'m/s'],['角速度',fmt(z.spin[i],3),'°/s'],[
      ['实际转角 / 误差',fmt(z.angle[i],2)+'° / '+deg(z.error[i])+'°'],
      ['左 / 右缆长',fmt(l.paid[i])+' / '+fmt(r.paid[i])+' m'],
      ['收缆速度（放出为负）',fmt(-l.drive[i])+' / '+fmt(-r.drive[i])+' m/s'],
      ['左 / 右张力',fmt(l.force[i],3)+' / '+fmt(r.force[i],3)+' kN'],
      ['左 / 右最大端口偏角',fmt(l.bend[i])+'° / '+fmt(r.bend[i])+'°'],
      ['两缆净距下界',fmt(z.gap[i],3)+' m'],['相对绕转',fmt(z.braid[i],3)+'°'],
      ['累计推进剂',fmt(z.fuel[i])+' kg']
    ]]
  }
  if(mode==='gear'){
    if(s.still)return [['最大跨度',fmt(s.span),'m'],['状态','展开',''],[['动力学','未计入'],['连接点','右手挂点']]]
    return [['机身偏转',deg(z.angle[i]),'°'],['累计正功',fmt(z.work[i]),'kJ'],[
      ['假设载荷',fmt(s.mass/1000,1)+' t'],['最大跨度',fmt(s.span)+' m'],
      ['沿用动作峰值',fmt(s.reuse,3)+'°'],['重新配平峰值',fmt(s.corrected,7)+'°'],
      ['载荷最小净距',fmt(1000*s.gap,1)+' mm'],['推进剂','0 kg']
    ]]
  }
  if(mode==='tether'){
    const side=selected?.endsWith('_r')&&z.lines.r?'r':'l',g=z.lines[side]
    const tag=side==='l'?'左':'右'
    return [[tag+'缆张力',fmt(g.force[i],3),'kN'],['放缆长度',fmt(g.paid[i]),'m'],[
      ['母机姿态偏差',deg(z.angle[i])+' °'],['卷扬速度',fmt(g.drive[i],3)+' m/s'],
      [tag+'手离轴距离',fmt(g.radius[i]*1000,1)+' mm'],['累计推进剂',fmt(z.fuel[i])+' kg']
    ]]
  }
  if(mode==='guard')return [['机身偏转',deg(z.angle[i]),'°'],['关节正功',fmt(z.work[i],1),'kJ'],[
    ['左肩无遮挡',z.clear[i].filter(x=>x).length+' / 2'],['屈肘 / 旋前臂',fmt(z.q[i][3]*180/Math.PI,1)+'° / '+fmt(z.q[i][4]*180/Math.PI,1)+'°'],
    ['累计推进剂',fmt(z.fuel[i])+' kg'],['全程偏差峰值',deg(s.peak)+' °']
  ]]
  const pairs=Object.values(s.hit.pairs)
  const edge=s.hit.jet_s?fmt(s.hit.jet_s*1000,0)+' ms':'无'
  return [['质心速度',fmt(z.speed[i],3),'m/s'],['机身角速度',fmt(z.spin[i],3),'°/s'],[
    ['累计推进剂',fmt(z.fuel[i])+' kg'],['关节正功',fmt(z.work[i],1)+' kJ'],
    ['全程外缘擦流',edge],...(pairs.length?[['擦流时峰值阀力',fmt(Math.max(...pairs.map(p=>p.peak_N))/1000,5)+' kN']]:[])
  ]]
}

// Matched vertical scales for the two reels. The horizontal coordinates use
// actual seconds, including the denser samples at peaks and near the sockets.
export function chart(mode,z,metric='force'){
  const drive=mode==='turn'&&metric==='drive'
  const bend=mode==='turn'&&metric==='bend'
  const channels=drive?[[z.lines.l.drive.map(x=>-x),'左收缆','m/s'],[z.lines.r.drive.map(x=>-x),'右收缆','m/s']]:
    bend?[[z.lines.l.bend,'左端偏角','°'],[z.lines.r.bend,'右端偏角','°']]:
    mode==='turn'?[[z.lines.l.force,'左缆张力','kN'],[z.lines.r.force,'右缆张力','kN']]:
    mode==='rush'?[[z.speed,'机身速度','m/s'],[z.error,'姿态误差','°']]:
    mode==='armed'?[[z.coreY,'机身 Y 速度','m/s'],[z.angle,'机身偏转','°']]:
    mode==='gear'?[[z.work,'关节正功','kJ'],[z.angle,'机身偏转','°']]:
    mode==='tether'?[[z.lines.l.force,'左缆张力','kN'],[z.angle,'姿态偏差','°']]:
    mode==='guard'?[[z.work,'关节正功','kJ'],[z.angle,'机身偏转','°']]:
    [[z.speed,'质心速度','m/s'],[z.spin,'角速度','°/s']]
  const time=z.t.at(-1),d=document.querySelector('#trace')
  const colors=[green,yellow]
  const peak=channels.map(([v])=>Math.max(...v.map(Math.abs),1e-8))
  const common=drive?Math.max(...channels.map(([v])=>Math.max(...v.map(Math.abs)))):bend?20:Math.max(...peak)
  const armed=mode==='armed'
  const y=(x,j)=>armed?32-27*x/Math.max(j===0?.2:1,peak[j]):drive?32-27*x/common:59-54*x/(mode==='turn'?common:peak[j])
  const hint=mode==='rush'?(z.summary.settled?'色带为主推进段':'色带为满推段'):armed?'中线为零 · 虚线为甩臂中点':drive?'上收下放 · 中线为零':bend?'两端取较大值 · 上限 20°':''
  const band=mode==='rush'?[z.summary.ignition,0,z.summary.time]:mode==='turn'&&z.summary.payout?.t
  const region=band?'<rect x="'+band[0]*700/time+'" y="0" width="'+(band[2]-band[0])*700/time+'" height="64" fill="#ffcf8c20"/>':''
  d.innerHTML='<div>'+channels.map(([v,n,u],j)=>'<span style="--trace:'+colors[j]+'">'+n+'峰值 '+deg(peak[j])+' '+u+'</span>').join('')+(hint?'<b>'+hint+'</b>':'')+'</div>'+
   '<svg viewBox="0 0 700 64" preserveAspectRatio="none" aria-hidden="true">'+region+
   '<path d="M0,5H700M0,32H700M0,59H700" stroke="#7694a44d"/>'+
   (armed?'<path d="M'+(z.summary.mid*700/time)+',0v64" stroke="#cad6e0" stroke-dasharray="3 3"/>':'')+
   (drive||bend?'<path d="M0,'+(drive?32:5)+'H700" stroke="'+(drive?'#d0dde2':'#ff9589')+'" stroke-dasharray="4 3"/>':'')+
   channels.map(([v],j)=>'<polyline vector-effect="non-scaling-stroke" stroke-width="1.7" fill="none" stroke="'+colors[j]+'" points="'+v.map((a,i)=>fmt(z.t[i]*700/time,2)+','+fmt(y(a,j),2)).join(' ')+'"/>').join('')+
   '<line id="needle" x1="0" x2="0" y1="0" y2="64" vector-effect="non-scaling-stroke" stroke="#fff" stroke-width="2"/></svg>'
}
export function accessories(hull){
  const flying=testPlate(hull)
  const lines={}
  const lineMaterial=new T.MeshBasicMaterial({color:'#b6eaf1'})
  for (const s of ['l','r']){
    const line=new T.Mesh(new T.CylinderGeometry(.048,.048,1,10),lineMaterial.clone())
    hull.add(line);lines[s]=line
  }
  const shield=new T.Group()
  const plate=new T.Mesh(new T.BoxGeometry(),new T.MeshStandardMaterial({color:'#356786',roughness:.52,metalness:.15,transparent:true,opacity:.64,depthWrite:false}))
  plate.add(new T.LineSegments(new T.EdgesGeometry(plate.geometry),new T.LineBasicMaterial({color:'#94c2dc'})))
  shield.add(plate)
  shield.matrixAutoUpdate=false
  hull.add(shield)
  return function place(z,i,pose,pc,rig,style){
    for(const [s,line]of Object.entries(lines)){
      const g=z?.lines?.[s]
      line.visible=!!g
      if(!g)continue
      const a=vec(g.start[i]),b=vec(g.end[i])
      line.position.copy(a).lerp(b,.5)
      line.scale.y=b.distanceTo(a)
      line.quaternion.setFromUnitVectors(new T.Vector3(0,1,0),b.sub(a).normalize())
      if(z.tracks){
        line.material.color.set('#ff8974')
        line.scale.x=line.scale.z=1.45
      }else{
        line.material.color.set('#96dbe7').lerp(new T.Color(yellow),Math.min(1,g.force[i]/8))
        line.scale.x=line.scale.z=1
      }
    }
    shield.visible=!!pc&&!z?.plate
    if(shield.visible){
      shield.matrix.copy(pose.get('fore_l'))
      shield.matrixWorldNeedsUpdate=true
      plate.scale.copy(vec(pc.size))
      plate.position.copy(vec(pc.center))
    }
    return flying(z,i,pose,rig,style)
  }
}

// Rank a fixed set of two-clock, mesh-verified controls. Each row replays
// the actual trajectory, including the paid-out line and soft-capture gate.
export function trade(data,current,onPick){
  const get=id=>document.getElementById(id)
  const knobs=[...get('weights').querySelectorAll('input')]
  const styles={balanced:'均衡',rapid:'优先缩短时间',economical:'优先省推进剂'}
  const buttons=get('trade-presets')
  const ordered=[...data.designs].sort((a,b)=>a.cost[1]-b.cost[1])
  const codes=new Map(ordered.map((d,j)=>[d.ref,'P'+(j+1)]))
  const currentRow=ordered.find(d=>d.ref===current)
  get('trade-value').textContent=currentRow?'正在回放 '+codes.get(current):'调节权重'
  if(currentRow&&!Object.hasOwn(labs.tether,current))get('trade').open=true
  get('trade-hint').textContent='均为 24 米伸出、1 米横移、驻留 1.6 秒。'+data.count+' 组中 '+data.accepted+' 组通过，只在 '+ordered.length+' 个非支配方案中筛选。余量为 45 mm 减去基准和六组扰动中的最大进销偏差。三项代价分别除以 '+data.scales[0]+' kg、'+data.scales[1]+' s、'+data.scales[2]+' kJ 后取加权平均。点选一行回放。'
  const result=get('trade-best'),rows=get('trade-plans')
  const reserve=get('reserve')
  function update(){
    const w=knobs.map(e=>Number(e.value)),sum=w.reduce((a,b)=>a+b)
    const floor=Number(reserve.value)
    reserve.parentNode.querySelector('output').value=floor+' mm'
    knobs.forEach((k,i)=>{k.parentNode.querySelector('output').value=w[i]})
    for(const b of buttons.children)b.setAttribute('aria-pressed',data.weights[b.dataset.mode].every((v,i)=>v===w[i]))
    rows.replaceChildren()
    if(!sum){
      result.dataset.ref=''
      result.textContent='请将至少一项权重调到 1 或更高。'
      return
    }
    const score=d=>d.cost.reduce((a,v,i)=>a+w[i]*v/data.scales[i],0)/sum
    const ranked=ordered.filter(d=>floor===0||d.margin!=null&&d.margin>=floor).sort((a,b)=>score(a)-score(b))
    if(!ranked.length){
      result.dataset.ref=''
      result.textContent='这八组中没有方案满足当前余量，已保留原回放。'
      return
    }
    const best=ranked[0]
    result.dataset.ref=best.ref
    result.textContent='最低代价为 '+codes.get(best.ref)+'，张力偏置 '+fmt(best.pull/1000,1)+' kN，回程末速指令 '+fmt(best.arrival)+' m/s。'
    const labels=['方案','耗剂 kg','时间 s','正功 kJ','余量 mm','代价']
    const line=(ele,cells)=>{for(const v of cells){const s=document.createElement('span');s.textContent=v;ele.append(s)}rows.append(ele)}
    line(document.createElement('div'),labels)
    for(const d of ranked){
      const b=document.createElement('button')
      b.type='button'
      b.dataset.ref=d.ref
      b.setAttribute('aria-pressed',d.ref===current)
      b.setAttribute('aria-label','回放 '+codes.get(d.ref)+'，'+fmt(d.cost[0])+' 千克，'+fmt(d.cost[1])+' 秒，'+fmt(d.cost[2])+' 千焦，代价 '+fmt(score(d),3))
      b.onclick=()=>{
        onPick(d.ref)
        document.getElementById('stage').scrollIntoView({block:'nearest'})
      }
      line(b,[codes.get(d.ref),...d.cost.map(v=>fmt(v)),d.margin==null?'—':fmt(d.margin,1),fmt(score(d),3)])
    }
  }
  buttons.replaceChildren()
  for(const [k,label] of Object.entries(styles)){
    const b=document.createElement('button')
    b.type='button';b.dataset.mode=k;b.textContent=label
    b.onclick=()=>{knobs.forEach((e,i)=>{e.value=data.weights[k][i]});update()}
    buttons.append(b)
  }
  for(const s of knobs)s.oninput=update
  reserve.oninput=update
  update()
}
