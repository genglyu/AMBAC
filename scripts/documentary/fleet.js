import { g, clamp, lerp, phase, draw3 } from './studio.js'
import {
  tx,
  num,
  tag,
  small,
  line,
  arrow,
  stage,
  ink,
  box,
  circle,
  dial,
  title,
  readout,
  timer,
  point,
  paper,
  teal,
  orange,
  pale,
  mute,
  blue,
  rule,
  red,
  colors,
  strains,
  keys,
  ids,
  names,
} from './draw.js'
const size = [34, 34, 38, 36, 30]
const shift = [-1, -0.9, -2, -0.7, -0.8]
const channels = [
  [
    ['shoulder_fore_l', 'shoulder_aft_l'],
    [0.45, 1, 0.12],
    [0, 1.2, 4.38],
    11.6,
    '左肩侧面  /  两道百叶窗',
  ],
  [['main_l', 'main_r'], [-1, -0.33, -0.6], [-1, 0, 3.32], 12.4, '背包主喷口  /  双轴偏转'],
  [
    ['crown_fore', 'crown_l', 'crown_r', 'crown_aft'],
    [-0.4, -0.25, 1],
    [0, 0, 3.35],
    13.7,
    '炮座四向喷口  /  后向通道关闭',
  ],
  [
    ['front_l', 'front_r', 'aft_0', 'aft_1', 'aft_2', 'aft_3', 'aft_4'],
    [-0.3, -0.1, -1],
    [0, 0, -3.1],
    26.4,
    '裙底七个主喷口  /  前二、后五',
  ],
  [
    ['barrel_top_l', 'barrel_fore_l', 'barrel_aft_l', 'barrel_center_l', 'barrel_center_r'],
    [0.21, 1, 0.3],
    [0, 0, 0.1],
    18.5,
    '两端各三个圆口  /  筒身中央两个',
  ],
]
const mass = (n) => (n / 1000).toFixed(n % 1000 ? 1 : 0)
const metric = (d, k, tag = 'swing') => d.fields.find((x) => x.id === k && x.mode === tag)
const cn = (n) => n.toLocaleString('en-US')
const words = (k) => (k === 'dry' ? '纯肢体' : k === 'jets' ? '只用喷口' : '协同')
const centered = (s, x, y, sz = 31, c = pale, w = 500) => tx(s, x, y, sz, c, w, 'center')
const period = (s, t0, t1) => clamp((s - t0) / (t1 - t0))
const clips = (v, a, b) => phase(v, a, a + 0.04) * (1 - phase(v, b - 0.04, b))

export function valbar(txt, numText, f, x, y, w, c = teal, h = 13) {
  small(txt, x, y, 28, pale)
  num(numText, x + w, y + 2, 38, c, 'right')
  box(x, y + 21, w, h, rule)
  box(x, y + 21, w * clamp(f), h, c)
}
function mini(k, m, x, y, s, track, axis = [1, -0.55, 0.21], turn = 0, span = 0, zoom = 1, cut = null) {
  const i = keys.indexOf(k)
  const a = track ? m[k].pose('study', track, s) : m[k].pose()
  const p = draw3(a.object, {
    x,
    y,
    span: (span || size[i]) / zoom,
    target: [0, 0, shift[i]],
    axis,
    turn,
    clip: cut,
  })
  return [a, p]
}
function portMarks(a, project, set, extended = false) {
  for (const name of set) {
    const p = a.ports.find((x) => x.v.name === name)
    if (!p) continue
    const xy = project(p.mouth),
      flag = name === 'crown_aft',
      color = flag ? red : orange
    if (extended) {
      const target = project(p.mouth.clone().addScaledVector(p.vec, -1.6))
      arrow(xy, target, color, 3, 13)
    }
    circle(...xy, 20, color, 3)
    point(xy, color, 5)
    if (flag) {
      line([xy[0] - 15, xy[1] - 15], [xy[0] + 15, xy[1] + 15], red, 4)
    }
  }
}
function machineSlide({ shot, t, u, m, d }) {
  const k = shot.id,
    i = keys.indexOf(k),
    r = d.craft[k],
    time = r.wins.time
  stage(t, { focus: 489 })
  title(shot.title, 95, 178, 53)
  tag(
    ids[i] + '    /    ' + r.height.toFixed(1) + ' m    /    ' + mass(r.mass) + ' t',
    1280,
    164,
    teal,
    28,
  )
  const [tags, axis, target, span, description] = channels[i]
  const model = m[k],
    lens = [70, 232, 846, 632]
  const window =
    i === 0
      ? [0.224, 0.52]
      : i === 1
        ? [0.28, 0.56]
        : i === 2
          ? [0.31, 0.655]
          : i === 3
            ? [0.58, 0.93]
            : [0.145, 0.52]
  const focus = clips(u, ...window)
  let passage = clamp((u - 0.02) / (window[0] - 0.01)),
    end = period(u, window[1] - 0.015, 1)
  const fastest = i > 1 && i !== 3 ? u > window[1] - 0.03 : false
  const moving = k === 'zeong' && u > 0.24
  const act = fastest || moving ? 'time' : 'dry'
  const T = act === 'time' ? time.time_s : r.dry
  const s = (moving ? period(u, 0.25, 0.58) : fastest ? end : passage) * T
  const a = model.pose('study', act, s)
  dial(480, 531, 329, 0.021 * t, 0.34)
  if (focus < 1)
    draw3(a.object, {
      x: 481,
      y: 530,
      span: size[i] * 1.02,
      axis: [1, -0.51, 0.24],
      target: [0, 0, shift[i]],
      turn: 0.35 * u,
      opacity: 1 - focus,
      clip: [62, 203, 865, 660],
    })
  if (focus > 0) {
    const v = period(u, ...window),
      pose = k === 'rx78' ? model.pose('study', 'dry', 1.28 * v, { fixed: true }) : model.pose()
    const show = draw3(pose.object, {
      x: 480,
      y: 546,
      span,
      axis,
      target,
      turn: 0.32 * v - 0.1,
      opacity: focus,
      clip: lens,
    })
    ink(focus, () => portMarks(pose, show, tags, true))
  }
  ink(1 - focus, () => timer(s, T, 103, 895, 750, act === 'dry' ? '纯肢体' : '最快方案'))
  ink(focus, () => {
    line([103, 910], [136, 910], orange, 4)
    tx(description, 162, 920, 29, paper, 550)
  })
  let y = 296,
    x = 994
  const swing = metric(d, k),
    frozen = metric(d, k, 'instant')
  small('参考总推力', x, y, 31, pale)
  num(cn(r.kgf) + ' kgf', 1795, y + 4, 49, teal, 'right')
  line([x, y + 46], [1796, y + 46], rule, 1)
  if (i < 2) {
    ;[
      ['30° 纯肢体转身', r.dry.toFixed(2) + ' s'],
      ['左髋屈伸峰值', (100 * time.load).toFixed(1) + '%'],
    ].forEach(([label, n], j) => {
      small(label, x, y + 130 + 85 * j, 31, pale)
      num(n, 1795, y + 136 + 85 * j, 50, paper, 'right')
    })
    line([x, 568], [1796, 568], rule, 1)
    if (!i) {
      tag('最佳方向加速度    /    m·s⁻²', x, 643, orange, 26)
      valbar('当前指向', frozen.max_m_s2.toFixed(3), frozen.max_m_s2 / 8, x, 711, 794, mute)
      valbar('预摆 0.5 s', swing.max_m_s2.toFixed(3), swing.max_m_s2 / 8, x, 807, 794, orange)
      small('最弱方向约为 0.306 m/s²，两组接近。', x, 920, 27, pale)
    } else {
      tag('预摆后最佳方向    /    m·s⁻²', x, 643, orange, 26)
      const low = metric(d, 'zaku_low')
      valbar('51,600 kgf', swing.max_m_s2.toFixed(3), swing.max_m_s2 / 6, x, 711, 794, orange)
      valbar('48,500 kgf', low.max_m_s2.toFixed(3), low.max_m_s2 / 6, x, 807, 794, blue)
      small('外观采用所给 MS-06，参数参照 MS-06S。', x, 920, 26, pale)
    }
  } else {
    tag('三轴转身 30°    /    实测用时', x, 424, pale, 26)
    valbar('纯肢体', r.dry.toFixed(2) + ' s', 1, x, 519, 794, blue)
    valbar(words(time.kind), time.time_s.toFixed(2) + ' s', time.time_s / r.dry, x, 655, 794, teal)
    line([x, 745], [1790, 745], rule)
    readout('最快方案耗剂', (time.fuel_kg * d.ratio).toFixed(2), 'kg', x, 816, orange, 67)
    readout('机身与载荷合计', mass(r.mass), 't', 1447, 816, paper, 67)
  }
}
export const fleet = {
  fleet({ m, d, t, u }) {
    stage(t, { focus: null, stars: 1 })
    title('同一个目标，五种不同的身体')
    small('零重力    /    绕 (−1, 1, 1) 方向转动 30°', 1805, 170, 30, teal, 'right')
    const div = [271, 615, 960, 1305, 1649]
    for (const [i, k] of keys.entries()) {
      const x = div[i],
        q = d.craft[k],
        c = teal
      line([x - 135, 291], [x + 135, 291], rule)
      num(ids[i], x, 263, 31, pale, 'center')
      mini(k, m, x, 537, 0, '', [1, -0.38, 0.18], (u - 0.5) * 0.95, 0, 0.575, [x - 169, 307, 338, 452])
      centered(names[i], x, 805, 40, paper, 650)
      centered(q.height.toFixed(1) + ' m    /    ' + mass(q.mass) + ' t', x, 865, 27, c)
    }
    small('按各自轮廓取景，机体间未保持同比例。', 105, 931, 24, mute)
  },
  method({ m, t, u }) {
    stage(t, { focus: 510, grid: true, stars: 0.24 })
    title('把外观和动力学分开')
    const phase1 = phase(u, 0.21, 0.42),
      phase2 = phase(u, 0.65, 0.83)
    const body = m.rx78,
      opts = {
        axis: [1, -0.45, 0.21],
        turn: u * 1.4 - 0.36,
        span: 33.5,
        x: 526,
        y: 551,
        target: [0, 0, -0.9],
      }
    const v = body.pose('study', 'dry', u * 1.28),
      marks = draw3(v.object, opts)
    if (phase1 > 0) {
      const mechanical = body.pose('study', 'dry', u * 1.28, { mechanics: true })
      const width = 810 * phase1
      const x = 122 + width
      g.save()
      g.beginPath()
      g.rect(118, 205, width + 4, 714)
      g.clip()
      stage(t, { focus: 510, grid: true, stars: 0.24 })
      draw3(mechanical.object, opts)
      g.restore()
      if (phase1 < 1) line([x, 235], [x, 883], teal, 3)
    }
    if (phase2)
      ink(phase2, () =>
        portMarks(v, marks, ['shoulder_fore_r', 'shoulder_aft_r', 'main_r', 'sole1_l', 'sole2_r']),
      )
    centered(
      phase1 < 0.5 ? '外观网格  /  用户提供' : '20 个关节轴  /  浮动基座',
      513,
      929,
      28,
      phase1 < 0.5 ? mute : teal,
    )
    const items = [
      ['测量几何', '外形、关节中心、喷口位置与朝向'],
      ['建立刚体', '质量与转动惯量、关节限位、接触箱体'],
      ['划分推力', '背包、足底与姿控分组，共享供给上限'],
      ['明确假设', '内部质量分配、额定力矩、喷流净空'],
    ]
    items.forEach(([a, b], i) => {
      const y = 319 + i * 155,
        c = i === 0 ? blue : i === 3 ? orange : teal
      num('0' + (i + 1), 1008, y, 34, c)
      tx(a, 1103, y, 37, paper, 660)
      small(b, 1102, y + 55, 29, pale)
      line([1010, y + 88], [1795, y + 88], rule)
    })
    small('例    RX-78-2    /    18.0 m    /    60 t    /    55,500 kgf', 1009, 920, 26, teal)
  },
  transfer({ m, t, u }) {
    stage(t, { focus: 477 })
    title('换了结构，重新计算关节动作')
    const s = 12.72 * period(u, 0.06, 0.94)
    mini('ball', m, 466, 530, s, 'dry', [1, -0.44, 0.17], u * 0.86, 44)
    timer(s, 12.72, 100, 898, 710)
    tag('五种机体   ×   27 个目标', 963, 304, teal, 28)
    ;[
      ['旧关节曲线', 0, red],
      ['按新惯量重新求解', 114, blue],
      ['把碰撞检查加入搜索', 135, teal],
    ].forEach(([label, n, c], i) => {
      const y = 437 + i * 150
      tx(label, 966, y, 35, paper, 600)
      num(n + ' / 135', 1796, y + 4, 53, c, 'right')
      box(968, y + 46, 826, 15, rule)
      if (n) box(968, y + 46, ((826 * n) / 135) * phase(u, 0.15 + 0.18 * i, 0.26 + 0.18 * i), 15, c)
    })
    small('允许关节留在新位置，保留后续动作余量。', 967, 897, 29, pale)
  },
  envelope({ m, t, u, d, maps }) {
    stage(t, { focus: 512 })
    title('把推力换算成保持姿态的加速度')
    const f = phase(u, 0.38, 0.56),
      r = metric(d, 'rx78')
    if (f < 1) {
      const a = m.rx78.pose('study', 'dry', 0.12)
      const proj = draw3(a.object, {
        x: 505,
        y: 524,
        span: 34,
        axis: [-0.8, 0.55, 0.18],
        target: [0, 0, -1],
        turn: u * 0.8,
        opacity: 1 - f,
      })
      ink(1 - f, () => portMarks(a, proj, ['main_l', 'main_r', 'sole1_l', 'sole1_r'], true))
    }
    if (f) draw3(maps.rx78.ball, { x: 492, y: 535, span: 3.46, turn: t * 0.27, opacity: f })
    small(
      f < 0.5 ? '主喷口与足底喷口位置' : '预摆后的加速度分布    /    高达',
      483,
      903,
      29,
      pale,
      'center',
    )
    tag('理想上限    /    所有推力同向', 978, 300, teal, 29)
    num('T / m  =  ' + r.ideal_m_s2.toFixed(2) + ' m/s²', 977, 411, 70, paper)
    line([977, 458], [1793, 458], rule)
    ;[
      '合力沿目标方向，绕质心的力矩为零',
      '受遮挡的喷口关闭，关节保持当前姿态',
      '逐方向求解，再交给多刚体模型验证',
    ].forEach((s, i) => {
      circle(997, 536 + i * 75, 6, [teal, orange, blue][i])
      tx(s, 1027, 549 + i * 75, 31, pale)
    })
    readout('球面采样', cn(r.samples), '个方向', 980, 820, teal, 65)
    readout('预摆后最大值', r.max_m_s2.toFixed(2), 'm/s²', 1451, 820, orange, 65)
  },
  ...Object.fromEntries(keys.map((k) => [k, machineSlide])),

  dryfleet({ m, d, t, u }) {
    stage(t, { focus: null, stars: 0.68 })
    title('只靠肢体，谁先到达？')
    const points = [
      [0, 0],
      [0.13, 1.28],
      [0.2, 1.28],
      [0.39, 12.72],
      [0.46, 12.72],
      [0.68, 48],
      [0.75, 48],
      [0.93, 87.2],
      [1.02, 87.2],
    ]
    const j = points.findIndex(([p]) => p > u),
      a = points[j - 1],
      b = points[j]
    const s = lerp(a[1], b[1], period(u, a[0], b[0]))
    small('同一仿真时钟    /    变速回放', 1538, 169, 28, pale, 'right')
    num(s.toFixed(2) + ' s', 1819, 174, 46, teal, 'right')
    keys.forEach((k, i) => {
      const x = 266 + i * 347,
        T = d.craft[k].dry,
        f = clamp(s / T),
        yes = s + 1e-6 >= T
      centered(names[i], x, 292, 37, paper, 630)
      mini(
        k,
        m,
        x,
        533,
        Math.min(T, s),
        'dry',
        [1, -0.52, 0.14],
        0.05,
        0,
        [0.54, 0.54, 0.45, 0.52, 0.54][i],
        [x - 171, 314, 342, 447],
      )
      const c = yes ? teal : orange
      box(x - 137, 773, 274, 7, rule)
      box(x - 137, 773, 274 * f, 7, c)
      num(T.toFixed(2) + ' s', x, 856, 43, c, 'center')
      centered(yes ? '到达目标' : '正在转向', x, 919, 27, c)
    })
  },
  decisions({ d, t, voice }) {
    stage(t, { focus: null, grid: true, stars: 0.23 })
    title('十八秒内，各项能做到多少？')
    tag('每列独立选择一条完整轨迹', 1334, 165, teal, 25)
    const xx = [101, 657, 1037, 1419, 1798]
    ;['机体', '最短时间   s', '最少推进剂   kg', '最低峰值   %', '最小正功   kJ'].forEach((label, i) =>
      small(label, xx[i], 279, 29, i ? colors[i - 1] : pale, i ? 'right' : 'left'),
    )
    line([103, 313], [1810, 313], mute, 1.5)
    const lit = t < voice[1] ? [] : t < voice[2] ? [0, 1] : t < voice[3] ? [3, 4] : [2]
    keys.forEach((k, i) => {
      const w = d.craft[k].wins,
        y = 383 + i * 111
      if (lit.includes(i)) box(85, y - 55, 1739, 91, teal + '11')
      tx(names[i], 104, y, 35, paper, 610)
      const vals = [w.time.time_s, w.fuel.fuel_kg * d.ratio, w.load.load * 100, w.work.work_kJ]
      vals.forEach((v, j) => {
        const item = w[strains[j]],
          x = xx[j + 1]
        const s = v < 1e-5 ? '0' : v < 0.005 ? '< 0.01' : v.toFixed(2)
        num(s, x, y + 2, 45, lit.includes(i) ? colors[j] : paper, 'right')
        small(words(item.kind), x - 183, y - 3, 24, mute, 'right')
      })
      line([103, y + 48], [1810, y + 48], rule)
    })
    small('转角 30°    /    保留后续动作余量    /    推进剂按统一比冲 2,000 s 折算', 103, 922, 27, pale)
  },
  maps({ d, t, maps }) {
    stage(t, { focus: null, stars: 0.4 })
    title('每个方向都能加速多少？')
    small('保持姿态    /    大喷口预摆 0.5 s    /    m/s²', 1811, 173, 31, teal, 'right')
    keys.forEach((k, i) => {
      const x = 262 + 349 * i,
        r = metric(d, k)
      centered(names[i], x, 298, 37, paper, 630)
      draw3(maps[k].ball, { x, y: 493, span: 7.65, turn: t * 0.36 - 0.82, axis: [1, -0.6, 0.24] })
      ;[
        ['最强', r.max_m_s2, orange],
        ['最弱', r.min_m_s2, blue],
      ].forEach(([a, v, c], j) => {
        small(a, x - 129, 706 + 74 * j, 27, pale)
        num(v.toFixed(3), x + 133, 710 + 74 * j, 42, c, 'right')
      })
    })
    const ramp = ['#203563', '#276496', '#1a928f', '#54d9b3', '#fbe78c', '#ff7945']
    const x = 169,
      w = 1580 / (ramp.length - 1),
      grad = g.createLinearGradient(x, 0, x + 1580, 0)
    ramp.forEach((c, i) => grad.addColorStop(i / (ramp.length - 1), c))
    box(x, 852, 1580, 14, grad)
    ;['0', '0.18', '0.36', '0.65', '2', '8'].forEach((s, i) =>
      num(s, x + w * i, 913, 29, pale, 'center'),
    )
  },
}
