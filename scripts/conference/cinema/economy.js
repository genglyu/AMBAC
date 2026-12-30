// Matched-clock flights and speed trials use different sets of actuators and terminal conditions.
import {
  g,
  save,
  back,
  phase,
  clamp,
  color,
  line,
  filled,
  circ,
  path,
  header,
  txt,
  tag,
  num,
  mono,
  stamp,
  format,
  duration,
  band,
  white,
  grey,
  pale,
  muted,
  sea,
  blue,
  gold,
  fire,
  tau,
  marker,
} from './ink.js'
import { file, rigs, fitted, draw, halfLine, at, readAt, readout, hullBearing } from './view.js'
import { proxy } from './thrust.js'
import { plot, key, bar } from './chart.js'

const fleet = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
const angle = {
  rx78: [0.68, 1, 0.19],
  zaku: [0.78, 1, 0.18],
  ball: [1, -0.76, 0.31],
  zeong: [0.86, 1, 0.19],
  oggo: [1, -0.46, 0.29],
}
const measure = (name) => file('measure/' + name + '.json')
const run = (name) => file('new/' + name + '.json')
const ready = (c, t, i) => phase(t, c.voice[i] - 0.2, c.voice[i] + 0.47)
const age = (c, t) => clamp((t - 0.4) / (c.frames / 30 - 1.4))
const units = (n, p = 2) => format(n / 1000, p) + ' kN·s'
const ratio = (n) => format(n * 100, 1) + '%'
function lamps(a, l) {
  for (const p of a.ports) {
    if (p.raw <= 0.15) continue
    const [x, y] = l.project(p.mouth.clone().add(a.hull.position))
    circ(x, y, 9, gold, 2)
    circ(x, y, 4, white)
  }
}

export async function wheel(c, t) {
  const time = 18 * age(c, t)
  const { a } = await fitted(
    { key: 'ball', which: 'rotors', time },
    {
      x: 65,
      y: 177,
      w: 885,
      h: 618,
      axis: [0.84, -1, 0.45],
      halo: blue,
      haze: 0.19,
      dial: [92, 522, 49],
      after(a, l) {
        hullBearing(l, a, 7.6, sea)
      },
    },
    18,
    9,
    0.89,
  )
  const z = a.z
  const zeta = at(a, 'wheel_pct')
  tag('铁球   /   锁定关节，单用飞轮', 86, 162, sea)
  halfLine(974, 132, 803)
  const progress = at(a, 'progress_deg')[1]
  txt('沿目标轴的转角', 92, 826, 29, pale, 500)
  num(format(progress, 1) + '°', 899, 824, 62, sea, 'right')
  band(97, 899, 799, time, 18, sea, [[18, '18 s']])
  mono(stamp(time), 96, 869, 23, pale)
  txt('三只反作用轮的角动量', 1051, 169, 35, white, 700)
  txt('相对容量', 1838, 177, 25, grey, 500, 'right')
  const colors = [fire, sea, blue]
  for (let j = 0; j < 3; j++) {
    const x = 1114,
      y = 285 + 130 * j,
      col = colors[j],
      value = zeta[j] / 100
    circ(x, y, 48, color(col, 0.09))
    circ(x, y, 46, col, 2)
    circ(x, y, 37, color(col, 0.72), 3)
    txt('xyz'[j], x, y, 32, white, 600, 'center')
    // The moving sector shows the signed fraction of wheel capacity, not rotor phase.
    if (Math.abs(value) > 1e-6) {
      g.beginPath()
      g.arc(x, y, 52, -Math.PI / 2, value * tau - Math.PI / 2, value < 0)
      g.lineWidth = 9
      g.strokeStyle = col
      g.stroke()
    }
    const x0 = 1430
    line(x0 - 211, y, x0 + 211, y, color(muted, 0.22), 13)
    line(x0, y, x0 + 211 * value, y, col, 12)
    line(x0, y - 18, x0, y + 18, grey, 2)
    marker(x0 + 211 * value, y, col, 5)
    mono((value > 0 ? '+' : '') + ratio(value), 1837, y + 1, 32, col, 'right', 700)
  }
  for (const [x, l] of [
    [1219, '−100%'],
    [1430, '0'],
    [1641, '+100%'],
  ])
    mono(l, x, 608, 22, grey, 'center')
  const stages = [
    ['对内交换', '转子与机身反向取得角动量', blue],
    ['对外交换', '喷口可带走整机角动量', gold],
    ['增加分配方式', '让关节承担一部分转角', sea],
  ]
  for (const [i, [title, detail, col]] of stages.entries()) {
    save(ready(c, t, i ? i + 1 : 0))
    const y = 702 + 86 * i
    line(1052, y - 42, 1838, y - 42, color(muted, 0.36), 1.5)
    tag(title, 1051, y, col)
    txt(detail, 1838, y, 29, pale, 500, 'right')
    back()
  }
  if (z.impulse_Ns.at(-1) !== 0)
    throw Error('The flywheel-only illustration requires closed valves')
  header(c, '放大轮容量   /   时长 18 s   /   进度回放')
}

export async function limit(c, t) {
  const z = await measure('selection')
  const choices = fleet.flatMap((k) => z.vehicles[k].map((r) => r.choices))
  if (choices.length !== 130) throw Error('Incomplete speed comparison')
  const clock = 4
  const columns = [
    ['limbs', '纯肢体', sea],
    ['jets', '仅喷口', blue],
    ['both', '两者均用', gold],
    ['allow', '允许协同', white],
  ]
  const times = (m) =>
    choices
      .filter((x) => x[m])
      .map((x) => x[m].ticks / 25)
      .sort((a, b) => a - b)
  const u = clamp((t - 0.25) / (c.voice[1] - 0.29))
  const qt = 18 - (18 - clock) * phase(u, 0.09, 1)
  const chart = plot(139, 264, 961, 523, [0, 18], [0, 130], {
    xt: [0, 2, 4, 6, 8, 10, 12, 14, 16, 18],
    yt: [0, 25, 50, 75, 100, 130],
    ylabel: '可在时限内完成的任务数',
    xlabel: '时限  /  s',
  })
  for (const [i, [m, label, col]] of columns.entries()) {
    const ordered = times(m)
    if (ordered[0] <= 0) throw Error('Turn time is not positive')
    const count = ordered.filter((x) => x <= qt).length
    const points = [[chart.X(0), chart.Y(0)]]
    for (const [j, v] of ordered.entries()) {
      if (v > 18) break
      points.push([chart.X(v), chart.Y(j)], [chart.X(v), chart.Y(j + 1)])
    }
    points.push([chart.X(18), chart.Y(ordered.filter((v) => v <= 18).length)])
    path(points, col, i === 3 ? 4.2 : 3.5, i === 3 ? [7, 5] : [])
    marker(chart.X(qt), chart.Y(count), col, 5.5)
    const y = 269 + i * 143
    save(0.32 + 0.68 * ready(c, t, i >= 2 ? 2 : 1))
    key(1218, y, label, col, 30)
    num(count, 1705, y - 3, 59, col, 'right')
    mono('/ 130', 1840, y + 2, 30, pale, 'right')
    bar(1218, y + 50, 614, 11, count, choices.length, col)
    back()
  }
  const x = chart.X(qt)
  line(x, 230, x, 788, fire, 2, [6, 6])
  mono(duration(qt, 1), x, 148, 31, fire, 'center', 700)
  tag('起算    静止、无轮系', 1217, 841, pale)
  tag('终点    关断，另验滑行', 1217, 901, pale)
  txt('同一机体的 26 个目标轴，分别转过 30°。末姿不要求复位。', 133, 914, 26, pale)
  header(c, '同一批任务   /   40 ms 控制周期')
}

const rigState = (key, which, time) => ({ key, which, time, mode: 'study' })
export async function fair(c, t) {
  const time = 20 * age(c, t)
  const key = 'zeong'
  for (const [j, m] of ['locked', 'active'].entries()) {
    const x = j * 960,
      col = j ? sea : blue,
      z = (await run('fuel-' + key))[m]
    tag(j ? '关节参与   /   协同组' : '锁定关节   /   对照组', x + 79, 171, col)
    const { a } = await fitted(
      rigState(key, 'fuel-' + m, time),
      {
        x: x + 42,
        y: 217,
        w: 873,
        h: 471,
        axis: angle[key],
        halo: col,
        behind: proxy,
        after: lamps,
        haze: 0.14,
        dial: [78, 380, 41],
      },
      20,
      20,
      0.87,
    )
    const d = (Math.hypot(...at(a, 'q').map((v, k) => v - z.q[0][k])) * 180) / Math.PI
    const w = Math.max(...at(a, 'wheel_pct').map(Math.abs))
    readout(x + 86, 749, 784, '偏离初始关节姿势', format(d, 1) + '°', col)
    readout(x + 86, 806, 784, '单轮最大容量占比', format(w, 1) + '%', col)
    readout(x + 86, 864, 784, '累计姿控冲量', units(at(a, 'impulse_Ns')), gold)
  }
  halfLine(960, 150, 715)
  mono(stamp(time), 78, 933, 29, white)
  band(267, 930, 1530, time, 20, time >= 18 ? gold : sea, [[18]])
  txt(time >= 18 ? '滑行' : '转姿', 1850, 931, 25, time >= 18 ? gold : sea, 600, 'right')
  header(c, '吉翁号   /   18 s 转姿   +   2 s 滑行')
}

export async function ledger(c, t) {
  const time = 18 * clamp((t - 0.38) / (c.voice[3] - 0.42))
  const z = (await run('fuel-zeong')).active
  const state = await fitted(
    rigState('zeong', 'fuel-active', time),
    {
      x: 946,
      y: 146,
      w: 913,
      h: 543,
      axis: [0.94, -0.9, 0.15],
      halo: sea,
      behind: proxy,
      after: lamps,
      haze: 0.14,
    },
    18,
    19,
    0.9,
  )
  const trail = at(state.a, 'progress_deg')
  const chart = plot(133, 263, 746, 415, [0, 18], [-1, 18], {
    xt: [0, 3, 6, 9, 12, 15, 18],
    yt: [0, 3, 6, 9, 12, 15, 18],
    ylabel: '各分量沿目标轴的累计转角  /  °',
    xlabel: '时间  /  s',
  })
  const colors = [sea, blue, gold]
  for (const [i, label] of ['关节', '反作用轮', '外角动量'].entries()) {
    const col = colors[i]
    chart.draw(
      z.t,
      z.progress_deg.map((v) => v[i]),
      col,
      time,
    )
    key(132 + 267 * i, 821, label, col)
    num(format(trail[i], 2) + '°', 132 + 267 * i, 895, 49, col)
  }
  const d = trail.reduce((a, b) => a + b)
  txt('合计', 994, 668, 28, pale)
  num(format(d, 2) + '°', 1813, 659, 62, white, 'right')
  const runs = await run('fuel-zeong')
  for (const [i, method] of ['locked', 'active'].entries()) {
    const v = readAt(runs[method], 'impulse_Ns', time)
    bar(998, 786 + i * 121, 812, 13, v, 36500, i ? sea : blue, i ? '协同组' : '锁定组', units(v))
  }
  header(c, '吉翁号   /   角动量分解   /   ' + stamp(time))
}

// Same camera framing across the three alternatives. Each comes from a full direct simulation.
export async function costs(c, t) {
  const z = (await measure('fuel')).rated.example.zeong
  const study = await measure('budget')
  const constrained = study.example.zeong
  const shots = [
    ['锁定关节', 'fuel-locked', blue, z.baseline_Ns, z.base_work_kJ, z.base_peak_kW],
    ['开放关节', 'fuel-active', gold, z.selected_Ns, z.selected_work_kJ, z.selected_peak_kW],
    [
      '限制正功与功率',
      'budget',
      sea,
      constrained.selected_Ns,
      constrained.selected_work_kJ,
      constrained.selected_peak_kW,
    ],
  ]
  const time = 18 * clamp((t - 0.4) / (c.voice[3] - 0.65))
  const dt = ready(c, t, 2)
  for (const [j, [label, which, col, imp, work, peak]] of shots.entries()) {
    const x = 76 + 602 * j
    const running = j === 2 ? dt : 1
    save(running)
    txt(label, x + 280, 176, 34, col, 700, 'center')
    const vis = await draw(rigState('zeong', which, time), {
      x: x + 4,
      y: 210,
      w: 557,
      h: 342,
      axis: angle.zeong,
      halo: col,
      haze: 0.16,
      span: 29.7,
      ortho: true,
      behind: proxy,
      after: lamps,
    })
    const r = vis.a.z
    if (Math.abs(r.impulse_Ns.at(-1) - imp) > 0.001 || Math.abs(r.work_kJ.at(-1) - work) > 0.001)
      throw Error('Mismatch between proof and clip')
    readout(x + 39, 612, 474, '姿控总冲量', units(imp), col)
    readout(x + 39, 684, 474, '正机械功', format(work, 1) + ' kJ', pale)
    readout(x + 39, 756, 474, '峰值正功率', format(peak, 1) + ' kW', j === 1 ? fire : col)
    for (const y of [577, 648, 720, 793]) line(x + 37, y, x + 514, y, color(muted, 0.4), 1.2)
    if (j === 0) txt('基准', x + 277, 857, 42, pale, 600, 'center')
    else
      num('−' + format(100 * (1 - imp / z.baseline_Ns), 2) + '%', x + 277, 857, 65, col, 'center')
    back()
    if (j === 2) {
      save(1 - dt)
      txt('把左列的正功和功率', x + 277, 390, 32, pale, 400, 'center')
      txt('同时设为上限', x + 277, 462, 48, sea, 700, 'center')
      back()
    }
    if (j < 2) halfLine(x + 574, 166, 718)
  }
  const all = study.all
  const detail = ready(c, t, 3)
  save(1 - detail)
  band(211, 932, 1257, time, 18, sea)
  mono(stamp(time), 1711, 932, 28, pale, 'right')
  txt('全程统计', 83, 932, 22, muted, 500)
  back()
  if (detail > 0) {
    save(detail)
    const prefix = all.n === 130 ? '全部' : '校样子集'
    txt(prefix + ' ' + all.n + ' 项都限制正功与峰值功率', 116, 929, 29, white, 600)
    mono(all.improved + ' 项节省', 1117, 929, 30, sea, 'right', 600)
    txt('总冲量减少 ' + format(all.sum_saving_pct) + '%', 1794, 929, 34, sea, 700, 'right')
    back()
  }
  header(c, '吉翁号   /   同一 30° 斜轴   /   18 s')
}

export async function saving(c, t) {
  const study = (await measure('fuel')).rated
  const total = study.all
  const u = age(c, t)
  const i = Math.min(4, Math.floor(u * 5)),
    name = fleet[i],
    dt = (5 * u - i) * 18
  const row = study.vehicles[name]
  const left = 736
  await fitted(
    rigState(name, 'fuel-active', dt),
    {
      x: 41,
      y: 207,
      w: 632,
      h: 516,
      axis: angle[name],
      halo: sea,
      haze: 0.14,
      behind: proxy,
      after: lamps,
    },
    18,
    22,
    0.85,
  )
  txt(rigs[name].name, 355, 174, 37, white, 700, 'center')
  tag('同一示例轴   /   30°', 187, 779, sea)
  const sample = study.example[name]
  num(units(sample.selected_Ns), 355, 851, 55, white, 'center')
  txt('全程冲量   /   进度回放', 352, 918, 25, grey, 400, 'center')
  halfLine(691, 139, 786)
  const a = ready(c, t, 1),
    b = ready(c, t, 2),
    d = ready(c, t, 3)
  for (const [x, text, col, p] of [
    [left, '26 方向合计', white, 1],
    [1310, '冲量减少', sea, 1],
    [1572, '全程关阀', blue, b],
    [1824, '正功增加', gold, d],
  ]) {
    save(p)
    txt(text, x, 178, 29, col, 600, x === left ? 'left' : 'right')
    back()
  }
  let n = 0
  for (const [j, k] of fleet.entries()) {
    const r = study.vehicles[k],
      y = 275 + j * 94
    if (row === r) filled(717, y - 42, 1131, 85, color(sea, 0.09))
    txt(rigs[k].name, left, y, 29, white, 600, 'left', 176)
    bar(931, y - 8, 216, 16, r.sum_saving_pct, 100, sea)
    num(format(r.sum_saving_pct, 1) + '%', 1312, y, 39, sea, 'right')
    for (const [cnt, x, col, p] of [
      [r.zero, 1574, blue, b],
      [r.work_increased, 1824, gold, d],
    ]) {
      save(p)
      mono(cnt + ' / 26', x, y, 29, col, 'right', 600)
      back()
    }
    n += r.n
  }
  if (n !== 130 || total.n !== n) throw Error('Missing 18 s trial')
  line(left, 713, 1827, 713, muted, 1.6)
  txt('合计 130 项', left, 768, 32, pale, 600)
  num(format(total.sum_saving_pct, 2) + '%', 1312, 767, 55, sea, 'right')
  for (const [x, cnt, p, col] of [
    [1574, total.zero, b, blue],
    [1824, total.work_increased, d, gold],
  ]) {
    save(p)
    num(cnt + ' 项', x, 768, 45, col, 'right')
    back()
  }
  save(a)
  txt('总冲量', left, 876, 28, pale)
  mono(
    units(total.baseline_Ns.total, 1) + '   →   ' + units(total.selected_Ns.total, 1),
    1822,
    875,
    42,
    white,
    'right',
    600,
  )
  back()
  header(c, '五机等时比较   /   轮容量系数 0.35')
}

export async function sufficient(c, t) {
  const study = (await measure('fuel')).generous
  const time = age(c, t) * 18
  if (study.all.n !== 5) throw Error('Only the reference direction was tested')
  for (const [i, k] of fleet.entries()) {
    const s = study.example[k],
      x = 54 + 365 * i
    if (s.selected_Ns !== 0 || s.saving_pct !== null) throw Error('Undefined saving required')
    txt(rigs[k].name, x + 172, 183, 33, white, 600, 'center')
    const { a } = await fitted(
      rigState(k, 'rotors', time),
      { x, y: 233, w: 340, h: 353, axis: angle[k], halo: blue, haze: 0.13 },
      18,
      10,
      0.84,
    )
    const m = Math.max(...at(a, 'wheel_pct').map(Math.abs))
    bar(x + 36, 644, 263, 10, m, 100, blue)
    mono(format(m, 1) + '%', x + 166, 703, 30, blue, 'center')
    num('0 N·s', x + 167, 784, 44, white, 'center')
  }
  line(89, 841, 1824, 841, color(grey, 0.43), 1.5)
  tag('蓝条   当前单轮最大容量占比', 90, 898, blue)
  txt('白字   各机全程姿控冲量', 768, 898, 28, white, 500)
  save(ready(c, t, 2))
  txt('节省率无定义', 1815, 898, 33, gold, 600, 'right')
  back()
  header(c, '轮容量系数 2.4   /   一根斜轴   /   ' + stamp(time))
}
