import { stamp } from './ink.js'
import {
  save,
  back,
  path,
  line,
  filled,
  circ,
  clamp,
  num,
  mono,
  txt,
  tag,
  phase,
  color,
  header,
  band,
  ticks,
  white,
  grey,
  gold,
  pale,
  sea,
  blue,
  fire,
  format,
  gradient,
} from './ink.js'
import { at, halfLine, V, file, rigs, fitted, readout, id } from './view.js'
import { plot, bar } from './chart.js'
const labels = ['纯肢体', '固定幅度协同', '仅喷口']
const axisFor = (k) =>
  k === 'zeong'
    ? [0.72, 1, 0.18]
    : k === 'ball'
      ? [1, -1, 0.27]
      : k === 'oggo'
        ? [1, -0.75, 0.21]
        : [0.73, 1, 0.18]
// The virtual reaction-control sites are on a rectangular proxy. Make the
// unmodelled support geometry explicit instead of making plumes float in space.
export function proxy(a, l) {
  const sites = a.ports.filter((p) => p.v.source?.startsWith('supplement'))
  if (!sites.length) return
  const size = [0, 1, 2].map((i) => Math.max(...sites.map((p) => Math.abs(p.v.pos[i]))))
  const points = ticks(8, (i) =>
    l.project(
      V(size.map((v, j) => (i & (1 << j) ? v : -v)))
        .applyQuaternion(a.hull.quaternion)
        .add(a.hull.position),
    ),
  )
  for (let i = 0; i < 8; i++)
    for (let j of [1, 2, 4]) if (!(i & j)) path([points[i], points[i | j]], color(pale, 0.42), 1.8, [6, 6])
  for (const p of sites) {
    const [x, y] = l.project(p.mouth.clone().add(a.hull.position))
    circ(x, y, 3.6, color(grey, 0.76))
  }
}
export async function assisted(c, t) {
  const one = t < 10.37,
    which = one ? 'jets' : 'assist',
    col = one ? blue : gold
  const time = one ? clamp((t - 1.36) * 0.47, 0, 4.04) : clamp((t - 10.37) * 0.4, 0, 4)
  const k = 'zeong',
    T = one ? 4.04 : 4
  const { a } = await fitted(
    { key: k, which, time },
    {
      x: 42,
      y: 180,
      w: 921,
      h: 650,
      halo: col,
      haze: 0.11,
      axis: one ? [0.28, -1, -0.25] : [0.77, -1, 0.16],
      behind: proxy,
      after(a, l) {
        for (const p of a.ports)
          if (p.raw > 0.15) {
            const u = p.mouth.clone().add(a.hull.position)
            const [x, y] = l.project(u)
            circ(x, y, 6 + Math.sqrt(p.raw), color(col, 0.8), 2)
            circ(x, y, 2.5, white)
          }
      },
    },
    T,
    12,
    0.78,
  )
  id(k, 78, 161, col)
  mono(stamp(time), 913, 166, 40, col, 'right', 700)
  halfLine(977, 135, 798)
  tag(labels[one ? 2 : 1], 1053, 169, col)
  const trial = (await file('measure/powered.json')).trials.find(
    (v) => v.vehicle === k && v.nominal.time_s === T,
  )
  const n = trial.nominal
  mono('T = ' + format(T) + ' s', 1800, 173, 31, pale, 'right', 500)
  const select = a.z.t.findIndex((u) => u >= T - 0.00001) + 1
  const xs = a.z.t.slice(0, select)
  const pwr = a.z.u.slice(0, select).map((f) => f.reduce((u, v) => u + v, 0))
  const graph = plot(1145, 301, 626, 183, [0, T], [0, 250], {
    xt: [0, 1, 2, 3, 4],
    yt: [0, 100, 200],
    ylabel: '各喷口推力大小之和  /  kN',
  })
  graph.guide(time)
  graph.draw(xs, pwr, col, time)
  const q = plot(1145, 619, 626, 156, [0, T], [0, 15], {
    xt: [0, 1, 2, 3, 4],
    yt: [0, 5, 10, 15],
    ylabel: '机身角速率  /  (°/s)',
  })
  q.guide(time)
  q.draw(xs, a.z.spin.slice(0, select), sea, time)
  txt('时间   /   s', 1770, 841, 24, pale, 500, 'right')
  readout(1047, 911, 359, '全程耗剂', format(n.kg_2000, 3) + ' kg', col)
  readout(1461, 911, 360, '角差', format(at(a, 'error')) + '°', white)
  const numFiring = a.ports.filter((p) => p.raw > 0.15).length
  txt('虚线框标出假设的姿控喷口布局', 76, 864, 25, grey, 500)
  txt('圆圈标出推力大于 0.15 kN 的喷口', 76, 914, 26, pale, 500)
  mono(numFiring + ' 个', 887, 904, 34, col, 'right', 700)
  header(c, '等效比冲 2,000 s  /  ' + (one ? '0.47×' : '0.4×'))
}
const old = [
  ['time', '时间优先', 5.12, 4.352, 16.11, 3.922],
  ['fuel', '推进剂优先', 12.72, 0, 87.13, 152.995],
  ['load', '力矩留量优先', 18, 1.275, 0.6, 0.028],
  ['work', '关节正功优先', 5.76, 4.333, 7.53, 0],
]
export async function ball(c, t) {
  const selected = t < 4.37 ? -1 : t < 6.47 ? 0 : t < 10.52 ? 1 : t < 16.44 ? 2 : 3
  const time = Math.max(0, t - 1.13)
  for (const [i, [which, mode, T, kg, load, work]] of old.entries()) {
    const x = 45 + (i % 2) * 925,
      y = 132 + Math.floor(i / 2) * 412
    const col = [sea, blue, gold, fire][i]
    const lit = selected === i
    save(selected < 0 || lit ? 1 : 0.77)
    const chosen = lit && i === 3
    const dt = chosen ? clamp(t - 16.44, 0, T) : Math.min(time, T)
    if (lit) {
      filled(
        x,
        y,
        904,
        394,
        gradient(x, y, x + 909, y, [
          [0, color(col, 0.17)],
          [1, color(col, 0.025)],
        ]),
      )
      filled(x, y, 6, 394, col)
    }
    await fitted(
      { key: 'ball', which, time: dt },
      {
        x: x + 11,
        y: y + 11,
        w: 394,
        h: 360,
        axis: axisFor('ball'),
        halo: col,
        haze: 0.105,
      },
      T,
      19,
      0.93,
    )
    tag(mode, x + 431, y + 40, col)
    txt(dt >= T ? '末姿定格' : chosen ? '原速回放' : '原速', x + 864, y + 43, 24, grey, 500, 'right')
    for (const [j, [k, v]] of [
      ['时长', format(T) + ' s'],
      ['耗剂', format(kg, 3) + ' kg'],
      ['峰值力矩占比', format(load) + '%'],
      ['关节正功', work ? format(work, 3) + ' kJ' : '≈ 0 kJ'],
    ].entries()) {
      const yy = y + 109 + 55 * j
      txt(k, x + 435, yy, 26, j === i ? col : pale, 500)
      mono(v, x + 863, yy + 1, 30, j === i ? col : white, 'right', j === i ? 700 : 400)
    }
    band(x + 439, y + 341, 427, dt, T, col)
    back()
  }
  halfLine(962, 140, 792)
  line(75, 534, 1830, 534, color(grey, 0.25), 1.5)
  header(c, '铁球  /  原库 37 个按时候选  /  比冲 2,000 s')
}
export async function trade(c, t) {
  const turn = (await file('measure/maneuvers.json')).vehicles.ball.trials.rated.nominal
  let replay = t >= 9
  let clock = clamp((t - (replay ? 9 : 0.57)) * (replay ? 0.5 : 1), 0, 7.92)
  const displays = ['关节峰速占比', '峰值力矩占比', '峰值正功率', '关节正功']
  const metrics = [turn.peak_rate * 100, turn.peak_torque * 100, turn.peak_power_kW, turn.work_kJ]
  for (let i = 0; i < 2; i++) {
    const y = 144 + 394 * i,
      scale = i + 1,
      elapsed = Math.min(clock, scale * 3.96)
    const col = i ? gold : blue
    const { a } = await fitted(
      { key: 'ball', time: elapsed / scale },
      { x: 28, y, w: 499, h: 381, axis: axisFor('ball'), halo: col },
      3.96,
      20,
      0.91,
    )
    const x = 559
    tag(i ? '时长加倍  /  推算' : '基准动作  /  仿真', x, y + 66, col)
    mono(format(3.96 * scale) + ' s', x, y + 153, 46, white, 'left', 700)
    txt('离目标  ' + format(at(a, 'error')) + '°', x, y + 240, 27, pale)
    band(x, y + 306, 287, elapsed, 3.96 * scale, col)
    const degree = [1, 2, 3, 2]
    for (let j = 0; j < 4; j++) {
      const v = metrics[j] / Math.pow(scale, degree[j])
      const xx = 960 + (j % 2) * 457,
        yy = y + 90 + Math.floor(j / 2) * 167
      save(phase(t, [2.36, 6.2, 9.58, 12.1][j], [3.17, 6.96, 10.24, 12.87][j]))
      txt(displays[j], xx, yy - 27, 27, pale, 500)
      if (i) mono('1/' + 2 ** degree[j], xx + 379, yy - 25, 28, col, 'right', 700)
      bar(xx, yy + 20, 379, 15, v, metrics[j], col)
      num(format(v, 2) + ['%', '%', ' kW', ' kJ'][j], xx, yy + 80, 38, white)
      back()
    }
  }
  line(77, 538, 1843, 538, color(grey, 0.31), 1.5)
  halfLine(890, 139, 771)
  header(c, '同一路径  /  无外力、无耗散  /  ' + (replay ? '0.5×' : '原速'))
}
