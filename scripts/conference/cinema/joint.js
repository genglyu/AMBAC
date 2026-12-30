import {
  duration,
  stamp,
  clamp,
  mono,
  txt,
  num,
  circ,
  line,
  filled,
  phase,
  color,
  header,
  band,
  white,
  grey,
  pale,
  gold,
  sea,
  blue,
  format,
} from './ink.js'
import { at, file, rigs, draw, fitted, halfLine } from './view.js'
import { proxy } from './thrust.js'

const labels = { limbs: '纯肢体', both: '肢体与喷口', jets: '仅喷口' }
const colors = { limbs: sea, both: gold, jets: blue }
const which = (key, mode) => 'observed-joint-' + key + '-' + mode
const fleet = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
const axis = {
  rx78: [0.73, 1, 0.21],
  zaku: [0.73, 1, 0.21],
  ball: [1, -1, 0.27],
  zeong: [0.72, 1, 0.18],
  oggo: [1, -0.75, 0.21],
}

function activity(a, l) {
  for (const p of a.ports) {
    if (p.raw <= 0.15) continue
    const [x, y] = l.project(p.mouth.clone().add(a.hull.position))
    circ(x, y, 4.2 + Math.min(5, Math.sqrt(p.raw)), gold, 1.8)
    circ(x, y, 2, white)
  }
}

export async function joint(c, t) {
  const trials = (await file('measure/showcase.json')).vehicles.ball
  const second = c.voice[1] - 0.2
  const final = c.voice[3]
  const slow = t >= second
  const last = Math.max(...Object.values(trials).map((m) => m.ticks / 25)) + 2
  const dt = clamp(
    !slow ? t - 0.86 : t < final ? (t - second) * 0.4 : (final - second) * 0.4 + t - final,
    0,
    last,
  )
  for (const [i, m] of ['limbs', 'both', 'jets'].entries()) {
    const x = i * 610 + 44,
      y = 201,
      w = 610,
      h = 453,
      mid = x + w / 2,
      col = colors[m]
    const T = trials[m].ticks / 25
    const time = Math.min(dt, T + 2)
    const v = await draw(
      { key: 'ball', which: which('ball', m), time },
      {
        x,
        y,
        w,
        h,
        ortho: true,
        axis: slow ? [0.62, -1, 0.12] : [1, 0.66, 0.39],
        target: slow ? [1.9, 0, -0.25] : [1.25, 0, -0.62],
        span: slow ? 24.3 : 25.4,
        halo: col,
        haze: i === 1 ? 0.21 : 0.13,
        behind: m !== 'limbs' ? proxy : null,
        after: activity,
      },
    )
    if (i) halfLine(x, 141, 644)
    txt(labels[m], mid, 164, 34, col, 700, 'center')
    const delta = at(v.a, 'error')
    const state = dt >= T + 2 ? '通过复核' : dt >= T ? '无驱动滑行' : dt > 0 ? '驱动中' : '初态'
    txt(state, x + 58, 668, 28, dt >= T ? col : pale, 600)
    mono((delta < 0.001 ? '<0.001' : format(delta)) + '°', x + w - 55, 669, 32, white, 'right')
    txt('关断', x + 58, 749, 27, grey)
    num(duration(T), x + w - 56, 746, 53, col, 'right')
    const left = x + 58,
      width = w - 114
    line(left, 802, left + (width * T) / last, 802, color(col, 0.48), 6)
    line(left + (width * T) / last, 802, left + (width * (T + 2)) / last, 802, color(grey, 0.75), 5, [6, 5])
    const pos = left + (width * time) / last
    if (time > 0) line(left, 802, Math.min(pos, left + (width * T) / last), 802, col, 6)
    const stop = left + (width * T) / last
    line(stop, 790, stop, 814, white, 2)
    circ(pos, 802, 7, white)
  }
  txt('铁球  /  斜轴 30°', 88, 895, 29, white, 600)
  txt('角度数值为剩余角   ·   虚线为两秒复核', 940, 895, 28, pale, 500, 'center')
  mono(stamp(dt), 1822, 896, 39, white, 'right', 700)
  header(c, '同步回放   /   ' + (!slow ? '原速' : t < final ? '另一视角  0.4×' : '原速'))
}

export async function best(c, t) {
  const data = (await file('measure/showcase.json')).vehicles
  const ids = ['oggo', 'zeong', 'ball', 'rx78', 'zaku', 'rx78', 'ball', 'zeong', 'oggo', 'ball']
  const stops = [0, 2.55, 5.25, 8.4, 11.3, 14.2, 16.2, 17.95, 19.8, 21.8, c.frames / 30]
  const j = ids.findIndex((_, i) => t < stops[i + 1])
  const k = ids[j],
    r = data[k].allow,
    mode = r.mode,
    col = colors[mode]
  const T = r.ticks / 25,
    u = clamp((t - stops[j]) / (stops[j + 1] - stops[j]))
  const lens = {
    x: 29,
    y: 186,
    w: 591,
    h: 567,
    axis: axis[k],
    halo: col,
    haze: 0.16,
    behind: mode === 'limbs' ? null : proxy,
  }
  await fitted({ key: k, which: which(k, mode), time: T * u }, lens, T, 19, 0.88)
  txt(rigs[k].name, 327, 160, 34, white, 700, 'center')
  txt(mode === 'limbs' ? '关阀，纯肢体' : labels[mode], 328, 786, 30, col, 600, 'center')
  num(duration(T), 327, 868, 62, col, 'center')
  band(125, 927, 407, u, 1, col)
  halfLine(648, 147, 772)
  txt('机体', 719, 174, 29, pale, 500)
  for (const [i, title] of ['纯肢体', '仅喷口', '允许联合'].entries()) {
    const x = 1067 + i * 287
    txt(title, x, 176, 32, [sea, blue, gold][i], 700, 'center')
  }
  for (const [i, key] of fleet.entries()) {
    const y = 274 + 114 * i,
      m = data[key],
      slowest = 15
    const pick = m.allow.mode
    const speedup = Math.min(m.limbs.ticks, m.jets.ticks) - m.allow.ticks
    const lit = key === k
    if (lit) filled(694, y - 49, 1135, 111, color(colors[pick], 0.09))
    txt(rigs[key].name, 718, y, 30, white, 600)
    for (const [n, tag] of ['limbs', 'jets', 'allow'].entries()) {
      const time = m[tag].ticks / 25,
        x = 1067 + 287 * n
      const hue = n === 2 ? colors[pick] : n === 0 ? sea : blue
      const a = phase(t, 0.16 + (i + n) * 0.28, 0.93 + (i + n) * 0.28)
      num(
        duration(time),
        x + 92,
        y,
        n === 2 ? 41 : 36,
        color(n === 2 ? hue : pale, a),
        'right',
        n === 2 ? 700 : 500,
      )
      line(x - 94, y + 39, x + 100, y + 39, color(grey, 0.21), 4)
      if (a > 0) line(x - 94, y + 39, x - 94 + 194 * (time / slowest) * a, y + 39, hue, 6)
    }
    if (t > 3.1) txt(speedup ? '更快' : '持平', 1790, y, 26, colors[pick], 600, 'center')
  }
  line(715, 810, 1830, 810, color(grey, 0.48), 1.6)
  txt('允许联合时保留两种单独方案，择优执行', 724, 865, 30, white, 600)
  txt('关节末姿自由  ·  逐关节限速、限力矩  ·  未限制关节总功率', 724, 917, 26, grey, 500)
  header(c, '斜轴 30°  /  左图按动作进度播放')
}
