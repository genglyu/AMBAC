import { stamp } from './ink.js'
import {
  save,
  back,
  path,
  line,
  circ,
  clamp,
  num,
  mono,
  txt,
  tag,
  phase,
  lerp,
  color,
  header,
  band,
  tau,
  beam,
  marker,
  white,
  grey,
  gold,
  pale,
  sea,
  blue,
  fire,
  black,
  format,
  radians,
} from './ink.js'
import { at, draw, halfLine, reticle, V, Qi, interpolate, sampleAt, file } from './view.js'
import { plot, opposite, key } from './chart.js'

const T = 9.24
const signed = (v, places = 1) => (v > 0.5 * 10 ** -places ? '+' : '') + format(v, places)
const overhead = [0, -0.0001, 1]

function bodyTrace(a, l, parts, location, c, dt = 1.3) {
  const left = Math.max(0, a.time - dt)
  for (const j of parts) {
    const b = a.members[j]
    const p = l.project(V(location).applyQuaternion(b.quaternion).add(b.position))
    let data = []
    for (let i = sampleAt(left, a.z.t)[0]; i <= a.pair[0]; i++) {
      const r = a.z.body[i][j]
      data.push(
        l.project(
          V(location)
            .applyQuaternion(Qi(r.slice(3)))
            .add(V(r.slice(0, 3))),
        ),
      )
    }
    data.push(p)
    path(data, '#08122184', 8)
    path(data, c, 4)
    marker(p[0], p[1], c, 5)
  }
}
function compass(a, l, opacity = 1) {
  save(opacity)
  const [x, y] = l.project(a.origin),
    r = l.h * 0.419
  for (let i = 0; i < 72; i++) {
    const d = (i * tau) / 72
    const f = (n) => [x + Math.cos(d) * n, y + Math.sin(d) * n]
    path([f(i % 3 === 0 ? r - 15 : r - 7), f(r)], color(grey, 0.7), 1.7)
  }
  circ(x, y, r, color(grey, 0.55), 1.3)
  line(x, y, x + r, y, color(white, 0.65), 2.5, [7, 6])
  const angle = radians(at(a, 'yaw'))
  circ(x, y, r - 18, sea, 6, Math.min(0, -angle), Math.max(0, -angle))
  path(
    [
      [x, y],
      [x + Math.cos(angle) * (r + 12), y - Math.sin(angle) * (r + 12)],
    ],
    color(black, 0.47),
    8,
  )
  beam(x, y, x + Math.cos(angle) * (r + 12), y - Math.sin(angle) * (r + 12), sea, 4.4, 19)
  reticle(x, y, white, 10)
  back()
}
function timebar(time, label) {
  mono(stamp(time), 126, 918, 31, white, 'left', 700)
  band(329, 920, 389, time, T, sea)
  txt(label, 916, 915, 27, pale, 500, 'right')
}

export async function pivot(c, t) {
  const time = clamp((t - 5.08) * 0.5, 0, T)
  const tilt = phase(t, 3.4, 7.18)
  const { a } = await draw(
    { key: 'mech-demo-swing', time },
    {
      x: 42,
      y: 99,
      w: 939,
      h: 791,
      span: lerp(23, 19, tilt),
      target: [0, 0, lerp(-1.72, -0.62, tilt)],
      axis: [0.86 * (1 - tilt), -0.79 * (1 - tilt) - 0.0001, lerp(0.23, 1, tilt)],
      turn: 0.23 * (1 - phase(t, 0.05, 4.3)),
      ortho: true,
      halo: blue,
      after(a, l) {
        compass(a, l, tilt)
        save(tilt)
        bodyTrace(a, l, [1, 2], [0, 0, -5.86], fire, 0.94)
        back()
      },
    },
  )
  header(c, '60 吨对称模型    /    锁定双腿')
  halfLine(980, 127, 825)
  timebar(time, t < 5.08 ? '初始姿态' : time >= T ? '回到原位' : '慢放  0.5×')
  tag('绕质心的竖直轴角动量', 1061, 181, white)
  mono('kN·m·s', 1815, 181, 24, grey, 'right')
  const body = at(a, 'trunk')[2],
    total = at(a, 'H')[2]
  for (const [i, [label, v, col]] of [
    ['双臂与双腿', total - body, fire],
    ['躯干', body, sea],
  ].entries()) {
    const y = 265 + i * 103
    txt(label, 1061, y, 29, pale, 500)
    mono(signed(v, 2), 1815, y, 32, col, 'right', 700)
    opposite(1072, y + 47, 734, v, 52, col)
  }
  line(1061, 462, 1815, 462, color(grey, 0.49))
  txt('合计', 1061, 506, 28, white)
  mono(format(total, 2), 1815, 506, 36, white, 'right', 700)
  const chart = plot(1130, 654, 688, 219, [0, T], [-22, 22], {
    yt: [-20, 0, 20],
    xt: [0, 2, 4, 6, 8, [9.24, '9.24']],
  })
  const v = at(a, 'yaw')
  tag('机身偏航角', 1061, 593, sea)
  mono(signed(v, 2) + '°', 1815, 593, 39, sea, 'right', 700)
  chart.guide(time)
  chart.draw(a.z.t, a.z.yaw, sea, time, { width: 5 })
  txt('时间  /  s', 1819, 940, 22, grey, 400, 'right')
}

function inertia(angle) {
  const b = radians(angle[0]),
    s = radians(angle[3])
  const arm = 6000 * (3.6 ** 2 + 3.35 ** 2 * Math.sin(b) ** 2) + 1800 + 19200 * Math.sin(b) ** 2
  const leg = 9000 * (1.28 + 4.8 * Math.sin(s)) ** 2 + 8100 + 68400 * Math.sin(s) ** 2
  return (110000 + 2 * (arm + leg)) / 1000
}

export async function loop(c, t) {
  const time = clamp((t - 0.81) * 0.4, 0, T)
  const { a } = await draw(
    { key: 'mech-demo-loop', time },
    {
      x: 28,
      y: 127,
      w: 939,
      h: 727,
      span: 23.2,
      target: [0, 0, -1.55],
      axis: [1, -0.18, 0.29],
      ortho: true,
      plane: { z: -11.6, r: 11.3, step: 3, c: blue, alpha: 0.67 },
      halo: blue,
      after(a, l) {
        bodyTrace(a, l, [3, 4], [0, 0, -4.8], gold, 1.76)
        bodyTrace(a, l, [1, 2], [0, 0, -3.35], fire, 1.4)
      },
    },
  )
  const z = a.z,
    u = at(a, 'angles'),
    yaw = at(a, 'yaw')
  header(c, '60 吨对称模型    /    肩髋联动')
  halfLine(980, 138, 795)
  timebar(time, time >= T ? '末帧定格' : '慢放  0.4×')
  tag('机身偏航角', 1058, 188, sea)
  num(signed(yaw, 2) + '°', 1052, 316, 101, white, 'left', 650)
  // Top inset uses exactly the same pose as the perspective panel.
  await draw(
    { key: 'mech-demo-loop', time },
    {
      x: 1490,
      y: 94,
      w: 365,
      h: 341,
      axis: overhead,
      ortho: true,
      target: [0, 0, -0.62],
      span: 20.6,
      after: compass,
    },
  )
  key(1057, 467, '左肩摆角', fire)
  mono(signed(u[0], 1) + '°', 1378, 467, 30, fire, 'right', 700)
  key(1462, 467, '髋部外展', gold)
  mono(format(u[3], 1) + '°', 1810, 467, 30, gold, 'right', 700)
  const chart = plot(1120, 525, 690, 223, [0, T], [-60, 60], {
    yt: [
      [-60, '−60°'],
      [0, '0°'],
      [60, '60°'],
    ],
    xt: [0, 2, 4, 6, 8, [T, '9.24']],
  })
  chart.guide(time)
  for (const [j, col] of [
    [0, fire],
    [3, gold],
  ])
    chart.draw(
      z.t,
      z.angles.map((v) => v[j]),
      col,
      time,
    )
  txt('时间  /  s', 1813, 809, 22, grey, 400, 'right')
  const I = inertia(u)
  txt('竖直轴转动惯量', 1057, 869, 28, pale, 500)
  num(format(I, 1) + ' t·m²', 1815, 870, 41, blue, 'right', 610)
  band(1057, 919, 758, I, 800, blue)
}

export async function pathOrder(c, t) {
  const reversed = t >= 11.47,
    accent = reversed ? fire : sea
  const time = clamp(t - (reversed ? 11.62 : 1.24), 0, T)
  const keyname = reversed ? 'back' : 'loop'
  const z = await file('new/mech-demo-' + keyname + '.json')
  const series = z.angles
  const idx = sampleAt(time, z.t),
    here = interpolate(series, idx)
  const chart = plot(165, 273, 754, 503, [-65, 65], [-3, 40], {
    xt: [-60, -30, 0, 30, 60],
    yt: [0, 10, 20, 30, 40],
    xlabel: '左肩摆角  /  °',
    ylabel: '髋部外展  /  °',
  })
  const route = series.map((p) => chart.p(p[0], p[3]))
  path(route, color(accent, 0.49), 3, [6, 8], color(accent, 0.09))
  const tip = chart.p(here[0], here[3])
  path([...route.slice(0, idx[0] + 1), tip], accent, 6)
  for (const k of [59, 152, 256, 355]) {
    const p = route[k - 6],
      q = route[k + 8]
    beam(p[0], p[1], q[0], q[1], k < idx[0] ? white : color(accent, 0.81), 4, 20)
  }
  const [x, y] = chart.p(0, 0)
  circ(x, y, 9, black)
  circ(x, y, 8, white, 3)
  txt('起点与终点', x, y - 42, 24, pale, 500, 'center')
  marker(tip[0], tip[1], accent, 8)
  txt(reversed ? '逆时针' : '顺时针', 533, 517, 38, accent, 700, 'center')
  mono(stamp(time), 533, 566, 27, pale, 'center')
  tag('关节路径', 91, 161, white)
  halfLine(994, 134, 760)
  const { a } = await draw(
    { key: 'mech-demo-' + keyname, time },
    {
      x: 1075,
      y: 141,
      w: 757,
      h: 503,
      span: 20,
      target: [0, 0, -0.62],
      axis: overhead,
      ortho: true,
      halo: blue,
      after(a, l) {
        compass(a, l)
      },
    },
  )
  tag('机身偏航角', 1065, 161, white)
  num(signed(at(a, 'yaw'), 1) + '°', 1820, 169, 53, accent, 'right', 640)
  const yaw = plot(1130, 685, 684, 175, [0, T], [-20, 20], {
    yt: [
      [-15, '−15°'],
      [0, '0°'],
      [15, '15°'],
    ],
    xt: [0, 2, 4, 6, 8, [T, '9.24']],
  })
  if (reversed) {
    let f = await file('new/mech-demo-loop.json')
    yaw.draw(f.t, f.yaw, color(sea, 0.61), Infinity, { width: 3, dash: [8, 6], dot: false })
  }
  yaw.guide(time)
  yaw.draw(z.t, z.yaw, accent, time, { width: 5 })
  key(123, 919, '正走  +15°', sea, 29)
  if (t >= 11.47) key(433, 919, '反走  −15°', fire, 29)
  txt('时间  /  s', 1810, 927, 23, grey, 400, 'right')
  header(c, time >= T ? '关节复位  /  末帧定格' : '同一个起点  /  原速')
}
