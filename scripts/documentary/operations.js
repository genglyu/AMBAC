import { PI, clamp, mix, phase, interpolate, draw3, V } from './studio.js'
import {
  box,
  small,
  circle,
  num,
  line,
  poly,
  tx,
  readout,
  stage,
  tag,
  title,
  arrow,
  point,
  timer,
  axisChart,
  dial,
  paper,
  teal,
  orange,
  blue,
  mute,
  pale,
  red,
  rule,
  names,
  listLine,
  ink,
} from './draw.js'

const track = (t, a, b) => clamp((t - a) / (b - a))
const mag = (p) => Math.hypot(...p)
const deg = (v) => (180 * v) / PI
function marker(msg, c, x, y) {
  line([x, y - 9], [x + 33, y - 9], c, 5)
  tx(msg, x + 48, y, 28, pale)
}

function guide(p, a, v, c) {
  const z = p(a),
    h = p(a.slice().map((x, i) => x + v[i]))
  arrow(z, h, c, 6, 21)
  circle(...z, 7, paper)
}
export const operations = {
  retreat({ m, voice, t, sec }) {
    stage(t, { focus: 478, stars: 1.2 })
    title('后撤、滚转与连续变向')
    const a1 = voice[2] - 0.3,
      a2 = voice[3] + 1.25
    const s =
      t < a1
        ? 11.2 * track(t, 0.32, a1)
        : t < a2
          ? 11.2 + 12 * track(t, a1, a2)
          : 23.2 + 2 * phase(t, a2, sec - 2)
    const a = m.rx78.pose('exit', '', s),
      z = a.z
    const q = a.hull.quaternion
    const speed = interpolate(z.speed, a.pair),
      v = V(interpolate(z.velocity, a.pair)),
      b = V([0, 0, 1]).applyQuaternion(q)
    const p = draw3(a.object, {
      x: 509,
      y: 534,
      axis: [0.21, -1, 0.25],
      target: [0, 0, 0],
      span: 35,
      turn: 0,
      clip: [58, 211, 870, 609],
    })
    if (speed > 0.01) guide(p, [0, 0, 0], v.clone().normalize().multiplyScalar(12.4).toArray(), teal)
    guide(p, [0, 0, 0], b.multiplyScalar(10.7).toArray(), orange)
    marker('机身向上方向', orange, 232, 838)
    marker('质心速度', teal, 553, 838)
    timer(s, 25.2, 112, 910, 758)
    tag('早期喷口布局    /    高达    /    零重力', 995, 283, blue, 27)
    const angle = s < 11.2 ? 0 : deg(v.angleTo(V([-1, 0, 0])))
    readout('当前速率', speed.toFixed(1), 'm/s', 995, 370, teal, 63)
    readout('相对后撤方向', angle.toFixed(1), '°', 1450, 370, paper, 63)
    const x = 999,
      y = 572,
      w = 781,
      h = 234
    const to = (a) => [x - (w * a[0]) / 940, y - (h * a[1]) / 360]
    const pts = z.com.filter((_, i) => z.t[i] <= 25.2).map(to)
    for (let k = 0; k < 4; k++) line([x, y + (h * k) / 3], [x + w, y + (h * k) / 3], rule, 1)
    poly(pts, '#658099', 3, [9, 9])
    const j = Math.min(a.i, pts.length - 1)
    poly(pts.slice(0, j + 1), teal, 5)
    point(pts[j], teal)
    const gate = to([-60, 0])
    circle(...gate, 10, orange, 3)
    small('60 m', gate[0] + 13, y - 21, 25, orange)
    small('水平投影    /    向右为 −X，向下为 −Y', x, y + h + 44, 25, mute)
    line([x, 884], [1784, 884], rule)
    small('机身滚转 180°', x, 930, 29, orange)
    small('速度偏转 33.23°', 1788, 930, 29, teal, 'right')
  },
  radius({ d, t, u }) {
    stage(t, { focus: 406, grid: true, stars: 0.25 })
    title('转弯有多急，还要看当时有多快')
    const ix = u < 0.7 ? 1 : 0,
      r = d.departures[ix]
    const x = 383,
      y = 597,
      b = 267,
      R = +r.radius_m
    const a = PI * (1.16 + u * 0.75)
    const pt = [x + b * Math.cos(a), y + b * Math.sin(a)]
    circle(x, y, b, rule, 3)
    const arc = Array.from({ length: 56 }, (_, j) => [
      x + b * Math.cos(a - 0.65 + (j * 0.65) / 55),
      y + b * Math.sin(a - 0.65 + (j * 0.65) / 55),
    ])
    poly(arc, teal, 7)
    line([x, y], pt, mute, 2, [6, 5])
    point(pt, teal, 7)
    arrow(pt, [pt[0] - 143 * Math.sin(a), pt[1] + 143 * Math.cos(a)], teal, 5, 20)
    arrow(pt, mix(pt, [x, y], 0.43), orange, 5, 18)
    num('R = v² / a⊥', x, y + 9, 49, paper, 'center')
    small(names[ix] + '    ' + R.toFixed(1) + ' m', x, y + 73, 30, pale, 'center')
    marker('切向速度', teal, 127, 928)
    marker('法向加速度', orange, 391, 928)
    const xs = [802, 1164, 1472, 1801]
    ;['机体', '最小半径  m', '此时速率  m/s', '关机速率  m/s'].forEach((v, i) =>
      small(v, xs[i], 311, 27, pale, i ? 'right' : 'left'),
    )
    d.departures.forEach((r, i) => {
      const yy = 407 + i * 103,
        c = i === ix ? teal : paper
      if (i === ix) box(780, yy - 61, 1043, 90, teal + '11')
      tx(names[i], 805, yy, 34, c, 620)
      ;['radius_m', 'speed_at_radius_m_s', 'exit_m_s'].forEach((k, j) =>
        num((+r[k]).toFixed(1), xs[j + 1], yy, 45, j === 1 ? orange : c, 'right'),
      )
      line([799, yy + 35], [1801, yy + 35], rule)
    })
    small('各机体都先后撤 60 m，均在 25.2 s 关机。', 801, 929, 29, pale)
  },
  spin({ t, u, b }) {
    stage(t, { focus: null, stars: 0.7 })
    title('受到冲击之后，怎样消除自旋？')
    const T = b.spin_on.z.end,
      s = clamp((u - 0.02) / 0.82) * T
    const left = b.spin_off.z,
      right = b.spin_on.z
    ;['spin_off', 'spin_on'].forEach((k, i) => {
      const a = b[k].pose(s),
        z = a.z,
        c = i ? teal : orange,
        x = 316 + i * 448
      const w = interpolate(z.speed, a.pair)
      tx(i ? '关节与喷口协同' : '只执行关节动作', x, 304, 31, c, 600, 'center')
      dial(x, 531, 190, t * 0.04, 0.39)
      draw3(a.object, { x, y: 536, span: 60, axis: [1, 0.09, 0.24], clip: [x - 217, 325, 434, 424] })
      num(w.toFixed(2) + ' °/s', x, 806, 48, c, 'center')
    })
    timer(s, T, 107, 908, 842)
    tag('十二轴模型    /    起始角速度 (2, −1, 3) °/s', 1053, 300, blue, 25)
    axisChart(1055, 433, 728, 301, {
      times: right.t,
      values: [left.H.map(mag), right.H.map(mag)],
      min: -1,
      max: 80,
      labels: [0, 20, 40, 60, 80],
      names: ['关喷口', '开喷口'],
      colors: [orange, teal],
      time: s,
    })
    small('总角动量大小    /    kN·m·s', 1055, 850, 30, pale)
    small('两次都执行相同的关节目标轨迹。', 1055, 918, 28, mute)
  },
  impact({ m, t, u, voice }) {
    stage(t, { focus: 460 })
    title('自碰撞改变机身转速')
    const s = 0.08 * clamp((u - 0.06) / 0.62),
      a = m.zeong.pose('study', 'hit', s),
      z = a.z
    const c = phase(t, voice[2] - 0.6, voice[2] + 0.65)
    dial(484, 534, 310, t * 0.026, 0.39)
    draw3(a.object, {
      x: 485,
      y: 599,
      span: 35.5,
      target: [0, 0, -0.7],
      axis: [1, 0.45, 0.14],
      turn: -u * 0.63,
    })
    tag('吉翁号    /    左臂撞击    /    慢放', 107, 245, blue, 25)
    timer(s, 0.08, 106, 916, 760, '仿真时间', orange)
    if (c < 0.5)
      ink(1 - 2 * c, () => {
        readout('法向累计冲量', interpolate(z.impulse, a.pair).toFixed(2), 'kN·s', 1050, 321, orange, 64)
        readout('机身角速度差', interpolate(z.effect, a.pair).toFixed(2), '°/s', 1455, 321, teal, 64)
        axisChart(1050, 588, 727, 241, {
          times: z.t.map((v) => v * 1000),
          values: [z.effect],
          min: 0,
          max: 3,
          labels: [0, 1, 2, 3],
          names: ['相对无接触回放的差值   °/s'],
          time: s * 1000,
          xticks: 0,
        })
        ;[0, 20, 40, 60, 80].forEach((n) =>
          num(
            n + (n === 80 ? ' ms' : ''),
            1050 + (727 * n) / 80,
            879,
            24,
            mute,
            n === 0 ? 'left' : n === 80 ? 'right' : 'center',
          ),
        )
      })
    if (c > 0.5)
      ink(2 * c - 1, () => {
        tag('另一组试验    /    故障关节', 1014, 298, orange, 29)
        listLine(1015, 423, '锁死', '固定关节角，重新计算整机惯量。', blue, 39)
        listLine(1015, 601, '失去驱动', '允许自由转动，检查能否恢复稳定。', orange, 39)
        ;[
          ['被动摆动', 2, orange],
          ['增加阻尼', 7, teal],
        ].forEach(([s, n, c], j) => {
          const y = 780 + 106 * j
          tx(s, 1019, y, 34, pale)
          num(n + ' / 8', 1795, y + 2, 49, c, 'right')
          for (let i = 0; i < 8; i++) box(1240 + 49 * i, y - 30, 40, 27, i < n ? c : rule, 2)
        })
      })
  },
  recovery({ m, t, u, voice }) {
    stage(t, { focus: 450 })
    title('铁球  /  右臂移开，喷口重新可用')
    const s =
      t < voice[1]
        ? 1.6 * track(t, 0, voice[1])
        : t < voice[2]
          ? 1.6
          : 1.6 + 20.56 * track(t, voice[2], voice[3] + 2.5)
    const a = m.ball.pose('study', 'lock', s, { fixed: true }),
      z = a.z
    const p = draw3(a.object, {
      x: 449,
      y: 520,
      span: 37,
      axis: [0.25, -1, -0.16],
      turn: 0.62 * u - 0.33,
      target: [0, 0, -1.62],
    })
    const port = a.ports.find((p) => p.v.name === 'rcs_aux_7')
    if (port) {
      const x = p(port.mouth)
      circle(...x, 25, teal, 3)
      point(x, teal)
      small('07', x[0] + 34, x[1] + 7, 25, teal)
    }
    small('随身视角    /    左臂锁定', 481, 856, 26, pale, 'center')
    timer(s, 22.16, 110, 916, 766)
    const speed = interpolate(z.verr, a.pair),
      spin = interpolate(z.spin, a.pair)
    tag('09 号喷口    /    1.60 s 后失效', 1014, 286, s >= 1.6 ? red : mute, 29)
    readout('速度误差', speed.toFixed(2), 'm/s', 1016, 390, teal, 60)
    readout('机身角速度', spin.toFixed(2), '°/s', 1449, 390, orange, 60)
    line([1014, 533], [1798, 533], rule)
    ;[
      ['保持原姿势', '90 秒未达标', red],
      ['重新选择右臂姿势', '22.16 秒达标', teal],
    ].forEach(([l, r, c], i) => {
      const y = 635 + 115 * i
      tx(l, 1016, y, 32, pale, 550)
      tx(r, 1794, y, 36, c, 620, 'right')
    })
    small('右臂外展目标由 6° 调整到 20°，重新分配推力。', 1016, 891, 27, mute)
  },
}
