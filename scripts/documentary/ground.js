import * as T from 'three'
import { PI, clamp, lerp, phase, interpolate, draw3, V, file } from './studio.js'
import {
  box,
  small,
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
  paper,
  teal,
  orange,
  blue,
  mute,
  pale,
  rule,
  names,
} from './draw.js'

const duo = ['rx78', 'zaku'],
  solo = ['rx78']
export const earthshots = {
  uniform: solo,
  stance: solo,
  lunar: duo,
  gravity: duo,
  walk: solo,
  pivot: duo,
  tipping: solo,
  push: solo,
  hoist: solo,
  fixed: duo,
  range: solo,
  lowjump: duo,
  runup: solo,
  wall: duo,
  pulse: solo,
  store: solo,
  charge: solo,
  apex: duo,
  brake: duo,
  reach: solo,
  retime: solo,
}
export async function preload(id, models, data) {
  if (!earthshots[id]) return
  data.stats = await file('footnotes.json')
  for (const k of earthshots[id])
    Object.assign(models[k].data.latest.film, await file('surface-' + k + '.json'))
}
export const pct = (t, a, b) => clamp((t - a) / (b - a))
export function clock(u, sequence) {
  for (let i = 1; i < sequence.length; i++) {
    const [a, x] = sequence[i - 1],
      [b, y] = sequence[i]
    if (u <= b) return lerp(x, y, pct(u, a, b))
  }
  return sequence.at(-1)[1]
}
export const val = (a, k) => interpolate(a.z[k], a.pair)
export const caption = (x, y, s, c = pale, sz = 27) => tx(s, x, y, sz, c, 510, 'center')
export const row = (label, value, x, y, w = 799, c = teal, size = 42) => {
  tx(label, x, y, 30, pale, 500)
  num(value, x + w, y + 2, size, c, 'right')
  line([x, y + 31], [x + w, y + 31], rule)
}
export const view = (m, k, label) => m[k].data.latest.film[label]
function mesh(geometry, c, alpha = 1) {
  return new T.Mesh(
    geometry,
    new T.MeshBasicMaterial({
      color: c,
      transparent: alpha !== 1,
      opacity: alpha,
      toneMapped: false,
      depthWrite: alpha === 1,
      side: T.DoubleSide,
    }),
  )
}
function board() {
  const cv = document.createElement('canvas')
  cv.width = cv.height = 1536
  const k = cv.getContext('2d')
  k.fillStyle = '#162b3c'
  k.fillRect(0, 0, 1536, 1536)
  for (let i = 0; i <= 48; i++) {
    k.fillStyle = i % 5 === 4 ? '#7192af' : '#43647e'
    const thick = i === 24 ? 3 : 1.4
    k.fillRect(32 * i, 0, thick, 1536)
    k.fillRect(0, 32 * i, 1536, thick)
  }
  const fade = k.createRadialGradient(768, 768, 125, 768, 768, 753)
  fade.addColorStop(0, 'rgba(0,0,0,.82)')
  fade.addColorStop(1, 'rgba(0,0,0,0)')
  k.globalCompositeOperation = 'destination-in'
  k.fillStyle = fade
  k.fillRect(0, 0, 1536, 1536)
  const tex = new T.CanvasTexture(cv)
  tex.colorSpace = T.SRGBColorSpace
  const grid = new T.Mesh(
    new T.PlaneGeometry(96, 96),
    new T.MeshBasicMaterial({ map: tex, transparent: true, toneMapped: false, depthWrite: false }),
  )
  grid.position.z = -0.08
  grid.renderOrder = -10
  return grid
}
const marker = mesh(new T.BoxGeometry(1, 9, 36), 0x326781, 0.55)
const bounds = new T.LineSegments(
  new T.EdgesGeometry(marker.geometry),
  new T.LineBasicMaterial({ color: 0xf8bf81, toneMapped: false }),
)
const cap = mesh(new T.BoxGeometry(1, 9, 0.22), 0xffb36b)
cap.position.z = 17.89
marker.add(bounds, cap)
const press = duo.map((_, i) => mesh(new T.PlaneGeometry(1, 1), i ? 0x68a9ff : 0x64ead4, 0.52))
function makeShadow() {
  const cv = document.createElement('canvas')
  cv.width = cv.height = 128
  const t = cv.getContext('2d')
  const grad = t.createRadialGradient(64, 64, 0, 64, 64, 64)
  grad.addColorStop(0, 'rgba(0,0,0,.95)')
  grad.addColorStop(0.55, 'rgba(0,0,0,.48)')
  grad.addColorStop(1, 'rgba(0,0,0,0)')
  t.fillStyle = grad
  t.fillRect(0, 0, 128, 128)
  return new T.Mesh(
    new T.PlaneGeometry(12, 7),
    new T.MeshBasicMaterial({ map: new T.CanvasTexture(cv), transparent: true, depthWrite: false }),
  )
}
const block = mesh(new T.IcosahedronGeometry(1.05, 2), 0xffba6a, 0.92)
const cross = mesh(new T.TorusGeometry(1.12, 0.04, 8, 64), 0xfee0b5)
cross.rotation.x = PI / 2
block.add(cross)
const ground = new T.Group()
let grid, radial
export const leftClip = [77, 222, 852, 627]
export function onFloor(m, k, label, s, opt = {}) {
  const a = m[k].pose('study', label, s, { mechanics: opt.mechanics })
  const z = a.z,
    q = val(a, 'world')
  a.hull.position.fromArray(q)
  if (!grid) {
    grid = board()
    radial = makeShadow()
  }
  ground.clear()
  let com = val(a, 'com')
  if (opt.tip) {
    const [angle, center] = opt.tip,
      origin = V(center),
      rot = new T.Quaternion().setFromAxisAngle(V([0, 1, 0]), angle)
    a.hull.position.sub(origin).applyQuaternion(rot).add(origin)
    a.hull.quaternion.premultiply(rot)
    com = V(com).sub(origin).applyQuaternion(rot).add(origin).toArray()
  }
  grid.position.x = opt.floorX === undefined ? 0 : opt.floorX
  ground.add(grid, a.object)
  const h = z.sole ? val(a, 'sole') : 0
  radial.position.set(com[0], com[1], -0.03)
  radial.material.opacity = 0.72 / (1 + Math.max(h, 0) * 0.2)
  radial.renderOrder = -5
  ground.add(radial)
  if (z.reaction && z.foot) {
    const feet = val(a, 'foot'),
      loads = val(a, 'reaction')
    for (let j = 0; j < 2; j++) {
      const pad = press[j]
      pad.scale.set(k === 'rx78' ? 4.68 : 4.5, 2.26, 1)
      pad.position.set(feet[j * 3], feet[j * 3 + 1], 0.015)
      pad.rotation.z = (val(a, 'yaw') * PI) / 180
      pad.renderOrder = -2
      pad.material.opacity = clamp((loads[j] / z.weight) * 1.4, 0, 0.7)
      ground.add(pad)
    }
  }
  if (opt.wall) {
    marker.position.set(z.summary.wall_x_m, 0, 18)
    ground.add(marker)
  }
  if (z.hand) {
    block.position.fromArray(val(a, 'hand'))
    ground.add(block)
  }
  for (const jet of a.fire) {
    if (!jet.visible) continue
    const axis = V([0, 1, 0]).applyQuaternion(jet.quaternion).applyQuaternion(a.hull.quaternion)
    const loc = jet.position.clone().applyQuaternion(a.hull.quaternion).add(a.hull.position)
    if (axis.z < 0) jet.scale.y = Math.max(0.01, Math.min(jet.scale.y, loc.z / -axis.z))
  }
  const p = draw3(ground, {
    x: 494,
    y: 532,
    target: [0, 0, 8.5],
    axis: [0.92, -0.48, 0.14],
    span: 33.8,
    clip: leftClip,
    ...opt,
  })
  if (opt.showCOM) point(p(com), teal, 7)
  return { a, p, z, com, h, info: z.summary }
}

export const surface = {
  uniform({ m, t, u }) {
    stage(t, { focus: null, stars: 0.82 })
    title('拿走地板，再比较三种重力')
    const s = 1.28 * pct(u, 0.17, 0.85)
    const mid = [377, 958, 1539]
    ;[0, 1.624, 9.80665].forEach((G, i) => {
      const x = mid[i],
        c = [teal, blue, orange][i],
        a = m.rx78.pose('study', 'dry', s)
      const drop = 0.5 * G * s ** 2
      caption(x, 280, ['零重力', '月面重力', '地球重力'][i], c, 37)
      num(G.toFixed(i ? 3 : 0) + ' m/s²', x, 330, 27, pale, 'center')
      a.hull.position.fromArray(val(a, 'world')).sub(V(val(a, 'com')))
      const p = draw3(a.object, { x, y: 514, span: 65, target: [0, 0, drop], axis: [1, -0.33, 0.13] })
      const yy = p([0, 0, 0])[1],
        top = p([0, 0, drop])[1]
      line([x - 203, top], [x - 113, top], mute, 2, [5, 5])
      if (drop > 0.25) arrow([x - 167, top], [x - 167, yy], c, 4, 14)
      point([x - 167, yy], c, 5)
      caption(x, 855, '下落  ' + drop.toFixed(2) + ' m', paper, 33)
      if (i < 2) line([x + 291, 254], [x + 291, 860], rule)
    })
    timer(s, 1.28, 112, 925, 770)
    small('同一初态与关节指令，三组都转过 30°。', 1793, 925, 29, teal, 'right')
  },
  stance({ m, t, u }) {
    stage(t, { focus: 489, stars: 0.15 })
    title('脚底的力，怎样分给两条腿？')
    const s = 9.92 * pct(u, 0.02, 0.9)
    const { a, z, p, info } = onFloor(m, 'rx78', 'earth_stance', s, {
      axis: [1, -0.09, 0.13],
      showCOM: true,
    })
    const load = val(a, 'reaction'),
      feet = val(a, 'foot')
    load.forEach((n, i) => {
      const v = feet.slice(3 * i, 3 * i + 3)
      arrow(p(v), p([v[0], v[1], v[2] + n / 93]), i ? blue : teal, 8, 21)
    })
    timer(s, z.summary.time, 109, 906, 734)
    tag('高达    /    地球重力    /    双脚支撑', 1009, 283, teal, 27)
    const plot = z.reaction.map(([l, r]) => (l + r > 0 ? (100 * l) / (l + r) : 50))
    axisChart(1040, 423, 734, 267, {
      times: z.t,
      values: [plot, plot.map((x) => 100 - x)],
      min: 0,
      max: 100,
      labels: [0, 50, 100],
      names: ['左脚占比  %', '右脚占比  %'],
      time: s,
      colors: [teal, blue],
    })
    row('原支撑点    /    踝关节', '120.3%', 1009, 815, 775, orange)
    row(
      '后移 0.34 m    /    膝关节',
      (100 * info.torque_fraction).toFixed(1) + '%',
      1009,
      902,
      775,
      teal,
    )
  },
  lunar({ m, t, u }) {
    stage(t, { focus: null, stars: 0.49 })
    title('在月面起跳，用肢体在空中转身')
    const s = clock(u, [
      [0, 0.24],
      [0.2, 3.21],
      [0.32, 3.805],
      [0.71, 6.31],
      [0.88, 7.19],
      [1, 11.72],
    ])
    const y = 848
    duo.forEach((k, i) => {
      const x = 480 + 926 * i,
        info = view(m, k, 'lunar').summary
      const { a, h } = onFloor(m, k, 'lunar', s, {
        x,
        y: 540,
        span: 39,
        axis: [1, -0.41, 0.35],
        target: [0, 0, 9.56],
        turn: u * 0.85 - 0.27,
        clip: [x - 399, 263, 798, 530],
      })
      const airborne = s >= info.takeoff_s && s < info.touchdown_s
      caption(
        x,
        263,
        names[i] + '    /    ' + (airborne ? '腾空' : s < info.takeoff_s ? '准备与蹬伸' : '落地回稳'),
        airborne ? teal : pale,
        31,
      )
      num(val(a, 'yaw').toFixed(2) + '°', x - 192, y, 47, teal, 'center')
      small('机身偏航', x - 192, y + 44, 27, pale, 'center')
      num(Math.max(0, h).toFixed(2) + ' m', x + 187, y, 47, orange, 'center')
      small('脚底净高', x + 187, y + 44, 27, pale, 'center')
    })
    line([956, 245], [956, 919], rule)
    small('1.624 m/s²    /    无喷口', 1801, 166, 29, blue, 'right')
  },
  gravity({ m, t, u }) {
    stage(t, { focus: 481, stars: 0.19 })
    title('地球重力压缩了空中动作的时间')
    const s = clock(u, [
      [0, 0.2],
      [0.28, 1.1],
      [0.49, 1.54],
      [0.81, 2.55],
      [1, 5.91],
    ])
    const base = view(m, 'rx78', 'high_jump').summary
    onFloor(m, 'rx78', 'high_jump', s, { span: 36.7, target: [0, 0, 9.6], axis: [1, -0.5, 0.26] })
    timer(s, base.time, 107, 917, 738)
    const opts = [
      ['月面实测', 2.52, blue],
      ['同速起跳    /    地球估算', 0.432, orange],
      ['强化关节    /    地球实测', base.air_s, teal],
    ]
    tag('高达    /    腾空时长', 998, 290, teal, 29)
    opts.forEach(([n, v, c], i) => {
      const y = 406 + i * 151
      tx(n, 1003, y, 32, pale, 530)
      num(v.toFixed(2) + ' s', 1799, y + 3, 48, c, 'right')
      box(1006, y + 32, 786, 12, rule)
      box(1006, y + 32, ((786 * v) / 2.52) * phase(u, 0.03 + i * 0.17, 0.18 + i * 0.17), 12, c)
    })
    small('地球强化组    /    额定力矩 ×16    /    转速 ×4', 1005, 852, 28, pale)
    small('两台机体均完成 10° 转向并站稳。', 1005, 914, 28, teal)
  },
  walk({ m, t, u }) {
    stage(t, { focus: 468, stars: 0.12 })
    title('交替支撑，怎样迈出下一步？')
    const label = 'straight_fast',
      z = view(m, 'rx78', label),
      r = z.summary
    const s = r.active_start_s - 0.75 + (r.command_window_s + 1.5) * pct(u, 0.03, 0.97)
    const { p, com, a } = onFloor(m, 'rx78', label, s, {
      target: [2.4, 0, 8.9],
      axis: [0.37, -1, 0.22],
      span: 34,
      showCOM: true,
    })
    const foot = val(a, 'foot')
    const prop = val(a, 'reaction')
    line(p(com), p([com[0], com[1], 0]), teal, 2, [5, 5])
    const y = 337
    ;[0, 1].forEach((i) => {
      const v = foot.slice(i * 3, i * 3 + 3),
        c = i ? blue : teal
      if (prop[i] > 20) arrow(p(v), p([v[0], v[1], v[2] + prop[i] / 112]), c, 7, 19)
      readout(i ? '右脚支撑力' : '左脚支撑力', prop[i].toFixed(0), 'kN', 1009 + i * 435, y, c, 59)
    })
    const chron = z.t.map((t) => t - r.active_start_s)
    const ii = chron
      .map((t, j) => j)
      .filter((i) => chron[i] >= -0.75 && chron[i] <= r.command_window_s + 0.75)
    axisChart(1040, 558, 741, 216, {
      times: ii.map((i) => chron[i]),
      values: [0, 1].map((k) => ii.map((i) => z.reaction[i][k])),
      min: -10,
      max: 850,
      labels: [0, 400, 800],
      names: ['左脚', '右脚'],
      time: s - r.active_start_s,
      colors: [teal, blue],
    })
    small('高达    /    地球重力    /    力矩 ×4    转速 ×2', 112, 915, 27, pale)
    small('四次换脚    /    指令窗口 5.49 s    /    前进 3.90 m', 1000, 916, 28, teal)
  },
  pivot({ m, t, voice }) {
    stage(t, { focus: null, stars: 0.18 })
    title('地面转弯与原地换向')
    const labels = ['arc_tuned', 'pivot_fast', 'arc_moon']
    const cuts = [0, voice[2], voice[3], voice[3] + 6.4]
    const n = t < cuts[1] ? 0 : t < cuts[2] ? 1 : 2
    const label = labels[n],
      k = n === 0 ? 'zaku' : 'rx78',
      j = duo.indexOf(k),
      z = view(m, k, label),
      r = z.summary
    const s = r.active_start_s + r.command_window_s * pct(t, cuts[n], cuts[n + 1] - 0.15)
    const { a } = onFloor(m, k, label, s, {
      target: [n === 1 ? 0 : 2, 0, 8.5],
      axis: [0.55, -1, 0.33],
      span: 34.9,
    })
    caption(
      491,
      904,
      names[j] +
        '    /    ' +
        ['地球弯道', '地球原地换向', '月面弯道'][n] +
        '    /    ' +
        val(a, 'yaw').toFixed(1) +
        '°',
      teal,
      31,
    )
    tag('四次换脚    /    脚印与机身朝向', 1028, 277, blue, 27)
    const xy = (f, i) => [1104 + f[3 * i] * 123, 550 - f[3 * i + 1] * 70]
    ;[0, 1].forEach((i) => {
      const c = i ? blue : teal
      const ft = z.foot.map((f) => xy(f, i))
      poly(ft, c + '70', 3)
      poly(ft.slice(0, a.i + 1), c, 5)
      point(xy(val(a, 'foot'), i), c)
    })
    const center = val(a, 'com'),
      ang = (val(a, 'yaw') * PI) / 180,
      b = [1104 + center[0] * 123, 550 - 70 * center[1]]
    arrow(b, [b[0] + 113 * Math.cos(ang), b[1] - 67 * Math.sin(ang)], orange, 6, 20)
    ;[
      ['地球弯道 24°', '10.66 s'],
      ['地球原地 30°', '5.49 s'],
      ['月面弯道 24°', '15.60 s'],
    ].forEach(([s, v], i) => {
      const y = 776 + 68 * i,
        c = n === i ? teal : mute
      tx(s, 1027, y, 30, c, n === i ? 650 : 500)
      num(v, 1782, y, 37, c, 'right')
    })
    small('原地换向采用强化关节', 1794, 175, 27, pale, 'right')
  },
}
