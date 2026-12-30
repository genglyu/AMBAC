import { stamp } from './ink.js'
import {
  save,
  back,
  clip,
  path,
  line,
  filled,
  clamp,
  num,
  mono,
  txt,
  tag,
  phase,
  lerp,
  color,
  header,
  ticks,
  tau,
  marker,
  white,
  grey,
  gold,
  pale,
  sea,
  blue,
  muted,
  black,
  format,
  zh,
  gradient,
} from './ink.js'
import {
  at,
  readAt,
  draw,
  halfLine,
  reticle,
  V,
  interpolate,
  file,
  fitted,
  readout,
  scaleRuler,
  rail,
  trail,
  plane,
} from './view.js'
import { plot, key } from './chart.js'

export async function spin(c, t) {
  const delayed = t >= c.voice[2] - 0.14
  const motion = 16.364877
  for (let j = 0; j < 2; j++) {
    const x = 960 * j,
      hue = j ? sea : gold
    let dt = j ? clamp((t - c.voice[2] + 0.14) * 2.48, 0, motion) : clamp((t - 0.32) * 1.37, 0, motion)
    const spec = { key: j ? 'mech-spin_on' : 'mech-spin_off', time: dt }
    tag(j ? '喷口开启' : '喷口关闭', x + 75, 165, hue)
    mono(stamp(dt), x + 877, 165, 31, pale, 'right')
    const { a } = await fitted(
      spec,
      {
        x: x + 14,
        y: 202,
        w: 932,
        h: 385,
        axis: [0.83, -0.58, 0.33],
        target: [0, 0, -0.62],
        halo: hue,
        haze: 0.077,
        dial: [793, 244, 49],
      },
      motion,
      16,
      0.98,
    )
    let z = a.z
    const h = plot(x + 165, 682, 680, 140, [0, motion], [0, 75], {
      xt: [0, 4, 8, 12, 16],
      yt: [0, 30, 60],
      ylabel: '总角动量大小   /   kN·m·s',
    })
    const H = h.draw(
      z.t,
      z.H.map((v) => Math.hypot(...v)),
      hue,
      dt,
      { width: 5, fade: 0 },
    )
    h.guide(dt)
    mono(format(H) + ' kN·m·s', x + 848, 645, 29, hue, 'right', 600)
    txt('时间  /  s', x + 853, 875, 22, grey, 500, 'right')
    txt('机身角速率', x + 83, 913, 30, pale, 500)
    num(format(at(a, 'speed')) + ' °/s', x + 582, 913, 52, hue, 'right')
    txt(
      j ? (delayed ? (dt === motion ? '末帧' : '2.48×') : '初姿') : dt === motion ? '末帧' : '1.37×',
      x + 80,
      257,
      24,
      grey,
      500,
    )
  }
  halfLine(960, 132, 792)
  header(c, '十二轴模型  /  初始角速度 (2, −1, 3) °/s')
}

const rush = (which, time) => ({ mode: 'rush', key: 'rx78', which, time })
function dragPoint(lens, loc, c, label, side, offset) {
  let [x, y] = lens.project(loc)
  if (y < 25 || y > 699 || x > 1050 || x < 15) return
  let u = clamp(x + side * 124, 167, 901),
    v = side > 0 ? 645 : 128
  reticle(x, y, c, 16)
  line(x + side * 5, y + Math.sign(offset) * 15, u, v, color(black, 0.9), 5)
  line(x + side * 5, y + Math.sign(offset) * 15, u, v, c, 2.6)
  txt(label, u + side * 11, v, 28, c, 600, side === 1 ? 'left' : 'right', 180, zh, 5)
}
const combined = (a, b) => a.map((v, k) => (61750 * v + 3000 * b[k]) / 64750)
export async function shield(c, t) {
  const pulse = t >= 17.76,
    rate = t < 5.4 ? 0.23 : pulse ? 1 : 0.323
  const time =
    t < 5.4
      ? 0.23 * t
      : pulse
        ? Math.min(10.4, 5.24 + t - 17.76)
        : Math.min(5.24, 1.242 + 0.323 * (t - 5.4))
  const change = phase(t, 3.93, 9.84),
    accel = phase(t, 17.75, 22.44)
  const { a } = await draw(rush('draw', time), {
    x: 15,
    y: 155,
    w: 1100,
    h: 752,
    span: lerp(21.3, 26.2, change) + accel * 16,
    axis: [1, 0.56, 0.39],
    turn: 0.51 * (1 - change) - accel * 1.45,
    target: (a) => [a.origin[0] * 0.51 - 2 * change, 2 + change * 2, -0.25],
    halo: blue,
    haze: 0.15,
    behind(a, l) {
      plane(l, { z: -11.5, r: 19, step: 5, polar: false })
      for (let j = 0; j < 2; j++) trail(l, a.z, time, a.z.tracks[j], j ? gold : sea, { width: 4 })
    },
    after(a, l) {
      dragPoint(l, interpolate(a.z.tracks[1], a.pair), gold, '盾牌质心', -1, -76)
      dragPoint(l, a.origin, sea, '机体质心', 1, 96)
    },
  })
  let z = a.z
  const [body, plate] = z.tracks
  const i = z.t.findIndex((v) => v >= 0.56)
  const dir = V(plate[i + 1])
    .sub(V(plate[i]))
    .normalize()
  const displacement = (q) => q.map((v) => V(v).sub(V(q[i])).dot(dir))
  const s = displacement(plate),
    b = displacement(body),
    m = displacement(body.map((v, j) => combined(v, plate[j])))
  const x = 1216
  const release = time >= 0.56
  const tagLine = !release
    ? '分离前'
    : time < 5.24
      ? '分离后  /  无喷流'
      : time < 8.32
        ? '姿态喷口启动'
        : '主推进启动'
  tag(tagLine, 1130, 181, pulse ? blue : sea)
  mono(stamp(time), 1824, 181, 31, white, 'right')
  if (t < 17.76) {
    const h = plot(x, 334, 557, 332, [0, 5.24], [-1, 8], {
      xt: [0, 1, 2, 3, 4, 5],
      yt: [0, 2, 4, 6, 8],
      ylabel: '沿分离方向的质心位移   /   m',
      xlabel: '时间  /  s',
    })
    h.draw(z.t, s, gold, time, { fade: 0 })
    h.draw(z.t, b, sea, time, { fade: 0 })
    h.guide(0.56)
    mono('0.56 s', h.X(0.56) + 15, h.y + 22, 24, grey)
    if (t >= 10.82) h.draw(z.t, m, white, time, { width: 2.4, dash: [6, 5], fade: 0 })
    for (let [j, data] of [s, b, m].entries()) {
      if (j === 2 && t < 10.82) continue
      let u = interpolate(data, a.pair)
      readout(
        1136,
        787 + 66 * j,
        673,
        ['盾牌    3.00 t', '机体与其余装备    61.75 t', '合在一起    64.75 t'][j],
        (Math.abs(u) < 0.0005 ? '0.000' : format(u, 3)) + ' m',
        [gold, sea, white][j],
      )
    }
  } else {
    const h = plot(x, 346, 557, 324, [0, 10.4], [0, 24], {
      xt: [0, 2, 4, 6, 8, 10],
      yt: [0, 8, 16, 24],
      ylabel: '整体质心到初始点的距离   /   m',
      xlabel: '时间  /  s',
    })
    let val = h.draw(
      z.t,
      body.map((v, j) => Math.hypot(...combined(v, plate[j]))),
      blue,
      time,
      { fade: 0 },
    )
    h.guide(5.24)
    h.guide(8.32)
    for (let [u, s] of [
      [5.24, '调姿'],
      [8.32, '加速'],
    ])
      txt(s, h.X(u), 379, 24, pale, 500, 'center')
    num(format(val) + ' m', 1807, 814, 56, blue, 'right')
    txt('计算整体动量时，须计入喷流冲量', 1810, 902, 31, pale, 500, 'right')
  }
  txt(release ? '已分离' : '预摆', 83, 179, 30, release ? gold : white, 600)
  header(c, '高达  /  先取刀后加速  /  ' + format(rate, 3).replace(/0+$/, '').replace(/\.$/, '') + '×')
}

export async function dash(c, t) {
  const close = t < 7.9,
    part = t >= 14.56
  const dt = t < 7.9 ? 0.535 * t : t < 10.45 ? 4.2265 + 0.57 * (t - 7.9) : 5.68 + 0.721 * (t - 10.45)
  const z = (await file('rx78.json')).latest
  const r = z.rush.powered,
    s = r.summary,
    pass = s.t60
  if (!part) {
    const time = Math.min(dt, pass)
    const fade = phase(t, 4.7, 7.32),
      pan = phase(t, 7.32, 11.9)
    const actor = await draw(rush('powered', time), {
      x: 0,
      y: 44,
      w: 1920,
      h: 929,
      axis: [-0.25, 0.94, 0.43],
      turn: lerp(-0.73, 0.4, fade) - 0.73 * pan,
      target: (a) =>
        V(a.origin)
          .add(V([-3.7 * fade * (1 - pan), 1.8 * (1 - pan), 1.3 + 2.2 * fade * (1 - pan)]))
          .toArray(),
      span: lerp(27.2, 14, fade) + 19 * pan,
      halo: blue,
      haze: 0.13,
      cx: lerp(888, 1136, pan),
      cy: 489 - 81 * fade + 62 * pan,
      behind(a, l) {
        rail(l, a, { height: -9.8, wide: 21, step: 5, long: 76, alpha: 0.85, labels: false })
        trail(l, a.z, time, a.z.tracks[0], sea, { width: 3 })
      },
    })
    let v = at(actor.a, 'along')
    if (time === pass) v = 60
    let label =
      time < s.release
        ? '预摆'
        : time < s.reach
          ? '甩盾'
          : time < s.grip
            ? '伸向刀柄'
            : time < s.withdrawn
              ? '抽出刀柄  ·  主推进启动'
              : time < pass
                ? '继续加速'
                : '穿过 60 m 平面'
    filled(
      0,
      841,
      1920,
      137,
      gradient(0, 841, 0, 978, [
        [0, color(black, 0)],
        [0.53, color(black, 0.78)],
        [1, color(black, 0)],
      ]),
    )
    tag(label, 84, 176, gold)
    mono(stamp(time), 87, 237, 38, white, 'left', 600)
    txt('沿航向位移', 1826, 175, 28, pale, 600, 'right')
    num(format(v, 1) + ' m', 1826, 250, 68, sea, 'right')
    scaleRuler(107, 914, 1707, 60, [{ value: v, c: sea }], { step: 1, main: 10, unit: 'm' })
    header(c, '高达  /  分段慢放  /  ' + format(close ? 0.535 : t < 10.45 ? 0.57 : 0.721, 3) + '×')
  } else {
    const play = clamp((t - 14.6) * 1.52, 0, 12.39)
    const q = plot(163, 351, 796, 478, [0, 13], [0, 65], {
      xt: [0, 2, 4, 6, 8, 10, 12],
      yt: [0, 15, 30, 45, 60],
      ylabel: '沿航向位移  /  m',
      xlabel: '时间  /  s',
    })
    const rows = z.drawCosts.rows.filter((a) => a.distance_m === 60)
    tag('同时出发，首次越过 60 米平面', 77, 170, white)
    line(q.l, q.Y(60), q.r, q.Y(60), white, 2, [6, 6])
    halfLine(1030, 147, 768)
    for (let [i, k] of ['powered', 'draw'].entries()) {
      const data = z.rush[k],
        a = rows.find((a) => a.name === k)
      const rate = i ? gold : sea,
        y = 156 + 392 * i
      const name = i ? '抽出后再加速' : '握柄时加速'
      key(177 + 346 * i, 242, name, rate)
      let n = data.t.findIndex((v) => v >= a.time_s)
      let dt = Math.min(play, a.time_s)
      q.draw([...data.t.slice(0, n), a.time_s], [...data.along.slice(0, n), 60], rate, dt, {
        dash: i ? [9, 5] : [],
      })
      await draw(rush(k, dt), {
        x: 1040,
        y: y + 55,
        w: 430,
        h: 311,
        span: 26.5,
        axis: [0.21, 1, 0.54],
        target: (a) => a.origin,
        halo: rate,
        haze: 0.07,
        behind(a, l) {
          rail(l, a, { height: -10, long: 42, wide: 24, alpha: 0.77, labels: false })
        },
      })
      tag(name, 1108, y + 13, rate)
      const done = dt >= a.time_s
      txt(
        done ? '过线  ' + format(a.speed_m_s, 1) + ' m/s' : '飞行中',
        1804,
        y + 64,
        26,
        done ? rate : pale,
        500,
        'right',
      )
      num(stamp(dt, 3), 1805, y + 131, 51, rate, 'right')
      txt('过线等效耗剂', 1804, y + 208, 25, pale, 500, 'right')
      num(format(a.fuel_kg * 0.11) + ' kg', 1805, y + 268, 47, white, 'right')
      if (done) {
        let x = q.X(a.time_s)
        line(x, q.Y(60), x, q.Y(0), color(rate, 0.8), 2, [6, 6])
        mono(stamp(dt, 3), x - 14, q.Y(53), 27, rate, 'right', 700)
      }
    }
    header(c, '重放 1.52×  /  等效比冲 2,000 s')
  }
}

const space = (which, time) => ({ mode: 'space', key: 'rx78', which, time })
function hoop(l, u, r, c, center = [0, 0], opacity = 0.4) {
  const p = (a, v) => l.project([u, center[0] + Math.cos(a) * v, center[1] + Math.sin(a) * v])
  let ring = ticks(81, (i) => p((tau * i) / 80, r))
  if (ring.some((z) => z[2] >= 1 || z[2] <= -1)) return
  path(ring, color(c, opacity), 2)
  for (let j = 0; j < 16; j++)
    path([p((tau * j) / 16, r), p((tau * j) / 16, r * (j % 4 === 0 ? 0.85 : 0.94))], color(c, opacity), 2)
}
export async function roll(c, t) {
  const backView = t >= 12.99,
    r = await file('measure/routes.json')
  const time = 8 + (backView ? clamp(2.1 * (t - 12.99), 0, 16) : clamp(1.25 * t, 0, 16))
  for (let [j, k] of ['axial', 'barrel'].entries()) {
    let x = 960 * j,
      hue = j ? gold : sea
    let report = r.reports[k][0],
      s = space(k, time)
    const { a } = await draw(s, {
      x: x + 15,
      y: 205,
      w: 930,
      h: 632,
      ortho: true,
      halo: hue,
      haze: 0.096,
      axis: backView ? [-1, 0, 0] : [-0.84, -0.55, 0.32],
      span: backView ? (j ? 91 : 45) : 40,
      target: (a) => (backView ? [a.origin[0], 0, 0] : a.origin),
      turn: backView ? 0 : -0.69 * (1 - phase(t, 0, 8)),
      behind(a, l) {
        let u = a.origin[0]
        let axis = (v) => l.project([v, 0, 0])
        if (!backView) {
          path([axis(u - 140), axis(u + 140)], color(white, 0.61), 2, [12, 9])
          for (let i = Math.ceil((u - 90) / 29); i * 29 < u + 90; i++) {
            hoop(l, i * 29, j ? 32 : 16, hue, [0, 0], clamp(1 - Math.abs(i * 29 - u) / 90) * 0.54)
          }
        } else {
          path([l.project([u, -42, 0]), l.project([u, 42, 0])], color(white, 0.45), 2, [6, 6])
          path([l.project([u, 0, -42]), l.project([u, 0, 42])], color(white, 0.45), 2, [6, 6])
          if (j) {
            hoop(l, u, 32, hue, [0, 0], 0.27)
            path([axis(u), l.project(a.origin)], color(gold, 0.85), 3)
          }
        }
        trail(l, a.z, time, a.z.com, hue, { start: 8, stop: 24, prior: backView ? 16 : 4, width: 5 })
      },
      after(a, l) {
        const [x, y] = l.project(a.origin)
        marker(x, y, hue, 6)
        if (!backView) return
        if (j) txt('半径 32 m', 112, 595, 29, gold, 600, 'left', 230, zh, 4)
        else txt('质心投影不动', 93, 596, 29, sea, 600, 'left', 260, zh, 4)
      },
    })
    txt(j ? '螺旋航迹' : '直线航迹', x + 76, 170, 35, hue, 700)
    mono('22.5 °/s', x + 866, 170, 32, white, 'right')
    if (!backView) {
      const norm = Math.hypot(...a.origin.slice(1))
      readout(x + 76, 901, 778, '质心到前进轴的距离', format(norm, 1) + ' m', hue)
    } else {
      readout(x + 78, 899, 315, '路程', format(report.leg_m, 1) + ' m', white)
      readout(x + 437, 899, 448, '等效耗剂', format(report.leg_propellant_kg) + ' kg', hue)
    }
  }
  halfLine(960, 137, 775)
  header(
    c,
    backView
      ? '沿前进方向看  /  两图独立缩放  /  中段整圈统计  /  2.1×'
      : '匀速滚转段  /  间隔 29 m 的固定参考环  /  1.25×',
  )
}

function crossing(x, y, w, h, time, z, change) {
  const [a] = z
  const X = (u) => x + (w * (u + 44)) / 592,
    Y = (v) => y + h * (0.5 - v / 65)
  const grid = plot(x, y, w, h, [-44, 548], [-32.5, 32.5], {
    xt: [0, 100, 200, 300, 400, 500],
    yt: [-20, 0, 20],
  })
  for (let [j, track] of z.entries()) {
    const q = readAt(track, 'com', time)
    save()
    clip(x - 3, y - 3, w + 6, h + 6)
    let c = j ? gold : sea
    let keys = track.t.map((u, i) => [u, i]).filter(([s]) => s >= 5.1 && s <= 33.3)
    let points = keys.map(([, i]) => grid.p(...track.com[i]))
    let idx = keys.filter(([s]) => s < time).length
    path(points, color(c, 0.38), 2, [5, 7])
    path([...points.slice(0, idx), grid.p(...q)], c, 4)
    back()
    marker(X(q[0]), Y(q[1]), c, 6)
  }
  const lead = change.filter((u) => time >= u - 1e-6).length
  for (let [i, t] of change.entries()) {
    let pos = X(readAt(a, 'com', t)[0])
    let active = i < lead
    const c = active ? white : muted
    line(pos, y + 3, pos, y + h, color(c, active ? 0.58 : 0.23), 1.7, [6, 4])
    mono(i + 1, pos, y - 16, 24, c, 'center', 700)
    let pulse = clamp(1 - Math.abs(time - t) / 0.63)
    if (pulse) line(pos, y, pos, y + h, color(sea, pulse), 4)
  }
  return lead
}
export async function weave(c, t) {
  const side = t >= 11.7,
    rate = side ? 2.32 : 2.5
  const time = clamp(5.1 + (side ? t - 11.7 : t) * rate, 5.1, 33.3)
  const names = ['scissors-a', 'scissors-b']
  const data = await Promise.all(names.map((k) => file('new/route-' + k + '.json')))
  const pos = data.map((r) => readAt(r, 'com', time)),
    mid = pos[0].map((u, j) => (u + pos[1][j]) * 0.5)
  const r = (await file('measure/routes.json')).reports.pair
  const heading = side ? [0, -1, 0] : [-0.88, -1, 0.31]
  const turn = side ? 0 : lerp(-0.17, 0.164, phase(t, 1.7, 11.7))
  const style = {
    x: 0,
    y: 111,
    w: 1920,
    h: 605,
    axis: heading,
    target: mid,
    turn,
    span: side ? 60 : 65,
    ortho: true,
    cx: 1021,
  }
  const order = side ? [1, 0] : [0, 1]
  for (let j of order) {
    let hue = j ? gold : sea
    await draw(space(names[j], time), {
      ...style,
      behind(a, l) {
        if (j === order[0]) {
          if (side) {
            for (let v of [-14, 14]) {
              const y = l.project([0, 0, v])[1]
              line(536, y, 1653, y, color(v > 0 ? sea : gold, 0.44), 1.8, [9, 6])
            }
          } else {
            rail(
              l,
              { origin: mid },
              { height: -19, wide: 59, step: 10, long: 188, tone: blue, labels: false },
            )
          }
        }
        trail(l, a.z, time, a.z.com, hue, { width: 4, prior: 6 })
      },
      after(a, l) {
        const [x, y] = l.project(a.origin)
        const dir = j ? 1 : -1
        const u = x + dir * 102,
          v = clamp(y + dir * 79, 27, 555)
        line(x + dir * 12, y + dir * 12, u, v, color(black, 0.7), 6)
        line(x + dir * 12, y + dir * 12, u, v, hue, 2.4)
        marker(x, y, hue, 5)
        mono(j ? 'B' : 'A', u + dir * 22, v, 31, hue, 'center', 700)
        if (j === order.at(-1) && side) {
          const h = l.project([0, 0, 14])[1],
            u = l.project([0, 0, -14])[1]
          line(1557, h, 1557, u, white, 2.5)
          line(1542, h, 1572, h, white, 3)
          line(1542, u, 1572, u, white, 3)
          num('28 m', 1592, (h + u) / 2, 48, white)
        }
      },
    })
  }
  filled(
    0,
    619,
    1920,
    103,
    gradient(0, 619, 0, 722, [
      [0, color(black, 0)],
      [0.62, color(black, 0.8)],
      [1, color(black, 0.15)],
    ]),
  )
  let count = crossing(153, 753, 930, 149, time, data, r.lead_changes_s)
  txt('固定俯视图   /   位置单位为米', 155, 681, 25, pale, 500)
  readout(1218, 761, 573, '交换领先位置', count + ' / 5', count === 5 ? sea : white)
  const delta = pos[0][0] - pos[1][0]
  readout(1218, 835, 573, '沿前进方向  A − B', format(delta, 1) + ' m', delta > 0 ? sea : gold)
  readout(
    1218,
    909,
    573,
    '质心间距',
    format(Math.hypot(...pos[0].map((v, i) => v - pos[1][i])), 1) + ' m',
    white,
  )
  mono(stamp(time), 81, 173, 34, pale, 'left', 600)
  key(82, 224, '机体 A', sea)
  key(82, 288, '机体 B', gold)
  header(c, side ? '侧面重放  /  2.32×' : '独立仿真，同步重放  /  2.5×')
}
