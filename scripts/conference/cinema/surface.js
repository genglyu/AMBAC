import { stamp } from './ink.js'
import {
  save,
  back,
  path,
  line,
  g,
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
  beam,
  marker,
  white,
  grey,
  gold,
  pale,
  sea,
  blue,
  fire,
  muted,
  black,
  format,
  zh,
  code,
  gradient,
  glow,
} from './ink.js'
import { at, readAt, draw, halfLine, reticle, interpolate, file, readout, trail, axes, T } from './view.js'
import { plot, bar, key } from './chart.js'
const ground = (which, time, key = 'rx78') => ({ mode: 'ground', key, which, time })
const courses = () => file('measure/course.json')
const events = () => file('measure/footfall.json')
export async function gravity(c, t) {
  const focus = t >= 10.61
  const time = focus ? clamp((t - 10.61) * 0.152, 0, 1.28) : clamp((t - 3.18) * 0.18, 0, 1.28)
  const cases = ['zero', 'moon', 'earth'],
    colors = [blue, sea, gold]
  let tracks = []
  for (let j = 0; j < 3; j++) {
    const x = j * 640,
      col = colors[j]
    const s = { key: 'rx78', which: 'observed-fall-' + cases[j], time }
    const { a } = await draw(s, {
      x: x + 12,
      y: 202,
      w: 616,
      h: focus ? 395 : 612,
      ortho: true,
      axis: [0.93, -0.65, 0.07],
      target: [0, 0, -5.3],
      span: 31.3,
      halo: col,
      haze: 0.09,
      behind(a, l, w) {
        const [, y] = l.project([0, 0, 0])
        line(54, y, w - 54, y, color(white, 0.69), 2, [6, 5])
        for (let j = 0; j <= 10; j += 2) {
          const [, u] = l.project([0, 0, -j])
          line(37, u, 58, u, color(pale, 0.84), 2)
        }
      },
      after(a, l) {
        const [u, v] = l.project(a.origin),
          [, r] = l.project([0, 0, 0])
        line(202, r, 202, v, col, 3)
        line(201, v, u - 9, v, col, 2.5)
        reticle(u, v, col, 10)
        if (!focus) mono('0 m', 33, r - 26, 22, pale)
      },
    })
    const drop = Math.abs(at(a, 'drop'))
    let title = ['零重力', '月面重力', '地球重力'][j]
    txt(title, x + 75, 166, 33, col, 600)
    mono(['0', '1.624', '9.807'][j] + ' m/s²', x + 561, 167, 26, pale, 'right')
    if (!focus) {
      readout(x + 80, 843, 475, '转过', format(at(a, 'angle')) + '°', white)
      readout(x + 80, 913, 475, '下落', format(drop, 3) + ' m', col)
    } else {
      txt(format(drop, 3) + ' m', x + 580, 578, 29, col, 600, 'right', 189, code, 4)
    }
    if (j) halfLine(x, 146, focus ? 457 : 751)
    tracks.push(a.z)
  }
  if (focus) {
    for (let [j, key] of ['angle', 'drop'].entries()) {
      const q = plot(165 + 930 * j, 694, 681, 177, [0, 1.28], [0, j ? 9 : 33], {
        xt: [0, 0.32, 0.64, 0.96, 1.28],
        yt: j ? [0, 4, 8] : [0, 15, 30],
        ylabel: j ? '质心下落  /  m' : '相对起点旋转角  /  °',
      })
      for (let [i, z] of tracks.entries()) {
        let n = z.t.findIndex((a) => a > 1.280001)
        q.draw(z.t.slice(0, n), z[key].slice(0, n), colors[i], time, {
          width: j ? 4 : 7 - 1.7 * i,
          dash: i === 1 ? [9, 5] : i === 2 ? [2, 5] : [],
          dot: j || i === 2,
        })
      }
      txt('时间  /  s', q.r, 937, 23, pale, 400, 'right')
      q.guide(time)
    }
    if (t >= 12.1) tag('三条曲线重合', 161, 764, white)
  }
  header(c, '无地面  /  ' + (focus ? '重放 0.152×' : '慢放 0.18×') + '  /  ' + stamp(time))
}

function shape(l, pts, fill, stroke = null, w = 1) {
  const path2 = pts.map((v) => l.project(v))
  path(path2, stroke, w, [], fill)
}
function tarmac(a, l, opts = {}) {
  const { width = 8, wall = true, labels = true, alpha = 1, moon = false } = opts
  const x = a.origin[0],
    p = l.project,
    min = moon ? -15 : Math.floor((x - 146) / 5) * 5,
    max = moon ? 15 : min + 290
  const col = moon ? grey : blue
  save(alpha)
  const floor = moon ? '#233543' : '#132e41'
  const far = moon ? 14 : 45
  shape(
    l,
    [
      [min, -far, 0],
      [max, -far, 0],
      [max, far, 0],
      [min, far, 0],
    ],
    floor,
  )
  const q = (u, v) => p([u, v, 0])
  for (let v = moon ? -12 : -36; v <= (moon ? 12 : 36); v += 4) {
    path(
      [q(min, v), q(max, v)],
      color(col, Math.abs(v) === width ? 0.68 : 0.25),
      Math.abs(v) === width ? 2.6 : 1.2,
    )
  }
  for (let u = min; u <= max; u += 5) {
    let main = !(u % 10)
    path([q(u, -far), q(u, far)], color(col, main ? 0.33 : 0.15), main ? 1.8 : 1.1)
    for (let sign of [-1, 1]) {
      let v = width * sign
      path([q(u, v), q(u + 2, v)], color(pale, main ? 0.87 : 0.43), 3.5)
      path([q(u, v), q(u, (width - 1) * sign)], color(pale, main ? 0.73 : 0.44), 2)
    }
    if (labels && main) {
      let [x, y] = q(u, -width - 2.7)
      mono(u + ' m', x, y, 21, pale, 'center', 500)
    }
  }
  if (!moon) {
    // Marks locate the ground projection, unaffected by the judging geometry.
    const [u, v] = q(a.origin[0], a.origin[1]),
      [k, w] = q(a.origin[0] + 5, a.origin[1])
    save(0.77)
    g.translate(u, v)
    const scale = Math.hypot(k - u, w - v)
    g.scale(scale, scale * 0.15)
    glow(0, 0, 1.5, '#010d16b0', '#010d1600')
    back()
  }
  if (wall && a.z.wall) {
    let [u, depth, h] = a.z.wall
    let low = u - depth * 0.5,
      high = u + depth * 0.5
    const left = l.cam.position.x < u ? low : high
    let edge = 8.1
    shape(
      l,
      [
        [left, -edge, 0],
        [left, edge, 0],
        [left, edge, h],
        [left, -edge, h],
      ],
      '#72483a',
      fire,
      1.6,
    )
    shape(
      l,
      [
        [low, -edge, h],
        [high, -edge, h],
        [high, edge, h],
        [low, edge, h],
      ],
      '#d99760',
      gold,
      1.8,
    )
    shape(
      l,
      [
        [low, -edge, 0],
        [high, -edge, 0],
        [high, -edge, h],
        [low, -edge, h],
      ],
      '#ab5e3c',
      gold,
      1.8,
    )
    for (let v = -7; v < 7; v += 2)
      path([p([left, v, 0.1]), p([left, v + 0.99, h - 0.1])], color(gold, 0.45), 3.6)
  }
  back()
}
function loadArrow(a, l, amp = 4) {
  const forces = at(a, 'loads')
  const feet = a.z.soles
  for (let j = 0; j < 2; j++) {
    let f = forces[j]
    if (f < 0.05) continue
    const [u, v] = l.project(interpolate([feet[a.pair[0]][j], feet[a.pair[1]][j]], [0, 1, a.pair[2]]))
    beam(u, v, u, v - amp * f, [sea, gold][j], 6, 16)
  }
}
export async function jump(c, t) {
  const stop = 6.31825,
    lift = 3.80125
  const dt = t < 6.18 ? 0.64 * t : t < 13.6 ? 3.9552 + (t - 6.18) * 0.317 : 6.30734 + (t - 13.6) * 0.72
  const time = clamp(dt, 0, 11.73)
  const air = time >= lift && time < stop
  const { a } = await draw(ground('lunar', time), {
    x: 0,
    y: 110,
    w: 938,
    h: 790,
    cx: 506,
    axis: [1, -0.62, 0.19],
    turn: lerp(-0.45, 0.48, phase(t, 2.4, 16.4)),
    target: [0, 0, 9.3],
    span: 22.4,
    ortho: true,
    halo: blue,
    haze: 0.15,
    behind(a, l) {
      tarmac(a, l, { labels: false, moon: true })
    },
    after(a, l) {
      const [x, y] = l.project(a.origin)
      reticle(x, y, white, 12)
      loadArrow(a, l, 45)
      axes(l, a, 785, 153, 50)
    },
  })
  const z = a.z
  tag(
    time < 3.16
      ? '屈膝蓄力'
      : time < lift
        ? '蹬地'
        : air
          ? '腾空转身'
          : time < 8.63
            ? '吸收冲击'
            : '恢复支撑',
    81,
    166,
    air ? sea : gold,
  )
  mono(stamp(time, 3), 85, 223, 32, pale)
  readout(
    87,
    920,
    723,
    '足底合力的竖直分量',
    format(at(a, 'loads').reduce((n, v) => n + v, 0)) + ' 倍当地体重',
    white,
  )
  const range = [
      [-5, 16],
      [0, 5.2],
    ],
    labels = ['偏航角  /  °', '总竖向反力  /  当地体重']
  for (let i = 0; i < 2; i++) {
    const q = plot(1077, 272 + 369 * i, 680, 196, [0, 11.74], range[i], {
      xt: [0, 2, 4, 6, 8, 10],
      yt: i ? [0, 2, 4] : [-5, 0, 5, 10, 15],
      ylabel: labels[i],
    })
    filled(q.X(lift), q.y, q.X(stop) - q.X(lift), q.h, color(sea, 0.1))
    for (let x of [lift, stop]) q.guide(x, sea)
    const v = q.draw(z.t, i ? z.loads.map((p) => p[0] + p[1]) : z.yaw, i ? gold : sea, time)
    q.guide(time)
    mono(format(v) + (i ? '' : '°'), 1762, 234 + 369 * i, 33, i ? gold : sea, 'right', 700)
  }
  txt('时间  /  s', 1764, 915, 25, pale, 500, 'right')
  key(1090, 914, '双脚离地  2.517 s', sea, 26)
  header(c, '高达  /  月面重力  /  喷口关闭  /  ' + (t < 6.18 ? '0.64' : t < 13.6 ? '0.317' : '0.72') + '×')
}

function runwayTime(t) {
  return t < 7.87 ? 5.61 + t : Math.min(13.48, t - 7.87)
}
function jumpMark(a, l, z) {
  let [u, , h] = z.wall
  let [x, y] = l.project([u, 0, 0])
  let [, v] = l.project([u, 0, h])
  if (x < 115 || x > 1680) return
  const side = x < 960 ? -1 : 1
  let left = x + side * 58
  line(left, v, left, y, white, 2.5)
  line(left - 10, y, left + 10, y, white, 2.5)
  line(left - 10, v, left + 10, v, white, 2.5)
  txt('3 m', left + side * 19, (y + v) / 2, 27, gold, 600, side === 1 ? 'left' : 'right', 110, zh, 4)
}
export async function run(c, t) {
  const time = runwayTime(t)
  const early = t < 7.87,
    issue = t >= 18.79
  const scores = (await courses()).trials['rx78-rifle-on']
  let running = time >= 9.4
  const { a } = await draw(ground('rifle', time), {
    x: 0,
    y: 83,
    h: 930,
    w: 1920,
    axis: early ? [0.98, -0.12, 0.11] : [0.19, -1, 0.058],
    target: (a) => [a.origin[0] + (early ? 1.32 : 3), 0, early ? a.origin[2] + 1.5 : 11.12],
    span: early ? lerp(22, 24, phase(t, 0.26, 3.7)) : 28.0,
    ortho: true,
    turn: early
      ? -1.05 * phase(t, 1.45, 7.87)
      : -0.225 * phase(time, 0.25, 3.56) + 0.4 * phase(time, 6, 10.4),
    cx: early ? 961 : lerp(946, 712, phase(t, 18.27, 19.26)),
    cy: early ? 396 : 380,
    halo: blue,
    haze: 0.14,
    behind(a, l) {
      tarmac(a, l, { labels: false, wall: !early })
      if (early) {
        let fade = 1 - phase(t, 3, 6.4)
        filled(
          0,
          0,
          1920,
          562,
          gradient(0, 0, 0, 562, [
            [0, color(black, 0.98 * fade)],
            [0.37, color(black, 0.89 * fade)],
            [1, color(black, 0)],
          ]),
        )
      }
      if (!early && !issue) trail(l, a.z, time, a.z.com, sea, { prior: 2.45, width: 3.7 })
    },
    after(a, l) {
      if (!early && time >= 1.4 && time <= 7.4) jumpMark(a, l, a.z)
    },
  })
  const label = early
    ? '落地后  /  加速段'
    : time < scores.lift_s
      ? '跑入'
      : time < scores.land_s
        ? '越障腾空'
        : time < 6.14
          ? '右脚接地'
          : running
            ? '快跑'
            : time >= 7.92
              ? '加速'
              : '继续跑步'
  tag(label, 82, 165, time >= scores.lift_s && time < scores.land_s ? gold : sea)
  mono(stamp(time), 85, 227, 35, pale)
  if (early || !issue) {
    txt('质心前进速度', 1814, 165, 29, pale, 500, 'right')
    num(format(a.velocity[0], 1) + ' m/s', 1815, 237, 61, white, 'right')
  } else {
    save(phase(t, 18.79, 19.4))
    let x = 1285
    filled(
      1154,
      125,
      766,
      672,
      gradient(1154, 0, 1875, 0, [
        [0, color(black, 0)],
        [0.18, color(black, 0.89)],
        [1, color(black, 0.9)],
      ]),
    )
    tag('膝关节  /  额定力矩', x, 188, gold)
    for (let [j, k] of ['自由转姿与月面组', '地球跑跳组'].entries()) {
      let pitch = j ? 48 : 0.83
      let y = 316 + j * 177
      txt(k, x, y, 27, pale, 500)
      num(pitch + ' MN·m', 1816, y + 60, 49, j ? gold : white, 'right')
      filled(x, y + 104, 528, 13, color(muted, 0.34))
      filled(x, y + 104, (528 * pitch) / 48, 13, j ? gold : pale)
    }
    txt('本组为假定的高出力驱动', x, 711, 30, white, 600)
    back()
  }
  if (!early) {
    filled(
      0,
      843,
      1920,
      128,
      gradient(0, 843, 0, 969, [
        [0, color(black, 0)],
        [0.4, color(black, 0.92)],
        [1, color(black, 0.65)],
      ]),
    )
    const left = 164,
      w = 1595
    const pos = (v) => left + (w * v) / 13.48
    const x = pos(time)
    line(left, 911, pos(13.48), 911, muted, 3)
    line(pos(scores.lift_s), 911, pos(scores.land_s), 911, gold, 7)
    for (let [v, s] of [
      [0, '跑四步'],
      [scores.lift_s, '离地'],
      [scores.land_s, '落地'],
      [7.92, '过渡加速'],
      [9.4, '快跑六步'],
      [13.48, '13.48 s'],
    ]) {
      line(pos(v), 901, pos(v), 921, pale, 2)
      txt(s, pos(v), 944, 25, pale, 500, 'center')
    }
    marker(x, 911, sea, 8)
  }
  header(
    c,
    '地球重力  /  64.5 t  /  喷口关闭  /  ' +
      (time >= 13.48 ? '末帧定格' : early ? '原速预览' : '全程原速'),
  )
}

function windowSeries(z, start, stop) {
  const begin = Math.max(z.t.findIndex((t) => t >= start) - 1, 0)
  let end = z.t.findIndex((t) => t > stop)
  if (end < 0) end = z.t.length - 1
  const sub = (a) => a.slice(begin, end + 1)
  return { t: sub(z.t), sub }
}
export async function balance(c, t) {
  const z = (await events()).detail
  const full = t < 7.32,
    detail = t >= 15.64
  const time = full
    ? Math.min(13.48, t * 1.94)
    : detail
      ? clamp(5.994 + (t - 15.64) * 0.023, 5.994, 6.2)
      : 3.16 + (t - 7.32) * 0.34
  if (!detail) {
    await draw(ground('launcher-follow', time, 'zaku'), {
      x: 25,
      y: 139,
      w: 1000,
      h: 748,
      span: 27.56,
      ortho: true,
      axis: [0.255, -1, 0.098],
      target: (a) => [a.origin[0] + 1.7, 0, 11.25],
      halo: blue,
      haze: 0.123,
      behind(a, l) {
        tarmac(a, l, { labels: false })
      },
      after(a, l) {
        loadArrow(a, l, 20)
      },
    })
    const row = z.follow,
      value = readAt(row, 'pressure_BW', time)
    tag('扎古  /  肩扛装备', 86, 171, white)
    mono(stamp(time, 3), 851, 170, 28, pale, 'right')
    for (let j of [0, 1]) {
      const x = 82 + j * 472,
        hue = j ? gold : sea
      txt(['左脚', '右脚'][j], x, 921, 28, pale, 500)
      const n = Math.max(0, value[j])
      filled(x + 92, 911, 248, 17, color(hue, 0.21))
      filled(x + 92, 911, 248 * clamp(n / 8.55), 17, hue)
      mono(format(n, 1), x + 426, 917, 32, hue, 'right')
    }
    const lo = full ? 0 : 3.1,
      hi = full ? 13.48 : 6.3
    const { t: ts, sub } = windowSeries(row, lo, hi)
    tag('足底传感器  /  竖向力除以体重', 1074, 169, white)
    const height = full ? 364 : 260
    const q = plot(1139, 321, 651, height, [lo, hi], [0, 8.55], {
      xt: full ? [0, 2, 4, 6, 8, 10, 12] : [3.5, 4, 4.5, 5, 5.5, 6],
      yt: [0, 2, 4, 6, 8],
      xlabel: '时间  /  s',
    })
    key(1151, 248, '左脚', sea)
    key(1394, 248, '右脚', gold)
    for (let j of [0, 1])
      q.draw(
        ts,
        sub(row.pressure_BW).map((v) => Math.max(0, v[j])),
        j ? gold : sea,
        time,
        { dot: false, width: 3 },
      )
    q.guide(time)
    if (full) {
      txt('跑四步  ·  越障  ·  跑两步  ·  加速  ·  快跑六步', 1110, 856, 30, white, 500)
    } else {
      q.guide(4.18, fire)
      txt('侧推', q.X(4.18), q.y - 22, 24, fire, 600, 'center')
      let m = readAt(row, 'com_error_mm', time)
      readout(1119, 744, 649, '质心估计误差', format(m, 2) + ' mm', white)
      txt('机体姿态  +  关节反馈  +  足底载荷', 1120, 848, 31, pale, 500)
      txt('根据连续读数确认承重与离地', 1120, 915, 32, sea, 600)
    }
    header(c, '织翎  /  传感器闭环  /  ' + (full ? '1.94×' : '0.34×'))
  } else {
    for (let j = 0; j < 2; j++) {
      const x = 960 * j,
        k = j ? 'follow' : 'sensed',
        row = z[k],
        hue = j ? sea : gold
      tag(j ? '额外修正摆动脚高度' : '原平衡反馈', x + 75, 163, hue)
      mono(stamp(time, 3), x + 877, 163, 32, white, 'right')
      await draw(ground('launcher-' + k, time, 'zaku'), {
        x: x + 18,
        y: 194,
        w: 929,
        h: 307,
        span: 6.53,
        axis: [-0.16, 0.996, 0.11],
        ortho: true,
        target: (a) => [atFoot(a, 0)[0], 0, 2.35],
        behind(a, l) {
          tarmac(a, l, { labels: false, wall: false })
        },
        after(a, l) {
          const [u, v] = l.project(atFoot(a, 0))
          line(u + 10, v - 3, u + 142, v - 85, hue, 2.5)
          txt('左脚', u + 158, v - 86, 28, hue, 600, 'left', 123, zh, 5)
        },
      })
      const { sub, t: ts } = windowSeries(row, 5.995, 6.2)
      const q = plot(x + 171, 594, 664, 151, [5.995, 6.2], [-5, 179], {
        xt: [6, 6.05, 6.1, 6.15, 6.2],
        yt: [0, 80, 160],
        ylabel: '最低足底点离地高度  /  mm',
      })
      filled(q.l, q.y, q.X(6.175) - q.l, q.h, color(gold, 0.083))
      q.guide(6.175, gold)
      let h = q.draw(ts, sub(row.height_mm), hue, time, { width: 4 })
      q.guide(time)
      mono(format(h, 1) + ' mm', x + 840, 555, 30, hue, 'right', 600)
      txt('时间  /  s', q.r, 805, 23, pale, 500, 'right')
      readout(
        x + 85,
        873,
        772,
        '左脚提前接触冲量 ÷ 体重',
        format(readAt(row, 'early_impulse', time) * 1000, 2) + ' ms',
        hue,
      )
      txt('浅色区为统计窗  ·  地面允许接触压缩', x + 85, 936, 24, grey, 500)
    }
    halfLine(960, 145, 774)
    header(c, '下一步左脚  /  0.023×  /  高度由仿真评分给出')
  }
}
const atFoot = (a, j) => interpolate([a.z.soles[a.pair[0]][j], a.z.soles[a.pair[1]][j]], [0, 1, a.pair[2]])

export async function aim(c, t) {
  const tracks = (await courses()).trials
  const overview = t > 13.35
  const offset = clamp(t * 0.029 - 0.1, -0.1, 0.28)
  for (let j = 0; j < 2; j++) {
    const hue = j ? sea : gold,
      k = j ? 'on' : 'off',
      which = j ? 'rifle' : 'rifle-off'
    const z = tracks['rx78-rifle-' + k],
      dt = overview ? Math.min(13.48, (t - 13.35) * 1.36) : z.land_s + offset
    let y = 128 + 409 * j
    const s = ground(which, dt)
    await draw(s, {
      x: 30,
      y: y + 36,
      w: 963,
      h: 355,
      axis: [0.123, -1, 0.057],
      ortho: true,
      span: overview ? 20.8 : 9.55,
      target: (a) => [
        a.origin[0] + (overview ? 1.5 : 1.98),
        a.origin[1],
        a.origin[2] + (overview ? 1.43 : 4.5),
      ],
      halo: hue,
      haze: 0.067,
      behind(a, l) {
        if (overview) tarmac(a, l, { labels: false })
      },
    })
    txt(j ? '全身平衡  +  指向反馈' : '全身平衡', 83, y + 19, 32, hue, 600)
    const n = overview ? dt : offset
    mono(
      overview ? format(n) + ' s' : (n >= 0 ? '+' : '') + format(1000 * n, 0) + ' ms',
      916,
      y + 22,
      30,
      pale,
      'right',
    )
    const l = 1155,
      w = 624
    const p = plot(l, y + 112, w, 196, overview ? [0, 13.48] : [-100, 280], [0, 4.65], {
      xt: overview ? [0, 2, 4, 6, 8, 10, 12] : [-100, 0, 100, 200],
      yt: [0, 1, 2, 3, 4],
      ylabel: '装备指向偏角  /  °',
      xlabel: overview ? '全程时间  /  s' : '相对接地  /  ms',
    })
    const { sub, t: times } = windowSeries(
      z,
      overview ? 0 : z.land_s - 0.1,
      overview ? 13.48 : z.land_s + 0.28,
    )
    const xx = overview ? times : times.map((u) => (u - z.land_s) * 1000)
    const guide = overview ? dt : offset * 1000
    const v = p.draw(xx, sub(z.deviation), hue, guide, { width: 3.9, fade: overview ? 0.48 : 0.26 })
    p.guide(guide)
    if (!overview) {
      mono(format(v, 3) + '°', p.r, y + 75, 32, hue, 'right', 600)
      p.guide(0, gold)
      txt('触地', p.X(0) + 13, p.y + (j ? 20 : 63), 22, gold, 500)
    } else {
      const u = p.X(z.peak_s),
        v = p.Y(z.peak_deg)
      marker(u, v, hue, 7)
      txt('峰值 ' + format(z.peak_deg) + '°', p.r, y + 68, 40, hue, 700, 'right')
      mono(format(z.peak_s, 3) + ' s', u + 14, j ? v - 31 : v + 4, 23, white, 'left', 500)
    }
  }
  line(83, 525, 1820, 525, color(grey, 0.3), 1.5)
  header(c, overview ? '高达  /  全程峰值  /  1.36×' : '高达  /  以各自实际落地时刻对齐  /  0.029×')
}

function handCallout(a, l) {
  const v = new T.Vector3().setFromMatrixPosition(a.frames.get('fore_r'))
  v.applyQuaternion(a.hull.quaternion).add(a.hull.position)
  let [x, y] = l.project(v)
  reticle(x, y, gold, 14)
  const u = x - 81,
    w = y - 73
  line(x - 14, y - 11, u, w, black, 5)
  line(x - 14, y - 11, u, w, gold, 2)
  txt('右肘', u - 14, w, 26, gold, 600, 'right', 90, zh, 4)
}
export async function gear(c, t) {
  const tracks = (await courses()).trials
  const close = t >= 2.65 && t < 8.23
  const dt = close
    ? clamp(5.09 + (t - 2.65) * 0.142, 5.09, 5.89)
    : t < 2.65
      ? 2.445 + t
      : Math.min(13.48, (t - 8.23) * 1.12)
  for (let [j, k] of ['rifle', 'launcher'].entries()) {
    const z = tracks['zaku-' + k + '-on'],
      item = z.equipment,
      col = j ? sea : blue
    const x = 960 * j
    const { a } = await draw(ground(k, dt, 'zaku'), {
      x: x + 18,
      y: 217,
      w: 929,
      h: t < 2.65 ? 650 : 372,
      axis: [0.158, -1, 0.156],
      ortho: true,
      span: close ? 11.4 : t < 2.65 ? 28.4 : 24.9,
      target: (a) => [
        a.origin[0] + (close ? 1.28 : t < 2.65 ? 2.6 : 1.55),
        a.origin[1],
        a.origin[2] + (close ? 4.29 : 0.55),
      ],
      halo: col,
      haze: 0.09,
      behind(a, l) {
        if (!close) tarmac(a, l, { labels: false })
      },
      after(a, l) {
        if (close) handCallout(a, l)
      },
    })
    txt(j ? '肩扛装备' : '机枪', x + 86, 164, 35, col, 600)
    mono(format(a.z.mount.mass_kg / 1000, 1) + ' t', x + 862, 166, 34, pale, 'right', 600)
    const entries = [
      [2.64, '右肘活动范围', item.right_elbow_rom_deg, 15, '°'],
      [7.62, '右臂正功', item.right_arm_positive_MJ, 1.6, ' MJ'],
      [11.18, '右肩俯仰峰值力矩', item.peak_right_shoulder_pitch_MNm, 2.5, ' MN·m'],
    ]
    for (let [i, [start, label, v, m, unit]] of entries.entries()) {
      const y = 667 + 114 * i
      save(phase(t, start, start + 0.58))
      bar(x + 85, y, 766, 16, v, m, i === 2 && j ? gold : col, label, format(v, i === 0 ? 2 : 3) + unit)
      back()
    }
  }
  halfLine(960, 140, 782)
  header(
    c,
    '扎古  /  全程统计  /  ' +
      format(dt) +
      ' s   ' +
      (close ? '局部慢放 0.142×' : t < 2.65 ? '原速' : '重放 1.12×'),
  )
}
