import { stamp } from './ink.js'
import {
  save,
  back,
  clip,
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
  mult,
} from './ink.js'
import {
  at,
  readAt,
  draw,
  halfLine,
  interpolate,
  sampleAt,
  file,
  rigs,
  fitted,
  readout,
  backdrop,
} from './view.js'
import { plot, key } from './chart.js'

const five = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
const viewFor = (k) => (k === 'ball' ? [0.84, -1, 0.28] : [1, -0.65, 0.23])
export async function fleet(c, t) {
  const begin = t < 2.55,
    body = t >= 13.25
  const list = begin || body ? five : t < 7.8 ? five.slice(0, 2) : five.slice(2)
  const width = 1800 / list.length
  const portion = begin
    ? 0
    : body
      ? clamp((t - 13.25) / 9.9)
      : list.length === 2
        ? clamp((t - 2.55) / 5.18)
        : clamp((t - 7.8) / 5.39)
  const wipe = phase(t, 14.65, 19.2) * 2000
  for (let [i, k] of list.entries()) {
    const z = (await file('new/' + k + '.json')).rated
    const T = z.summary.time
    const x = 60 + i * width,
      mid = x + width / 2
    const w = Math.round(width),
      h = list.length === 5 ? 500 : 618
    let opt = {
      x,
      y: list.length === 5 ? 237 : 200,
      w,
      h,
      axis: viewFor(k),
      ortho: true,
      halo: blue,
      haze: 0.086,
    }
    if (i > 0) halfLine(x, 218, 586)
    let request = { key: k, time: T * portion }
    const motion = begin
      ? {
          target: rigs[k].at,
          span: rigs[k].size * (k === 'ball' ? 1.38 : 1.18),
          turn: lerp(0.2, -0.11, phase(t, 0, 2.7)),
        }
      : null
    const { a } = begin
      ? await draw(request, { ...opt, ...motion })
      : await fitted(request, opt, T, 11, 0.87)
    if (body && wipe >= x) {
      save()
      clip(x, opt.y, Math.min(w, wipe - x), h)
      // Redraw the study background before switching to the registered rigid bodies.
      backdrop(x, opt.y, w, h)
      await fitted({ ...request, mechanics: true }, opt, T, 11, 0.87)
      back()
    }
    txt(rigs[k].name, mid, 173, list.length === 5 ? 34 : 40, white, 700, 'center', width - 18)
    if (list.length === 5) {
      mono(rigs[k].model, mid, 225, 24, sea, 'center')
      const mass = Math.round(a.p.mass / 100) / 10
      num(mass + ' t', mid, 784, 42, white, 'center', 600)
      txt(a.p.joints.length + ' 个关节轴', mid, 836, 28, pale, 400, 'center')
    } else {
      txt(
        a.p.joints.length === 20
          ? '肩 · 肘 · 髋 · 膝 · 踝'
          : k === 'oggo'
            ? '双侧转鼓与机械臂'
            : '双侧机械臂',
        mid,
        853,
        31,
        pale,
        500,
        'center',
      )
    }
  }
  if (body && wipe > 60 && wipe < 1860) line(wipe, 237, wipe, 738, sea, 3)
  if (!begin) band(333, 919, 1228, portion, 1, sea)
  txt(
    begin ? '五台机体   /   同一任务' : body ? '外观  →  刚体' : '动作进度',
    80,
    914,
    27,
    body ? sea : grey,
    500,
  )
  if (!begin) mono(format(portion * 100, 0) + '%', 1840, 917, 31, sea, 'right')
  header(c, begin ? '仿真模型    /    分别缩放' : '各自转身时间归一化    /    分别缩放')
}

export async function planning(c, t) {
  const d = await file('measure/curve.json')
  const altered = 15 * (phase(t, 7.3, 9.7) - phase(t, 12.1, 13.8))
  const real = t >= 14
  const time = real ? Math.min(3.96, (t - 14) * 0.5) : clamp(t * 0.6, 0, 3.96)
  const { a } = await fitted(
    { key: 'ball', which: 'rated', time },
    { x: 48, y: 143, w: 865, h: 645, axis: viewFor('ball'), halo: blue },
    3.96,
    12,
    0.9,
  )
  const s = interpolate(d.timing.rated.phase, a.pair)
  tag('铁球  /  已验证动作', 77, 164, sea)
  mono(!real && t > 6.6 ? '末帧定格' : real ? '0.5×' : '0.6×', 857, 167, 26, pale, 'right')
  halfLine(927, 157, 754)
  const q = plot(1090, 312, 692, 405, [0, 1], [-30, 85], {
    xt: [0, 0.25, 0.5, 0.75, 1],
    yt: [-20, 0, 20, 40, 60, 80],
    ylabel: '左肩俯仰增量  /  °',
    xlabel: '路径相位  s',
  })
  key(1020, 178, '控制多边形', grey)
  key(1350, 178, '关节路径', blue)
  const xs = d.sites,
    ys = d.control.map((v, i) => v + (i === d.index ? altered : 0))
  const points = xs.map((v, i) => q.p(v, ys[i]))
  path(points, grey, 2.4, [6, 6])
  if (altered > 0)
    path(
      d.phase.map((u, i) => q.p(u, d.value[i])),
      color(blue, 0.71),
      3,
      [5, 7],
    )
  const active = d.value.map((v, i) => v + d.basis[i] * altered)
  path(
    d.phase.map((u, i) => q.p(u, active[i])),
    blue,
    5,
  )
  points.forEach(([x, y], i) => {
    const special = i === d.index && t > 7 && t < 14
    circ(x, y, special ? 11 : 6, black)
    circ(x, y, special ? 10 : 6, special ? gold : pale, special ? 4 : 2.2)
  })
  if (t >= 7 && t < 14) {
    const [x, y] = points[d.index]
    line(x, y - 18, x, y - 85, gold, 2)
    txt('控制点  +' + format(altered, 1) + '°', x, y - 114, 29, gold, 700, 'center')
    txt('扰动示意  /  三维画面保留原解', 1432, 865, 30, gold, 500, 'center')
  } else {
    const [x, y] = q.p(s, readAt({ t: d.phase, value: d.value }, 'value', s))
    line(x, y, x, q.b, color(white, 0.6), 2, [5, 6])
    marker(x, y, blue, 7)
    num('s = ' + format(s, 3), 1427, 868, 39, blue, 'center')
  }
  txt('离目标', 93, 852, 30, pale, 500)
  num(format(at(a, 'error'), 2) + '°', 846, 853, 61, white, 'right', 650)
  band(95, 921, 748, time, 3.96, sea)
  header(c, '六个关节  /  五次 B 样条')
}

export async function clock(c, t) {
  const d = await file('measure/curve.json')
  const scales = t < 7.1 ? 1 : 0.4
  const time = t < 7.1 ? clamp(t - 0.27, 0, 6.84) : clamp((t - 7.1) * scales, 0, 6.84)
  for (const [i, which] of ['uniform', 'rated'].entries()) {
    const y = 139 + 404 * i,
      col = i ? sea : blue,
      T = i ? 3.96 : 6.84
    const elapsed = Math.min(time, T)
    const { a } = await fitted(
      { key: 'ball', which, time: elapsed },
      { x: 41, y, w: 523, h: 380, axis: viewFor('ball'), halo: col },
      T,
      11,
      0.93,
    )
    const clock = d.timing[which]
    const u = interpolate(clock.phase, a.pair)
    const speed = interpolate(clock.joint_speed, a.pair)
    const load = at(a, 'load')
    const x = 603
    tag(i ? '变相速' : '等相速', x, y + 33, col)
    mono(stamp(elapsed), x + 439, y + 35, 36, col, 'right', 700)
    txt('沿路径的进度', x, y + 132, 26, pale)
    num(format(100 * u, 0) + '%', x + 439, y + 132, 35, white, 'right')
    band(x, y + 179, 439, u, 1, col)
    txt('离目标', x, y + 255, 26, pale)
    mono(format(at(a, 'error')) + '°', x + 439, y + 257, 32, white, 'right')
    const statement =
      time >= T ? '动作结束  /  定格' : '相位速度   ' + format(interpolate(clock.rate, a.pair), 3) + ' s⁻¹'
    txt(statement, x, y + 342, 26, time >= T ? col : grey, 500)
    let chart = plot(1229, y + 118, 557, 181, [0, 1], [0, 100], {
      xt: [0, 0.25, 0.5, 0.75, 1],
      yt: [
        [0, '0'],
        [50, '50'],
        [100, '100%'],
      ],
    })
    const stop = a.z.t.findIndex((v) => v >= T - 1e-6) + 1
    const phase = clock.phase.slice(0, stop)
    chart.guide(u)
    line(chart.l, chart.y, chart.r, chart.y, color(fire, 0.77), 2, [7, 5])
    chart.draw(
      phase,
      a.z.load.slice(0, stop).map((v) => 100 * v),
      col,
      u,
    )
    chart.draw(
      phase,
      clock.joint_speed.slice(0, stop).map((v) => 100 * v),
      gold,
      u,
      { width: 3.5, dash: [9, 6] },
    )
    key(1193, y + 34, '力矩', col)
    mono(format(load * 100, 1) + '%', 1457, y + 36, 29, col, 'right', 700)
    key(1524, y + 34, '速率', gold)
    mono(format(speed * 100, 1) + '%', 1786, y + 36, 29, gold, 'right', 700)
    txt('路径相位  s', 1786, y + 365, 23, grey, 400, 'right')
  }
  line(72, 533, 1843, 533, color(muted, 0.44), 1.5)
  header(c, '各取占额定值最高的一轴    /    ' + (time >= 6.84 ? '定格' : mult(scales)))
}

export async function coast(c, t) {
  const d = (await file('measure/coast.json')).trials.slice(-2)
  const replay = t >= 17.38
  const drift = clamp(replay ? (t - 17.38) * 0.4 : t - 11.65, 0, 2)
  const stop = 6.65
  const chart = plot(1150, 302, 607, 399, [0, 2], [-8, 0.45], {
    xt: [0, 0.5, 1, 1.5, 2],
    yt: [
      [-8, '10⁻⁸'],
      [-6, '10⁻⁶'],
      [-4, '10⁻⁴'],
      [-3, '10⁻³'],
      [-2, '10⁻²'],
      [0, '1'],
    ],
    ylabel: '离目标角差   /   °   对数刻度',
    xlabel: '撤力后的时间  /  s',
  })
  line(chart.l, chart.Y(-3), chart.r, chart.Y(-3), gold, 2, [7, 7])
  txt('验收上限', chart.r - 14, chart.Y(-3) - 28, 24, gold, 500, 'right')
  tag('无驱动滑行', 1040, 180, white)
  mono(
    t < stop ? '尚未撤力' : drift === 0 ? '撤力时刻' : '+' + stamp(drift),
    1760,
    183,
    36,
    white,
    'right',
    700,
  )
  if (t >= stop) chart.guide(drift)
  for (let [i, q] of d.entries()) {
    const col = i ? fire : sea
    const curr = t < stop ? clamp((t - 0.25) * 0.1, 0, q.cut_s) : q.cut_s + drift
    const title = i ? '提前 2.5 ms 撤力' : '按计划撤力'
    const y = 133 + i * 408
    const { a } = await draw(
      { key: 'rx78', which: i ? 'early' : 'on-time', time: curr },
      { x: 38, y, w: 397, h: 398, span: 24.6, axis: [0.77, -1, 0.22], ortho: true, halo: col },
    )
    tag(title, 478, y + 61, col)
    mono(stamp(curr, 4), 478, y + 128, 39, white, 'left', 600)
    const [err, rate] =
      t < stop ? [at(a, 'error'), at(a, 'spin')] : interpolate(q.track, sampleAt(drift, q.at_s))
    const measure = (v) => (v < 1e-5 ? '<0.00001' : format(v, v < 0.01 ? 6 : 4))
    readout(480, y + 218, 448, '角差', measure(err) + '°', t < stop ? white : err <= 0.001 ? sea : fire)
    readout(
      480,
      y + 283,
      448,
      '角速率',
      measure(rate) + '°/s',
      t < stop ? white : rate <= 0.001 ? sea : fire,
    )
    txt(
      t < stop ? '驱动中' : rate > 0.001 ? '角速率超限' : drift >= 2 ? '停稳复核通过' : '复核中',
      479,
      y + 350,
      26,
      t < stop ? grey : col,
      500,
    )
    if (!i) line(84, 537, 926, 537, color(muted, 0.37), 1.4)
    if (t >= stop) {
      chart.draw(
        q.at_s,
        q.track.map((v) => Math.log10(v[0])),
        col,
        drift,
        { width: 5, fade: 0.075 },
      )
    }
    key(1077, 860 + i * 66, title, col, 26)
    if (drift >= 2) {
      mono(i ? '1.074°' : '0.00000263°', 1787, 862 + i * 66, 31, col, 'right', 700)
    }
  }
  halfLine(995, 124, 808)
  header(
    c,
    t < stop
      ? '转姿慢放   /   0.1×'
      : t < 11.65
        ? '撤力瞬间   /   定格'
        : drift >= 2
          ? '滑行结束   /   定格'
          : replay
            ? '滑行回放   /   0.4×'
            : '滑行   /   原速',
  )
}
