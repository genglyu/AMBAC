import { stamp } from './ink.js'
import {
  save,
  back,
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
  degrees,
} from './ink.js'
import { at, draw, halfLine, interpolate, file, rigs, fitted, readout, scaleRuler, id } from './view.js'
import { plot, key } from './chart.js'
const all = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
const angular = (k) =>
  k === 'oggo' ? [1, -0.36, 0.17] : k === 'zeong' ? [1, -0.41, 0.21] : [0.7, -1, 0.23]
export async function original(c, t) {
  const time = clamp((t - 0.35) * 8, 0, 87.2)
  let pos = phase(t, 10, 13.5)
  const repeat = t >= 13.5
  const atTime = repeat ? Math.min(87.2, 79.55 + t - 13.5) : time
  const { a } = await fitted(
    { key: 'zeong', time: atTime, which: 'published' },
    { x: 931, y: 148, w: 989, h: 633, halo: fire, haze: 0.077, axis: angular('zeong') },
    87.2,
    45,
    0.88,
  )
  id('zeong', 1001, 165, fire)
  mono(stamp(atTime), 1830, 168, 30, white, 'right')
  tag('原纯肢体方案  /  动作时长', 76, 170, white)
  const x = 310,
    w = 555,
    X = (u) => x + (w * u) / 90
  for (let n of [0, 18, 36, 54, 72, 90]) {
    line(
      X(n),
      248,
      X(n),
      760,
      n === 18 ? gold : color(grey, 0.3),
      n === 18 ? 2.4 : 1.3,
      n === 18 ? [] : [5, 6],
    )
    mono(n + '', X(n), 794, 24, n === 18 ? gold : grey, 'center')
  }
  txt('18 秒', X(18), 217, 26, gold, 600, 'center')
  for (const [i, k] of all.entries()) {
    const T = (await file('new/' + k + '.json')).published.summary.time
    const y = 290 + 106 * i,
      col = T <= 18 ? sea : fire
    txt(rigs[k].name, 78, y, 29, pale, 600)
    const b = Math.min(T, time)
    filled(x, y - 9, X(b) - x, 18, col)
    if (b === T) {
      circ(X(b), y, 8, col)
      let right = X(b) + 125 > x + w || (b > 10 && b <= 18)
      mono(format(T), X(b) + (right ? -15 : 17), y - 25, 27, col, right ? 'right' : 'left', 700)
    }
  }
  txt('秒', 913, 793, 24, grey, 400, 'right')
  let err = at(a, 'error')
  readout(1021, 807, 340, '离目标', format(err) + '°', fire)
  readout(1420, 807, 404, '角速率', format(at(a, 'spin')) + '°/s', pale)
  halfLine(957, 150, 738)
  line(80, 864, 1840, 864, color(grey, 0.32), 1.6)
  key(80, 915, '按时', sea)
  key(309, 915, '超过时限', fire)
  save(pos)
  txt('原方案按时完成', 789, 909, 31, pale, 500, 'right')
  num('3 / 5', 928, 911, 52, sea, 'right', 700)
  back()
  txt(
    repeat ? '最后一次摆动   /   原速回放' : time < 87.2 ? '加速回放   /   8×' : '动作完成   /   定格',
    1829,
    910,
    28,
    white,
    500,
    'right',
  )
  header(c, '原方案  /  纯肢体  /  斜轴 30°')
}
export async function newturn(c, t) {
  let time = clamp(t - 0.42, 0, 18)
  const show = t > 15.3
  for (let [i, k] of ['zeong', 'oggo'].entries()) {
    const x = i * 960,
      T = (await file('new/' + k + '.json')).rated.summary.time
    const col = i ? blue : sea
    const dt = Math.min(T, time)
    const fade = phase(t, 15.7, 16.04)
    const { a } = await fitted(
      { key: k, time: dt },
      { x: x + 12, y: 184, w: 936, h: 579, axis: angular(k), halo: col, haze: 0.14, alpha: 1 - fade },
      T,
      34,
      0.93,
    )
    if (fade > 0) {
      const turn = phase(t, 15.4, 22.5)
      await draw(
        { key: k, time: dt },
        {
          x: x + 12,
          y: 210,
          w: 936,
          h: 550,
          axis: angular(k),
          halo: col,
          haze: 0.15,
          target: i ? [0, 0, -2] : [0, 0, 1],
          span: i ? 18.4 : 25,
          turn: turn * (i ? 1.44 : 1.28),
          alpha: fade,
        },
      )
    }
    id(k, x + 76, 163, col)
    mono(stamp(dt), x + 862, 166, 39, col, 'right', 700)
    const q = at(a, 'q')
    const change = Math.max(...q.map((v, j) => Math.abs(degrees(v - a.z.q[0][j]))))
    if (time >= T) {
      txt('到达目标  /  末姿', x + 864, 222, 25, col, 500, 'right')
    }
    readout(x + 80, 791, 340, '离目标', format(at(a, 'error')) + '°', col)
    readout(x + 490, 791, 377, '最大单轴偏移', format(change, 1) + '°', pale)
    scaleRuler(x + 92, 884, 773, 18, [{ value: dt, c: col }], { main: 3, mark: [18, '18 秒'] })
  }
  halfLine(960, 125, 822)
  header(c, show ? '五台机体均找到按时解' : '新方案  /  不要求关节复位  /  原速')
}
export async function quick(c, t) {
  const idx = t < 3.62 ? 0 : t < 12.2 ? 1 : t < 20.5 ? 2 : 3
  const which = idx === 3 ? 'plant' : 'rated'
  const rate = [1, 0.09, 0.09, 0.24][idx]
  const time = Math.max(0, (t - [1.6, 3.62, 12.2, 20.5][idx]) * rate)
  for (const [i, k] of ['rx78', 'zaku'].entries()) {
    const x = 960 * i,
      col = i ? blue : sea,
      T = (await file('new/' + k + '.json'))[which].summary.time
    const dt = Math.min(T, time)
    const { a } = await fitted(
      { key: k, time: dt, which },
      {
        x: x + 14,
        y: 185,
        w: idx < 2 ? 911 : 453,
        h: 544,
        halo: col,
        haze: 0.13,
        axis: idx === 1 ? [0.34, 1, 0.19] : [0.75, -1, 0.19],
        dial: idx < 2 ? [796, 447, 49] : null,
      },
      T,
      17,
      0.96,
    )
    id(k, x + 72, 162, col)
    mono(stamp(dt), x + 867, 166, 42, dt >= T ? col : white, 'right', 700)
    if (idx < 2) {
      readout(x + 76, 808, 354, '离目标', format(at(a, 'error')) + '°', col)
      readout(x + 512, 808, 357, '角速率', format(at(a, 'spin')) + '°/s', white)
    } else {
      const q = plot(x + 548, 329, 340, 305, [0, 1], [0, 2.5], {
        yt: [0, 0.5, 1, 1.5, 2, 2.5],
        xt: [0, 0.5, 1],
        ylabel: '总正功率   /   MW',
        xlabel: '时间   /   s',
      })
      const upper = i ? 976 : 1380
      const stop = a.z.t.findIndex((v) => v >= T - 1e-7) + 1
      const v = a.z.power.slice(0, stop).map((p) => p * 0.001)
      q.draw(a.z.t.slice(0, stop), v, col, dt)
      if (idx === 3) {
        line(q.l, q.Y(upper * 0.001), q.r, q.Y(upper * 0.001), gold, 2.5, [6, 5])
        txt('上限  ' + upper + ' kW', q.r - 4, q.Y(upper * 0.001) - 26, 24, gold, 500, 'right')
      }
      readout(x + 74, 805, 354, '当前功率', format(at(a, 'power') * 0.001, 2) + ' MW', white)
      readout(x + 503, 805, 385, '全程峰值', format(Math.max(...v), 2) + ' MW', col)
    }
    band(x + 77, 900, 792, dt, 1, col, [[T, dt >= T ? '完成' : '', col]])
  }
  halfLine(960, 135, 795)
  header(
    c,
    [
      '仅限逐轴出力  /  原速',
      '另一视角  /  0.09×',
      '仅限逐轴出力  /  0.09×',
      '假设标称出力全供关节  /  0.24×',
    ][idx],
  )
}
export async function repeat(c, t) {
  let many = t >= 9.5
  let time = many ? clamp(t - 9.5, 0, 14.88) : clamp((t - 0.12) * 0.22, 0, 0.64)
  const end = many ? 14.88 : 0.64,
    per = 2.48
  const { a } = await fitted(
    { key: 'rx78', which: many ? 'repeat6' : 'rated', time },
    {
      x: 19,
      y: 147,
      w: 882,
      h: 740,
      axis: [0.54, 1, 0.28],
      halo: blue,
      haze: 0.15,
      dial: [768, 658, 51],
    },
    end,
    many ? 60 : 14,
    0.91,
  )
  const q = at(a, 'q'),
    j = 8,
    origin = a.z.q[0]
  const diff = Math.abs(degrees(q[j] - origin[j]))
  id('rx78', 70, 163, sea)
  halfLine(934, 129, 793)
  tag(many ? '要求每轮复位' : '允许停在新姿势', 1014, 185, many ? sea : gold)
  mono(stamp(time), 1794, 188, 39, white, 'right', 700)
  if (!many) {
    const graph = plot(1090, 340, 680, 310, [0, 0.64], [0, 45], {
      yt: [0, 15, 30, 45],
      xt: [0, 0.16, 0.32, 0.48, 0.64],
      ylabel: '左髋俯仰增量   /   °',
      xlabel: '时间   /   s',
    })
    graph.draw(
      a.z.t,
      a.z.q.map((z) => degrees(z[j] - origin[j])),
      gold,
      time,
    )
    txt('离目标', 1020, 799, 28, pale)
    num(format(at(a, 'error'), 2) + '°', 1789, 796, 50, sea, 'right')
    txt('左髋还偏着', 1020, 892, 28, pale)
    num(format(diff) + '°', 1789, 891, 50, gold, 'right')
  } else {
    const xs = a.z.t
    const extent = a.z.q.map((z) => Math.max(...z.map((v, i) => Math.abs(degrees(v - origin[i])))))
    for (let i = 0; i < 2; i++) {
      const y = 324 + i * 341
      const graph = plot(
        1090,
        y,
        713,
        172,
        [0, 14.88],
        [0, i ? Math.ceil(Math.max(...extent) / 20) * 20 : 185],
        {
          yt: i ? [0, 20, 40] : [0, 90, 180],
          ylabel: i ? '偏移最大的关节   /   °' : '离半周目标的角差   /   °',
        },
      )
      for (let r = 0; r <= 6; r++) {
        graph.guide(r * per, pale)
        if (i) mono(format(r * per, r ? 2 : 0), graph.X(r * per), graph.b + 33, 22, grey, 'center')
      }
      const vals = i ? extent : a.z.error
      graph.draw(xs, vals, i ? gold : sea, time)
      num(format(interpolate(vals, a.pair), 1) + '°', 1802, y - 36, 37, i ? gold : sea, 'right')
    }
    txt('时间   /   s', 1802, 921, 25, pale, 400, 'right')
    txt('已完成', 1015, 921, 26, pale)
    num(Math.min(6, Math.floor(time / per + 1e-7)) + ' / 6', 1165, 922, 38, sea)
  }
  band(85, 920, 760, time, end, sea, many ? ticks(5, (i) => [(i + 1) * per, '']) : [])
  header(
    c,
    many ? '一次连续仿真  /  六轮  /  原速' : time === end ? '关节未复位  /  定格' : '单次转身  /  0.22×',
  )
}
