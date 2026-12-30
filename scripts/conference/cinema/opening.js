import { stamp } from './ink.js'
import {
  g,
  save,
  back,
  num,
  mono,
  txt,
  band,
  beam,
  filled,
  gradient,
  tag,
  header,
  color,
  white,
  pale,
  sea,
  fire,
  gold,
  grey,
  clamp,
  lerp,
  phase,
  format,
  zh,
  degrees,
} from './ink.js'
import { draw, at, readout, id, halfLine, scaleRuler, rail, trail, reticle, V } from './view.js'

export async function duel(c, t) {
  const time = Math.max(0, t - c.voice[4] + 18)
  const replay = t >= 11.73 && t < 17.75
  const start = phase(t, 0.12, 3.57)
  for (const [i, key] of ['rx78', 'zeong'].entries()) {
    const o = !i && replay
    const dt = o ? clamp(t - 11.73, 0, 6.02) * 0.25 : i ? time : Math.min(time, 3.28)
    const x = i * 960,
      accent = i ? fire : sea
    const span = o ? 23 : lerp(i ? 11 : 10, i ? 26.5 : 24.6, start)
    const axis = o ? [0.56, -1, 0.29] : i ? [1, -0.56, 0.27] : [1, -0.78, 0.24]
    const target = o
      ? [0, 0, -1.5]
      : i
        ? [0, 0, lerp(4.9, 1.5, start)]
        : [0, 0, lerp(4.88, -1.48, start)]
    let { a } = await draw(
      { key, time: dt, which: 'dry' },
      {
        x: x + 14,
        y: 170,
        w: 932,
        h: 665,
        axis,
        target,
        span,
        turn: o ? lerp(0.02, -0.13, phase(t, 11.73, 17.72)) : (i ? -0.21 : 0.29) * (1 - start),
        plane: { z: i ? -7.2 : -10.7, r: i ? 13 : 11.7, step: 4, c: accent, alpha: 0.69 },
        halo: i ? '#b2644d' : '#28aec9',
        haze: 0.13,
        dial: [827, 558, 45],
      },
    )
    const error = at(a, 'error'),
      vel = at(a, 'spin')
    id(key, x + 76, 160, accent)
    let caption = o
      ? '慢放  0.25×'
      : start < 1
        ? '起始姿态'
        : !i && time > 3.28
          ? '末帧定格'
          : !i && time >= 1.28
            ? '撤力滑行'
            : i && time > 18
              ? '已过时限'
              : '原速'
    txt(caption, x + 873, 161, 28, o || (time > 18 && i) ? gold : pale, 500, 'right')
    if (o || (!i && time >= 1.28)) {
      save()
      g.shadowColor = '#09131d'
      g.shadowBlur = 9
      mono(o ? stamp(dt) : '1.28 s', x + 78, 245, 35, accent, 'left', 700)
      txt(o ? '局部回放' : '结束驱动', x + 78, 289, 26, pale)
      back()
    }
    readout(x + 82, 857, 349, '离目标', format(error) + '°', accent)
    readout(x + 510, 857, 359, '机身角速率', format(vel) + '°/s', accent)
  }
  halfLine(960, 117, 760)
  header(c, '原方案  /  纯肢体  /  斜轴 30°')
  mono(stamp(time), 78, 923, 32, time > 18 ? gold : white, 'left', 700)
  scaleRuler(359, 918, 1480, 24, [{ value: time, c: time > 18 ? gold : pale }], {
    step: 1,
    main: 3,
    mark: [18, '18 秒时限'],
  })
}

export async function title(c, t) {
  const replay = t >= 12.45
  const time = replay ? 28 - (c.frames / 30 - t) : clamp(t * 2.25, 0, 28)
  const side = phase(t, 1.15, 4.12)
  const sweep = phase(t, 5.4, 11.9)
  const end = Number(replay)
  // Follow the measured barycentre. The grid, heading and trail share world units.
  let { a, lens } = await draw(
    { mode: 'space', key: 'rx78', which: 'turn', time },
    {
      axis: [0.21, -1, 0.24],
      turn: lerp(1.44, 0.05, side) - sweep * 0.48 + end * 0.13,
      span: lerp(28, 36, side) - 8 * end,
      cx: lerp(971, 1441, end),
      cy: 493,
      halo: '#3f96d6',
      haze: 0.18,
      target: (a) => [a.origin[0], a.origin[1], -1.4],
      behind(a, l) {
        rail(l, a, { height: -12, wide: 24, step: 10, long: 160, alpha: 0.84, labels: end < 0.51 })
        trail(l, a.z, time, a.z.com, sea, { prior: 135 / 30, width: 3 })
        let p = l.project(a.origin),
          q = l.project(V(a.origin).add(V([17, 0, 0])))
        beam(p[0], p[1], q[0], q[1], color(sea, 0.47), 4, 18)
      },
    },
  )
  const angle = degrees(2 * Math.acos(clamp(Math.abs(a.hull.quaternion.w))))
  save(1 - end)
  filled(
    0,
    0,
    1920,
    230,
    gradient(0, 0, 0, 230, [
      [0, '#030b15ed'],
      [1, '#030b1500'],
    ]),
  )
  tag('自由飞行    /    喷口关闭', 72, 71)
  num('30 m/s', 73, 162, 73, white, 'left', 650)
  txt('质心速度', 340, 174, 28, pale)
  mono(stamp(time), 1845, 74, 32, pale, 'right')
  txt('跟随质心  ·  2.25×', 1845, 125, 27, grey, 500, 'right')
  const [px, py] = lens.project(a.origin)
  reticle(px, py, sea, 10)
  const [vx, vy] = lens.project(V(a.origin).add(V([14, 0, 0])))
  if (vx > px + 300) txt('速度', vx, vy - 26, 25, sea, 500, 'center', 135, zh, 4)
  const x = 80,
    y = 907
  txt('机身转角', x, y - 83, 27, pale)
  num(format(angle, 1) + '°', x, y, 68, white)
  txt('位移', 1814, y - 83, 27, pale, 400, 'right')
  num(format(a.origin[0], 1) + ' m', 1814, y, 62, sea, 'right', 650)
  band(405, 914, 1068, time, 28, sea, [[26, '转身完成']])
  back()
  if (end > 0) {
    save(end)
    filled(
      0,
      0,
      1380,
      1080,
      gradient(0, 0, 1380, 0, [
        [0, '#030d18f8'],
        [0.58, '#081628db'],
        [1, '#08162800'],
      ]),
    )
    let x = 91
    save(phase(t, 12.23, 13.5))
    tag('多体动力学研究     /     数值仿真', x + 7, 246, sea)
    num('AMBAC', x - 3, 411, 211, white, 'left', 750)
    back()
    save(phase(t, 15.4, 16.56))
    txt('面向未知构型与载荷的', x + 7, 556, 68, white, 700)
    back()
    save(phase(t, 18.1, 19.44))
    txt('自主学习型姿态控制', x + 7, 653, 68, sea, 700)
    txt('织翎   /   观测、推演与控制', x + 10, 778, 32, pale, 500)
    back()
    mono(format(angle, 1) + '°', 1833, 893, 36, sea, 'right', 700)
    txt('滑行转身   /   原速回放', 1833, 944, 26, pale, 500, 'right')
    back()
  }
}
