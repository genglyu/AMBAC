import { clamp, lerp } from './studio.js'
import {
  stage,
  title,
  num,
  tx,
  small,
  tag,
  line,
  point,
  arrow,
  readout,
  teal,
  blue,
  pale,
  paper,
  orange,
  red,
  rule,
} from './draw.js'
import { clock, val, caption, view, onFloor } from './ground.js'

export const balance = {
  tipping({ m, d, t, u }) {
    stage(t, { focus: null, stars: 0.15 })
    title('尺寸放大十倍，倾倒时间怎么变？')
    tag('地球重力    /    锁住关节    /    绕脚尖转动', 1160, 165, blue, 26)
    const r = d.stats.fall
    const s = clock(u, [
      [0, 0],
      [0.3, 0.2],
      [0.73, r.end],
      [1, r.end],
    ])
    for (let i = 0; i < 2; i++) {
      const T = r.end / Math.sqrt(i ? 1 : 10),
        x = 487 + 926 * i
      const f = clamp(s / T),
        a = f * (r.angle.length - 1),
        j = Math.min(Math.floor(a), r.angle.length - 2)
      const theta = lerp(r.angle[j], r.angle[j + 1], a - j)
      const { p, com } = onFloor(m, 'rx78', 'x1_delay10', -0.548, {
        x,
        y: 516,
        axis: [0, -1, 0.14],
        target: [6, 0, 8],
        span: 40,
        clip: [x - 400, 277, 800, 486],
        tip: [theta, r.pivot],
        mechanics: i === 0,
      })
      line(p(r.pivot), p(com), i ? teal : blue, 3, [6, 6])
      point(p(com), i ? teal : blue)
      point(p(r.pivot), orange, 5)
      caption(x, 256, i ? '高达  /  18 m' : '缩尺模型  /  1.8 m', paper, 33)
      num(Math.min(s, T).toFixed(2) + ' s', x, 828, 58, i ? teal : blue, 'center')
    }
    line([952, 227], [952, 833], rule)
    caption(965, 917, '均从越过倾倒临界角 2° 开始计时，到越过 35° 停表。两图按相同画幅取景。', pale, 29)
  },
  push({ m, t, u }) {
    stage(t, { focus: null, stars: 0.18 })
    title('推力相同，脚踝修正同时开始')
    small('高达    /    推力开始约 1 s 后才启用平衡修正', 1800, 166, 26, blue, 'right')
    const s = clock(u, [
      [0, -0.548],
      [0.058, 0],
      [0.17, 0.1],
      [0.377, 0.996],
      [0.69, 5.922],
      [0.89, 13.937],
      [1, 13.937],
    ])
    ;['x1_delay10', 'x4_delay10'].forEach((key, i) => {
      const x = 503 + i * 909,
        T = view(m, 'rx78', key).summary.time
      const { p, com, a } = onFloor(m, 'rx78', key, Math.min(T, s), {
        x,
        y: 521,
        span: 43,
        target: [i ? 1.6 : 3.25, 0, 8.5],
        axis: [0.12, -1, 0.19],
        clip: [x - 425, 276, 850, 500],
      })
      if (s >= 0 && s <= 0.1) arrow(p([com[0] - 7.4, com[1], com[2]]), p(com), orange, 8, 23)
      point(p(com), teal, 6)
      const ang = Math.abs(val(a, 'pitch')) < 0.005 ? 0 : val(a, 'pitch')
      caption(x, 259, i ? '强化关节  /  力矩 ×4   转速 ×2' : '基准关节', paper, 33)
      const end = s >= T - 0.01
      num(ang.toFixed(2) + '°', x, 842, 50, end ? (i ? teal : red) : paper, 'center')
      caption(
        x,
        903,
        end ? (i ? '恢复稳定' : '超过 45°，终止试验') : s < 0.996 ? '等待脚踝修正' : '脚踝修正已启用',
        end ? (i ? teal : red) : pale,
        29,
      )
    })
    line([964, 238], [964, 913], rule)
  },
  hoist({ m, d, t, u }) {
    stage(t, { focus: 486, stars: 0.13 })
    title('用单手举重检查关节出力')
    tag('左手握点    /    等效载荷 74.5 t', 1323, 164, orange, 26)
    const s = clock(u, [
      [0, 0],
      [0.31, 0.45],
      [0.63, 3.45],
      [1, 5],
    ])
    const { a, p, z } = onFloor(m, 'rx78', 'lift_3', s, {
      axis: [0.79, 1, 0.23],
      turn: 0.6 * u - 0.29,
      span: 34.5,
      target: [0.6, 0.76, 9],
    })
    const q = val(a, 'hand'),
      c = p(q)
    arrow(c, p([q[0], q[1], q[2] - 4]), orange, 5, 17)
    const height = q[2] - z.hand[0][2]
    caption(500, 905, '橙色标记只表示等效质量及其重力方向。', pale, 26)
    const r = z.summary
    readout('握点抬高', height.toFixed(2), 'm', 1000, 313, orange, 61)
    readout('载荷重力', (+d.stats.hoist[0].gravity_N * 0.001).toFixed(1), 'kN', 1420, 313, teal, 61)
    ;[
      ['左肩屈伸', r.shoulder_MNm, 0.68],
      ['左肘', r.elbow_MNm, 0.42],
      ['左踝屈伸', r.ankle_MNm, 0.44],
    ].forEach(([n, v, cap], i) => {
      const y = 521 + i * 102
      tx(n, 1001, y, 31, pale, 600)
      num((+v).toFixed(2) + ' MN·m', 1518, y + 2, 41, paper, 'right')
      num((v / cap).toFixed(2) + ' ×', 1797, y + 2, 44, i === 2 ? orange : teal, 'right')
      line([1000, y + 35], [1791, y + 35], rule)
    })
    small('峰值力矩与基准额度的比值    /    仿真额度 ×10', 998, 830, 26, pale)
    small('平伸时，静态重心投影越出支撑区域约 0.9 m。', 998, 907, 27, orange)
  },
}
