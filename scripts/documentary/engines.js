import { g, phase, clamp, draw3 } from './studio.js'
import {
  tx,
  small,
  num,
  line,
  tag,
  box,
  poly,
  arrow,
  glow,
  title,
  stage,
  paper,
  mute,
  pale,
  blue,
  orange,
  teal,
  rule,
  ink,
} from './draw.js'

function nozzle(t, x, y) {
  g.save()
  g.translate(x, y)
  glow(345, 0, 325, '#326daa40')
  let width = (a) =>
    a < 165
      ? 105
      : a < 312
        ? 105 - 72 * phase(a, 165, 312)
        : 33 + 95 * (1 - Math.exp(-Math.pow((a - 312) / 127, 1.58))) + 0.133 * (a - 312)
  const wall = Array.from({ length: 291 }, (_, i) => [2 * i, width(2 * i)])
  for (const side of [1, -1]) {
    poly(
      wall.map(([x, w]) => [x, side * (w + 12)]),
      '#304457',
      19,
    )
    poly(
      wall.map(([x, w]) => [x, side * w]),
      pale,
      4,
    )
    for (let x = 10; x < 569; x += 20)
      line([x, side * (width(x) + 7)], [x + 9, side * (width(x + 9) + 18)], mute, 1)
  }
  line([0, -105], [0, 105], rule, 2, [8, 7])
  line([580, -169], [580, 166], mute, 2, [8, 8])
  const grad = g.createLinearGradient(0, 0, 791, 0)
  for (let [a, c] of [
    [0, '#ffc77415'],
    [0.26, '#f1996333'],
    [0.38, '#86d7ff60'],
    [0.7, '#5598dd31'],
    [1, '#459ddd00'],
  ])
    grad.addColorStop(a, c)
  g.beginPath()
  for (let [a, b] of wall) g.lineTo(a, b)
  g.lineTo(790, 205)
  g.lineTo(790, -205)
  for (let j = wall.length - 1; j >= 0; j--) g.lineTo(wall[j][0], -wall[j][1])
  g.closePath()
  g.fillStyle = grad
  g.fill()
  for (let j = 0; j < 320; j++) {
    const a = (0.61803399 * j + t * (0.25 + 0.024 * (j % 6))) % 1
    const xx = a * 318 + 470 * a * a * a
    const v = ((j * 137.48) % 71) / 36 - 1
    const yy = width(xx) * v * 0.945
    const l = 4 + 31 * a ** 2
    ink((1 - phase(a, 0.89, 1)) * (0.35 + (0.65 * (j % 7)) / 6), () =>
      line([xx, yy], [xx + l, width(xx + l) * v * 0.945], xx < 282 ? orange : paper, 2.4),
    )
  }
  arrow([120, -207], [-48, -207], teal, 5, 20)
  tx('推力', 143, -194, 33, teal, 660)
  arrow([513, 224], [731, 224], blue, 5, 20)
  tx('排气', 419, 236, 33, blue, 660)
  tx('喉部', 315, 132, 26, mute, 500, 'center')
  line([313, 49], [313, 96], mute, 1.5)
  g.restore()
}
const source = (d) => d.engines.filter((r) => r.vehicle === 'rx78' && +r.isp_s > 220)
const paint = [blue, teal, orange]
export const engines = {
  exhaust({ d, t, voice }) {
    stage(t, { focus: 554, stars: 0.29 })
    title('用比冲把推力换算成流量')
    tag('等效排气速度    /    压力匹配示意', 1276, 168, blue, 26)
    nozzle(t, 154, 557)
    small('示意剖面    /    出口压强与环境压强相同', 112, 920, 26, mute)
    num('vₑ = g₀ × Iₛₚ', 1014, 348, 80, paper)
    small('标准重力加速度    9.80665 m/s²', 1017, 414, 30, pale)
    const list = source(d)
    ;['氢工质核热参考', '影片计算假设', '直接聚变概念'].forEach((s, i) => {
      const y = 525 + i * 141,
        n = list[i],
        c = paint[i]
      line([1019, y - 51], [1806, y - 51], rule)
      tx(s, 1018, y + 23, 32, i === 1 ? teal : pale, 600)
      num(Number(n.isp_s).toLocaleString('en-US') + ' s', 1489, y + 24, 35, paper, 'right')
      num((+n.effective_m_s / 1000).toFixed(2), 1723, y + 24, 46, c, 'right')
      small('km/s', 1742, y + 23, 26, mute)
      if (i === 1) box(1018, y + 57, 773 * phase(t, voice[1] - 0.3, voice[1] + 1), 4, c)
    })
    small('NASA    /    NTRS  20210026680、19690025296    /    TechPort  93994', 1017, 925, 21, mute)
  },
  flow({ d, t, u, m }) {
    stage(t, { focus: 395, stars: 0.45 })
    title('固定总推力，提高排气速度')
    const a = m.rx78.pose('study', 'dry', 0)
    draw3(a.object, {
      x: 401,
      y: 513,
      axis: [-1, -0.35, -0.21],
      span: 35.5,
      turn: 0.6 * u,
      target: [0, 0, -0.6],
    })
    const rows = source(d)
    num('544.3 kN', 398, 902, 48, teal, 'center')
    tag('高达    /    假设所有喷口合计满额工作', 805, 259, teal, 28)
    ;['有效喷速', '推进剂流量', '理想喷流功率'].forEach((v, i) =>
      small(v, [817, 1111, 1484][i], 364, 29, pale),
    )
    rows.forEach((r, i) => {
      const c = paint[i],
        y = 456 + 151 * i,
        x = 817
      num((+r.effective_m_s / 1000).toFixed(2), x, y, 51, c)
      small('km/s', x + 165, y, 25, pale)
      const p = +r.ideal_jet_W * 1e-9,
        f = +r.flow_kg_s
      ;[
        [f, 1112, 65, 'kg/s'],
        [p, 1486, 28, 'GW'],
      ].forEach(([n, x, max, unit]) => {
        num(n.toFixed(2), x, y, 51, paper)
        small(unit, x + 168, y, 25, pale)
        box(x, y + 29, 303, 14, rule)
        box(x, y + 29, ((303 * n) / max) * phase(u, 0.015 + i * 0.085, 0.18 + i * 0.085), 14, c)
      })
    })
    line([815, 846], [1805, 846], rule)
    num('ṁ = F / vₑ', 814, 916, 42, teal)
    num('P = F vₑ / 2', 1370, 916, 42, orange)
  },
  strong({ t, u, d, m }) {
    stage(t, { focus: 443 })
    title('把同一个纯肢体动作加快四倍')
    const k = 'rx78',
      r = d.rates.filter((x) => x.vehicle === k)
    const a = m[k].pose('study', 'dry', clamp((u - 0.01) * 1.25) * 1.28)
    draw3(a.object, {
      x: 436,
      y: 538,
      span: 33.8,
      axis: [1, -0.38, 0.26],
      turn: 0.55 * u,
      target: [0, 0, -1],
    })
    small('高达    /    三轴转身 30°    /    慢放', 453, 904, 27, mute, 'center')
    ;['额定力矩', '转速上限', '用时', '峰值功率'].forEach((s, i) =>
      small(s, [844, 1072, 1308, 1598][i], 304, 29, pale),
    )
    r.forEach((row, i) => {
      const y = 416 + i * 133,
        c = paint[i]
      num('× ' + row.torque_x, 844, y, 51, c)
      num('× ' + row.speed_x, 1070, y, 51, c)
      num(Number(row.duration_s).toFixed(2) + ' s', 1308, y, 47, paper)
      num((row.peak_power_kW * 0.001).toFixed(2) + ' MW', 1802, y, 47, c, 'right')
      line([842, y + 40], [1802, y + 40], rule)
    })
    tx('用时缩到 ¼，峰值机械功率升到 64 倍。', 843, 821, 35, paper, 650)
    small('吉翁号同样加速后需 21.80 s，仍超过 18 s。', 844, 905, 29, orange)
  },
}
