import { g, PI, clamp, lerp, phase, draw3, interpolate } from './studio.js'
import {
  tx,
  num,
  tag,
  small,
  line,
  arrow,
  glow,
  stage,
  ink,
  box,
  circle,
  dial,
  poly,
  title,
  readout,
  timer,
  axisChart,
  point,
  paper,
  teal,
  orange,
  pale,
  mute,
  rule,
  latin,
  serif,
} from './draw.js'

function orbit(x, y, r, angle, col, theta = 0) {
  const dir = (a) => [x + Math.cos(a) * r, y - Math.sin(a) * r * 0.34]
  g.save()
  poly(
    Array.from({ length: 109 }, (_, j) => dir((j * PI) / 54 + theta)),
    col + '72',
    2,
    [3, 7],
  )
  const end = theta + (angle * PI) / 180
  poly(
    Array.from({ length: 64 }, (_, j) => dir(theta + ((end - theta) * j) / 63)),
    col,
    5,
  )
  arrow([x, y], dir(theta), col + '88', 2, 14, [7, 6])
  arrow([x, y], dir(end), col, 4, 17)
  g.restore()
}
function strapText(x, y, str, c = teal) {
  box(x, y - 25, 6, 28, c)
  tx(str, x + 21, y, 27, pale, 500)
}
export const principle = {
  open({ t, m, sec, voice }) {
    const r = m.rx78
    const dark = phase(t, voice[2] - 0.55, voice[2] + 0.1)
    const s =
      t <= voice[1]
        ? (4.24 * t) / voice[1]
        : lerp(4.24, 8.56, clamp((t - voice[1]) / (voice[2] - voice[1])))
    stage(t, { focus: 1260, space: false })
    if (dark < 1)
      ink(1 - dark, () => {
        const a = r.pose('rush', 'quick', s, { fixed: true })
        const zoom = phase(s, 0.2, 5.9)
        dial(1240, 531, 395, 0.04 * t, 0.3)
        draw3(a.object, {
          axis: [1, 0.42 + 0.66 * zoom, 0.22 - 0.23 * zoom],
          x: 1210 - zoom * 70,
          y: 569,
          span: lerp(20.8, 29, zoom),
          target: [0, 0, 1.5 - zoom * 1.2],
          roll: 0.05 - 0.39 * zoom,
          opacity: 1 - dark,
        })
        tag('AMBAC    /    FLIGHT  01', 96, 159, teal, 25)
        tx('一次转身，', 91, 375, 87, paper, 750)
        tx('需要多少推力？', 91, 492, 87, paper, 750)
        const actions = [
          ['释放左臂盾牌', 0.56],
          ['左手握住刀柄', 4.24],
          ['背包与足底点火', 4.24],
        ]
        actions.forEach(([label, time], i) => {
          const y = 636 + 68 * i,
            done = s >= time - 0.0001,
            c = done ? teal : mute
          if (done) circle(108, y - 10, 7, teal)
          else circle(108, y - 10, 6, mute, 2)
          tx(label, 139, y, 32, done ? paper : mute, 500)
          num(time.toFixed(2) + ' s', 574, y, 28, c, 'right', 500)
        })
        timer(s, 9.04, 99, 898, 474)
      })
    if (dark > 0) {
      const v = clamp((t - voice[2]) / (sec - voice[2])),
        sim = lerp(0, 1.28, phase(v, 0.24, 0.94))
      const a = r.pose('study', 'dry', sim)
      dial(1355, 525, 410, t * 0.025, 0.34 * dark)
      draw3(a.object, {
        axis: [1, -0.42 + 0.55 * v, 0.15],
        x: 1355,
        y: 542,
        span: 23.5,
        target: [0, 0, -0.7],
        opacity: dark,
      })
      ink(dark, () => {
        tag('AMBAC    /    FLIGHT  02', 96, 159, teal, 25)
        tx('关掉所有喷口', 92, 359, 87, paper, 750)
        tx('还能停稳吗？', 92, 481, 87, teal, 750)
        strapText(100, 657, '三轴转身   /   零推进剂')
        readout('剩余姿态误差', interpolate(a.z.error, a.pair).toFixed(1), '°', 100, 793, paper, 79)
      })
    }
  },
  origin({ t, u, m }) {
    stage(t, { focus: 1388 })
    const a = m.rx78.pose()
    glow(1365, 465, 460, '#61c6ef32')
    dial(1390, 491, 489, -0.023 * t, 0.42)
    draw3(a.object, {
      axis: [1, -0.49 + 0.76 * u, 0.13],
      target: [0, 0, 3.05],
      x: 1442,
      y: 556,
      span: 13.8 + 3.7 * u,
      fov: 26,
    })
    tag('多体动力学    /    研究报告', 98, 141, teal, 27)
    tx('AMBAC', 82, 381, 188, paper, 800, 'left', latin)
    tx('Active Mass Balance Auto Control', 100, 454, 37, teal, 450, 'left', latin)
    tx('太空中的肢体姿态控制', 95, 595, 65, paper, 700)
    line([100, 685], [805, 685], rule)
    num('1981', 98, 773, 56, orange)
    tx('《高达世纪》', 266, 768, 39, paper, 650)
    tx('从人形机体的设定，追问它的力学条件', 100, 843, 32, pale)
    small('设定出处    GoodsPress   机动战士设计史访谈', 100, 918, 23, mute)
  },
  momentum({ t, u, b }) {
    stage(t, { focus: 503 })
    title('转动时，角动量去了哪里？')
    const z = b.reciprocal.z,
      s = 9.24 * clamp((u - 0.03) / 0.91)
    const { object, pair } = b.reciprocal.pose(s)
    dial(511, 553, 353, 0.015 * t, 0.5)
    const project = draw3(object, {
      x: 504,
      y: 549,
      span: 27,
      axis: [1, -0.57, 0.68],
      target: [0, 0, -1],
    })
    const center = project(z.com[0])
    circle(...center, 17, orange, 2)
    circle(...center, 4, orange)
    line([center[0] + 18, center[1]], [center[0] + 108, center[1]], orange, 2)
    tx('质心', center[0] + 119, center[1] + 8, 25, orange)
    const hull = z.trunk.map((a) => a[2]),
      limbs = z.H.map((h, i) => h[2] - hull[i]),
      now = interpolate(hull, pair)
    tx('H', 983, 326, 78, paper, 700, 'left', serif)
    tx('总', 1046, 340, 28, pale)
    num('=', 1105, 325, 52, mute)
    tx('H', 1181, 326, 78, teal, 700, 'left', serif)
    tx('躯干', 1248, 340, 28, teal)
    num('+', 1330, 326, 50, mute)
    tx('H', 1390, 326, 78, orange, 700, 'left', serif)
    tx('四肢', 1458, 340, 28, orange)
    num('=  0', 1564, 326, 64, paper)
    small('绕质心的竖直分量   /   kN·m·s', 990, 414, 27, pale)
    axisChart(1034, 503, 750, 263, {
      times: z.t,
      values: [hull, limbs],
      min: -60,
      max: 60,
      labels: [-50, 0, 50],
      colors: [teal, orange],
      time: s,
    })
    tx('躯干', 998, 899, 29, teal)
    num(now.toFixed(1), 1090, 903, 49, teal)
    tx('四肢', 1380, 899, 29, orange)
    num((-now).toFixed(1), 1472, 903, 49, orange)
    small('六关节基准   /   外力矩为零', 98, 921, 24, pale)
  },
  reverse({ t, u, b }) {
    stage(t, { focus: 528 })
    title('原路返回，刚才的转角也消失了')
    const z = b.reciprocal.z,
      s = 9.24 * clamp((u - 0.05) / 0.73),
      a = b.reciprocal.pose(s)
    const deg = interpolate(z.yaw, a.pair)
    dial(517, 535, 351, -0.03 * t, 0.45)
    draw3(a.object, { x: 518, y: 518, axis: [1, -0.12, 0.72], span: 28.5, target: [0, 0, -0.9] })
    orbit(516, 823, 243, deg, teal, -PI * 0.48)
    axisChart(1057, 363, 744, 313, {
      times: z.t,
      values: [z.yaw],
      min: -23,
      max: 23,
      labels: [-20, -10, 0, 10, 20],
      unit: '机身偏航角   /   °',
      time: s,
    })
    readout('瞬时最大偏航', '19.17', '°', 996, 800, orange, 64)
    readout(
      s >= 9.24 ? '最终净转角' : '当前偏航角',
      Math.abs(deg) < 0.005 ? '0.00' : deg.toFixed(2),
      '°',
      1444,
      800,
      teal,
      64,
    )
    small('双肩往返摆动    /    双腿保持收拢', 97, 934, 25, pale)
  },
  loop({ t, u, b }) {
    stage(t, { focus: 493 })
    title('让双腿参与回程')
    const z = b.limbs.z,
      s = z.end * clamp((u - 0.09) / 0.72),
      a = b.limbs.pose(s)
    dial(490, 533, 350, -0.016 * t, 0.45)
    draw3(a.object, { x: 482, y: 526, axis: [1, -0.17, 0.43], span: 30, target: [0, 0, -0.9] })
    const bx = 1032,
      by = 709,
      w = 693,
      h = 366
    const curve = z.angles.map((p) => [bx + ((p[0] + 50) / 100) * w, by - (p[3] / 50) * h])
    small('髋外展角   /   °', bx - 17, by - h - 57, 28, pale)
    for (let i = 0; i <= 5; i++) {
      const y = by - (h * i) / 5
      line([bx, y], [bx + w, y], rule, 1.5)
      num(i * 10, bx - 18, y + 8, 24, mute, 'right', 400)
    }
    for (let d = -40; d <= 40; d += 20) {
      const x = bx + ((d + 50) * w) / 100
      line([x, by], [x, by - h], d ? rule : mute, 1)
      num(d, x, by + 42, 24, mute, 'center', 400)
    }
    poly(curve, teal + '60', 4)
    poly(curve.slice(0, a.pair[0] + 1), teal, 5)
    for (let r of [0.22, 0.51, 0.75]) {
      let j = Math.round(r * curve.length)
      arrow(curve[j - 4], curve[j], teal, 3, 14)
    }
    point(curve[a.pair[0]], orange, 8)
    tx('回到同一构型', bx + w * 0.5, 612, 32, paper, 600, 'center')
    small('肩关节角   /   °', bx + w, 801, 27, pale, 'right')
    const deg = interpolate(z.yaw, a.pair)
    tx(s >= z.end ? '最终净转角' : '机身偏航角', 1018, 895, 32, pale)
    num(deg.toFixed(2) + '°', 1267, 903, 66, teal)
    timer(s, z.end, 98, 900, 696)
  },
  analog({ t, b, voice }) {
    stage(t, { focus: 462 })
    title('换一种机构，同样能转过 15°')
    glow(1400, 535, 460, '#19618728')
    line([956, 287], [956, 885], rule, 1.7)
    const s1 = 8.959 * clamp((t - 1) / (voice[2] - 1.5)),
      s2 = 6.175 * clamp((t - voice[2]) / (voice[3] - voice[2]))
    const a = b.platform.pose(s1),
      w = b.wheel.pose(s2)
    small('双关节机械臂   /   5 t 末端载荷', 103, 284, 32, pale)
    small('反作用轮   /   反转 2.91 圈', 1038, 284, 32, pale)
    draw3(a.object, { x: 403, y: 552, axis: [0.02, -0.46, 1], target: [2, 0, 0], span: 30, fov: 19 })
    draw3(w.object, { x: 1444, y: 542, axis: [0.65, -0.47, 1], span: 17.1 })
    for (const [item, s, x] of [
      [a, s1, 105],
      [w, s2, 1042],
    ]) {
      const angle = interpolate(item.z.yaw, item.pair)
      small('偏航', x, 818, 27, mute)
      num(angle.toFixed(1) + '°', x + 92, 822, 49, teal)
      timer(s, item.z.end, x, 898, 696)
    }
    small('Nakamura & Mukherjee   /   NASA NTRS 19900020481', 1816, 163, 21, mute, 'right')
  },
}
