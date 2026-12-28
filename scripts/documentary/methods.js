import { V, PI, clamp, phase, draw3, interpolate } from './studio.js'
import {
  tx,
  num,
  tag,
  small,
  line,
  arrow,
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
  pink,
  pale,
  mute,
  blue,
  rule,
  serif,
  aims,
  colors,
  strains,
} from './draw.js'

const midpoint = (t, a, b) => clamp((t - a) / (b - a))
const txc = (s, x, y, size = 29, c = pale, w = 500) => tx(s, x, y, size, c, w, 'center')
const dur = (d, k) => d.winners[k].duration_s
const showBody = (a, x = 482, y = 543, span = 29, turn = 0, axis = [1, -0.6, 0.26], clip = null) =>
  draw3(a.object, { axis, x, y, span, turn, target: [0, 0, -1.6], clip })
const projAxes = (a, p, length = 3.9) => {
  const pos = a.members[0].position,
    Q = a.members[0].quaternion
  const v = p(pos)
  ;['X', 'Y', 'Z'].forEach((label, i) => {
    const c = [orange, teal, blue][i],
      dir = V([0, 0, 0])
    dir.setComponent(i, length)
    const b = p(dir.applyQuaternion(Q).add(pos))
    arrow(v, b, c, 5, 16)
    const dx = b[0] - v[0],
      dy = b[1] - v[1],
      r = Math.hypot(dx, dy) || 1
    num(label, b[0] + (21 * dx) / r, b[1] + 10 + (21 * dy) / r, 27, c, 'center')
  })
}
const names = [
  '左肩屈伸',
  '左肩外展',
  '左肘',
  '右肩屈伸',
  '右肩外展',
  '右肘',
  '左髋屈伸',
  '左髋外展',
  '左膝',
  '右髋屈伸',
  '右髋外展',
  '右膝',
]
const kinds = { ambac: '纯肢体', hybrid: '肢体与喷口协同', jets: '固定关节' }
export const methods = {
  target({ t, u, b, d }) {
    stage(t, { focus: 433 })
    title('三个角，指定一个目标朝向')
    const s = dur(d, 'time') * midpoint(u, 0.1, 0.9),
      a = b.time.pose(s)
    dial(465, 547, 348, t * 0.025, 0.42)
    const p = showBody(a, 468, 551, 30.6, 0, [1, 0.68, 0.41])
    projAxes(a, p, 5.7)
    ;['航向角  Z', '俯仰角  Y', '滚转角  X'].forEach((k, i) => {
      const x = 969 + 301 * i
      small(k, x, 280, 28, pale)
      num(['+17°', '−21°', '+33°'][i], x, 362, 65, [blue, teal, orange][i])
    })
    axisChart(1012, 492, 755, 230, {
      times: a.z.t,
      values: [0, 1, 2].map((i) => a.z.omega.map((v) => v[i])),
      min: -20,
      max: 20,
      labels: [-20, -10, 0, 10, 20],
      time: s,
      colors: [orange, teal, blue],
      names: ['ωx', 'ωy', 'ωz    /    °·s⁻¹'],
    })
    readout('最短转角', '44.74', '°', 961, 831, teal, 61)
    readout(
      '这条轨迹实际转过',
      d.winners.time.integrated_rotation_deg.toFixed(2),
      '°',
      1363,
      831,
      paper,
      61,
    )
    timer(s, a.z.end, 100, 909, 640)
  },
  solver({ t, voice, b, u }) {
    stage(t, { focus: 1451, grid: true, stars: 0.19 })
    title('先预测动作，再用力学求解')
    const s = 10.13 * midpoint(u, 0.22, 0.97),
      a = b.time.pose(s)
    const p = showBody(a, 1465, 509, 35, 0.38 * u)
    const active = voice.filter((v) => v <= t).length - 1
    for (const [i, q] of [1, 2, 3, 4, 5, 6, 7, 8].entries()) {
      const v = p(a.members[q].position)
      circle(...v, 9, i === Math.floor(3 * t) % 8 ? orange : teal, 3)
      circle(...v, 3, paper)
    }
    const items = [
      ['状态与任务', '机身姿态与速度、关节角与角速度、故障与目标'],
      ['学习一个初值', '目标旋转向量    →    64    →    64    →    12 个动作参数'],
      ['计算终点误差', 'H = I(q) ω + A(q) q̇       /       逐步积分姿态，迭代修正'],
      ['分配喷口推力', '在阀门、关节和净空限制内，补足力与力矩'],
    ]
    items.forEach(([k, v], i) => {
      const y = 283 + 151 * i,
        c = active === i ? orange : active > i ? teal : mute
      if (i !== 3) arrow([135, y + 19], [135, y + 102], rule, 3, 12)
      circle(135, y - 12, 31, c, 2)
      num('0' + (i + 1), 135, y - 4, 24, c, 'center')
      tx(k, 204, y, 35, active === i ? orange : paper, 680)
      small(v, 204, y + 51, 28, pale)
    })
    line([100, 835], [1821, 835], rule)
    small('十二轴网络   /   200 个测试目标', 101, 901, 28)
    small('降阶模型平均角误差', 776, 901, 27, pale)
    num('0.139°', 1090, 905, 41, orange)
    arrow([1262, 890], [1425, 890], mute, 3, 15)
    num('9.62 × 10⁻⁹ °', 1487, 905, 41, teal)
  },
  verify({ b, t, d, voice }) {
    stage(t, { focus: 490 })
    title('关闭所有控制，再看两秒')
    const cut = dur(d, 'fuel'),
      s = t < voice[1] ? cut * clamp(t / voice[1]) : cut + 2 * midpoint(t, voice[1], voice[3])
    const a = b.fuel.pose(s),
      z = a.z,
      wait = clamp(s - cut, 0, 2)
    dial(495, 552, 335, 0.017 * t, 0.42)
    showBody(a, 495, 552, 30, 0.02 * t)
    timer(s, cut + 2, 107, 906, 737)
    const active = s < cut,
      c = active ? orange : teal
    tag(active ? '力矩控制   /   纯肢体' : '自由漂浮   /   力矩与推力归零', 997, 287, c, 33)
    const x = 1040,
      w = 755,
      y = 413,
      h = 229
    box(x + (w * cut) / (cut + 2), y, (w * 2) / (cut + 2), h, '#4df1c529')
    axisChart(x, y, w, h, {
      times: [...z.t, cut + 2],
      values: [z.err.concat([0]), z.speed.concat([0])],
      min: 0,
      max: 50,
      labels: [0, 10, 20, 30, 40, 50],
      time: s,
      colors: [teal, orange],
      names: ['姿态误差  /  °', '机身角速率  /  °·s⁻¹'],
    })
    small('无控制观察', 985, 762, 29, mute)
    num(wait.toFixed(2) + ' s', 1210, 764, 41, c)
    if (active) tx('执行中', 1802, 761, 31, pale, 500, 'right')
    else tx(wait > 1.999 ? '三项都低于门限' : '继续检查', 1802, 761, 31, teal, 650, 'right')
    line([984, 795], [1802, 795], rule)
    ;['朝向误差', '残余角速率', '关节漂移'].forEach((label, i) => {
      const x = 984 + 286 * i
      small(label, x, 851, 26, pale)
      num(['< 0.001°', '< 0.001°/s', '< 0.001°'][i], x, 916, 40, wait > 1.999 ? teal : mute)
    })
  },
  coverage({ t, d, voice }) {
    stage(t, { focus: 537, stars: 0.43 })
    title('换一根旋转轴，协同还会更快吗？')
    const f = phase(t, voice[1] - 0.4, voice[1] + 1.2)
    const a = d.quarter,
      axis = a.hybrid
        .map(([x, y, z, T, F], i) => {
          let u = x * Math.cos(0.19 * t) - y * Math.sin(0.19 * t),
            v = x * Math.sin(0.19 * t) + y * Math.cos(0.19 * t)
          return {
            a: 472 + 311 * u,
            b: 551 - 311 * (0.92 * z - 0.392 * v),
            z: 0.92 * v + 0.392 * z,
            i,
            dt: a.jets[i][3] - T,
            df: a.jets[i][4] - F,
          }
        })
        .sort((a, b) => a.z - b.z)
    dial(472, 551, 342, t * 0.035, 0.5)
    for (let l = 0; l < 3; l++) {
      const da = ((l + 1) * PI) / 8
      poly(
        Array.from({ length: 121 }, (_, j) => [
          472 + 311 * Math.cos(da) * Math.cos((PI * j) / 60),
          551 - 311 * (0.92 * Math.sin(da) - 0.392 * Math.sin((PI * j) / 60) * Math.cos(da)),
        ]),
        '#49779267',
        1.2,
      )
    }
    const col = (q) => (q.dt > 0 ? (q.df > 0 ? teal : blue) : orange)
    axis.forEach((q) =>
      ink((0.51 + q.z * 0.42) * (0.19 + 0.81 * f), () =>
        circle(q.a, q.b, 3.9 + (4.2 * (q.z + 1)) / 2, col(q)),
      ),
    )
    ink(1 - f, () => {
      txc('任意起点和终点', 472, 496, 34, pale)
      num('128', 472, 620, 120, teal, 'center')
      txc('组', 472, 696, 32, paper)
    })
    ink(1 - f, () => {
      tag('姿态覆盖试验', 982, 336, teal, 30)
      ;['纯肢体', '肢体与喷口协同'].forEach((s, i) => {
        tx(s, 982, 454 + 156 * i, 40, paper, 650)
        num('128 / 128', 1778, 457 + 156 * i, 60, [teal, blue][i], 'right')
        line([982, 490 + 156 * i], [1781, 490 + 156 * i], rule)
      })
      small('任意起止姿态的有限样本检查', 982, 757, 30, pale)
    })
    ink(f, () => {
      tag('固定转角 90°    /    266 个方向', 968, 305, teal, 31)
      ;[
        ['更快，也更省推进剂', teal, axis.filter((q) => q.dt > 0 && q.df > 0).length],
        ['更快，耗剂未减少', blue, axis.filter((q) => q.dt > 0 && q.df <= 0).length],
        ['没有更快', orange, axis.filter((q) => q.dt <= 0).length],
      ].forEach(([k, c, n], i) => {
        const y = 425 + 97 * i
        circle(988, y - 12, 9, c)
        tx(k, 1021, y, 35, paper, 550)
        num(n, 1766, y + 3, 57, c, 'right')
      })
      line([966, 685], [1770, 685], rule)
      small('各方向用时的中位数', 967, 742, 27)
      ;[
        ['纯肢体', 42.03],
        ['只用喷口', 22.81],
        ['协同', 18.33],
      ].forEach(([k, n], i) => {
        const x = 969 + i * 302
        small(k, x, 808, 28, pale)
        num(n.toFixed(2) + ' s', x, 884, 48, [mute, blue, teal][i])
      })
      txc('每个点代表一根带方向的旋转轴', 469, 943, 25, mute)
    })
  },

  scores({ t, u, b, d }) {
    stage(t, { focus: 1390 })
    title('把“最好”拆成四个问题')
    const s = dur(d, 'time') * midpoint(u, 0.06, 0.95),
      a = b.time.pose(s)
    dial(1427, 545, 332, 0.017 * t, 0.35)
    showBody(a, 1427, 519, 33.5, -0.4 * u)
    const f = ['T', '∫ Σ Fⱼ dt  /  ( Iₛₚ g₀ )', 'max   | τᵢ |  /  τᵢ,lim', '∫ Σ max( τᵢ q̇ᵢ , 0 ) dt']
    const units = ['s', 'kg', '%', 'kJ']
    const values = [
      s,
      interpolate(a.z.fuel, a.pair),
      Math.max(...a.z.util.slice(0, a.pair[0] + 1).flat()),
      interpolate(a.z.work, a.pair),
    ]
    for (let j = 0; j < 4; j++) {
      const y = 279 + 163 * j,
        c = colors[j]
      line([101, y - 24], [101, y + 72], c, 5)
      tx(aims[j], 133, y, 37, paper, 660)
      tx(f[j], 136, y + 66, 39, c, 550, 'left', serif)
      num(values[j].toFixed(j === 3 ? 1 : 2) + ' ' + units[j], 892, y + 40, 49, c, 'right')
      line([649, y + 64], [892, y + 64], rule)
    }
    small('示例轨迹    /    显示采样累计值', 922, 914, 26, mute)
    timer(s, a.z.end, 1359, 895, 426)
  },
  limits({ b, t, d, u }) {
    stage(t, { focus: 455 })
    title('绝对力矩最大，还是最接近上限？', 96, 176, 56)
    const s = dur(d, 'fuel') * midpoint(u, 0, 0.93),
      a = b.fuel.pose(s),
      p = showBody(a, 443, 565, 31.1, 0.1 + u * 0.36, [1, 0.32, 0.21])
    const e = d.winners.fuel,
      z = a.z
    for (const [body, c] of [
      [3, orange],
      [5, teal],
    ])
      point(p(a.members[body].position), c, 10)
    tag('零推进剂轨迹    /    各电机全程峰值', 891, 258, teal, 25)
    small('需求  /  额定    kN·m', 1423, 313, 24, pale, 'right')
    small('利用率', 1795, 313, 24, pale, 'right')
    const order = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]
    for (const i of order) {
      const y = 361 + i * 46.6,
        k = z.motors[i],
        v = e[k + '_Nm'] * 0.001,
        r = z.ratings[i],
        util = v / r
      const c = i === 3 ? orange : i === 7 ? teal : mute
      tx(names[i], 894, y, 27, i === 3 || i === 7 ? c : pale, 550)
      num(v.toFixed(1) + '  /  ' + r.toFixed(1), 1417, y, 28, c, 'right')
      box(1458, y - 18, 198, 15, rule)
      box(1458, y - 18, util * 198, 15, c)
      num((100 * util).toFixed(1) + '%', 1796, y, 29, c, 'right')
    }
    line([891, 902], [1796, 902], rule)
    timer(s, a.z.end, 101, 896, 640)
  },
  race({ b, t, d }) {
    stage(t, { focus: null, stars: 0.84 })
    title('同一起点，同一目标，四种策略', 96, 174, 57)
    const s = clamp(t - 0.52, 0, 20)
    tag('12 轴    /    四肢复位    /    18 s 时限', 1280, 167, pale, 25)
    strains.forEach((k, j) => {
      const x = 318 + j * 426,
        c = colors[j],
        T = dur(d, k),
        e = d.winners[k]
      const a = b[k].pose(Math.min(s, T))
      if (j) line([x - 213, 240], [x - 213, 859], rule, 1)
      txc(aims[j], x, 265, 35, c, 650)
      txc(kinds[e.kind] || '只用喷口', x, 320, 25, pale)
      showBody(a, x, 548, 49.5, 0, [1, -0.38, 0.18], [x - 212, 335, 424, 431])
      num(Math.min(s, T).toFixed(2) + ' s', x, 804, 51, s >= T ? c : paper, 'center')
      small(
        s < T ? '向目标转动' : s < T + 2 ? '检查自由漂浮' : '已停稳',
        x,
        856,
        26,
        s < T ? mute : c,
        'center',
      )
    })
    box(103, 912, 1714, 4, rule)
    box(103, 912, (1714 * s) / 20, 4, teal)
    const x = 103 + 1714 * 0.9
    line([x, 900], [x, 928], orange, 3)
    circle(103 + (1714 * s) / 20, 913, 7, teal)
  },
  scoresheet({ d, t, voice }) {
    stage(t, { focus: null, grid: true, stars: 0.18 })
    title('每个目标都选一次优胜轨迹')
    tag('380 条合格候选    /    同分时优先更快', 1218, 164, teal, 24)
    const xx = [105, 812, 1133, 1460, 1786]
    ;['首要目标', '用时  /  s', '推进剂  /  kg', '峰值  /  %', '正功  /  kJ'].forEach((label, i) =>
      small(label, xx[i], 304, 29, pale, i ? 'right' : 'left'),
    )
    line([104, 345], [1807, 345], mute, 1.5)
    const lit = t < voice[1] ? 0 : t < voice[2] ? 1 : 2
    strains.forEach((k, j) => {
      const z = d.winners[k],
        y = 425 + 122 * j,
        c = colors[j]
      if (j === lit) box(87, y - 61, 1736, 91, c + '0d')
      line([103, y - 32], [103, y + 4], c, 6)
      tx(aims[j], 129, y, 36, paper, 610)
      const vals = [
        z.duration_s,
        z.propellant_kg * d.ratio,
        z.peak_utilization * 100,
        z.positive_work_J * 0.001,
      ]
      vals.forEach((v, i) => {
        if (i === j) box(xx[i + 1] - 210, y - 59, 230, 84, c + '20', 7)
        num(v < 0.001 ? '0' : v.toFixed(2), xx[i + 1], y + 2, 49, i === j ? c : pale, 'right')
      })
      line([104, y + 46], [1807, y + 46], rule, 1)
    })
    small('每行对应一条轨迹。峰值按各电机自身额度计算，推进剂按比冲 2,000 s 折算。', 105, 917, 28, pale)
  },
  holding({ d, t, u, b, voice }) {
    stage(t, { focus: 441 })
    title('关节不动，为什么仍有负荷？')
    const k = b.work,
      s = midpoint(t, 0, voice[2] + 0.1) * k.z.end,
      a = k.pose(s),
      f = phase(t, voice[2] - 0.6, voice[2] + 0.5)
    const p = showBody(a, 471, 568, 29.4, -0.14 + 0.38 * u)
    const x = p(a.members[3].position)
    if (f < 1)
      ink(1 - f, () => {
        circle(...x, 24, orange, 3)
        circle(...x, 10, orange, 2)
      })
    timer(s, k.z.end, 103, 898, 665)
    ink(1 - f, () => {
      tag('只用喷口  /  固定关节', 944, 288, orange, 29)
      tx('P = τ · q̇', 943, 414, 79, paper, 600, 'left', serif)
      small('关节角速度为零，关节机械功率也为零', 945, 487, 33, pale)
      axisChart(1002, 617, 771, 232, {
        times: a.z.t,
        values: [a.z.util.map((v) => Math.max(...v))],
        min: 0,
        max: 5,
        labels: [0, 2.5, 5],
        colors: [orange],
        unit: '各时刻最高电机利用率   /   %',
        time: s,
      })
    })
    ink(f, () => {
      tag('按同一时长重新计算   /   18 s', 945, 310, teal, 30)
      ;[
        ['固定关节', 'work', pink],
        ['允许摆动', 'load', blue],
      ].forEach(([txt, k, c], i) => {
        const y = 461 + i * 185,
          N = d.winners[k].at_deadline_load * 100
        tx(txt, 945, y, 34, pale)
        num(N.toFixed(2) + '%', 1787, y + 4, 66, c, 'right')
        box(946, y + 37, 841, 17, rule)
        box(946, y + 37, (841 * N) / 4, 17, c)
      })
      tx('最高电机利用率下降约 34%', 945, 840, 40, teal, 620)
    })
  },
  strength({ d, t, voice }) {
    stage(t, { focus: 1455, stars: 0.45 })
    title('改变电机配比，瓶颈也会变')
    tag('十二轴    /    额定力矩之和固定', 101, 280, teal, 27)
    small('电机配比', 103, 383, 28)
    small('限制关节', 630, 383, 28, pale, 'right')
    small('最低峰值', 962, 383, 28, pale, 'right')
    ;[
      ['均分对照', 'equal', '右膝'],
      ['按关节分配', 'graded', '左髋屈伸'],
      ['增强肘与膝', 'distal', '右膝'],
    ].forEach(([n, k, id], i) => {
      const y = 478 + 127 * i,
        c = i === 1 ? teal : pale
      line([100, y - 62], [962, y - 62], rule, 1.5)
      tx(n, 105, y + 8, 34, c, 600)
      tx(id, 629, y + 8, 34, c, 600, 'right')
      const v = d.variants[k].find((x) => x.priority === 'load')
      num((v.peak_utilization * 100).toFixed(3) + '%', 962, y + 12, 49, c, 'right')
    })
    line([101, 817], [962, 817], rule)
    num('1,200  kN·m', 101, 907, 49, teal)
    small('十二个电机合计', 488, 903, 28, pale)
    const v = phase(t, voice[2] - 1, voice[2] + 0.4)
    ink(1 - v, () => {
      tag('单轴额定力矩   /   kN·m', 1162, 284, blue, 26)
      ;[
        ['肩', 90.47],
        ['肘', 55.88],
        ['髋', 126.39],
        ['膝', 110.42],
      ].forEach(([a, n], j) => {
        const y = 421 + 128 * j
        tx(a, 1162, y, 35, paper)
        box(1247, y - 22, (383 * n) / 130, 15, blue)
        num(n.toFixed(2), 1805, y, 37, paper, 'right')
      })
    })
    ink(v, () => {
      dial(1476, 570, 325, t * 0.039, 0.48)
      txc('独立的六轴极限试验', 1476, 403, 31, orange)
      num('180°  /  3 s', 1476, 502, 64, paper, 'center')
      num('514 MW', 1476, 644, 96, orange, 'center')
      txc('峰值正功率', 1476, 715, 31, paper)
      txc('结构与载荷安全性待验证', 1476, 788, 25, mute)
    })
  },
}
