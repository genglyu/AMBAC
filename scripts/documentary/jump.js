import { PI, draw3, clamp, lerp, phase, V } from './studio.js'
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
  dial,
  paper,
  teal,
  orange,
  blue,
  mute,
  pale,
  red,
  rule,
  names,
} from './draw.js'
import { onFloor, view, clock, val, row, caption, pct } from './ground.js'
const duo = ['rx78', 'zaku']
const winner = (d, group, vehicle = 'rx78', scenario = 'catch') =>
  d.stats[group].find((r) => r.vehicle === vehicle && r.case === scenario)
function two(m, d, name, scene, s, opts) {
  for (let i = 0; i < 2; i++) {
    const x = 490 + 925 * i,
      k = duo[i]
    const a = onFloor(m, k, name, s, {
      x,
      y: 535,
      span: 40,
      target: [0, 0, 9],
      clip: [x - 426, 268, 852, 515],
      ...opts,
    })
    scene(a, i, x, k)
  }
  line([953, 238], [953, 923], rule)
}
function bar(x, y, w, l, v, unit, end, c) {
  tx(l, x, y, 31, pale, 570)
  num(v.toFixed(2) + ' ' + unit, x + w, y + 1, 44, c, 'right')
  box(x, y + 33, w, 14, rule)
  box(x, y + 33, w * clamp(v / end), 14, c)
}
function arc(z, p) {
  let path = []
  for (let i = 0; i < z.com.length; i += 5) {
    if (z.t[i] >= z.summary.takeoff && z.t[i] <= z.summary.touchdown) path.push(p(z.com[i]))
  }
  poly(path, '#b4dff579', 2, [6, 6])
}
export const jumps = {
  fixed({ m, t, voice }) {
    stage(t, { focus: null, stars: 0.17 })
    title('锁住双腿，能靠喷口起飞吗？')
    const k = t < voice[2] ? 'earth_vent_1' : 'moon_vent_1'
    const earth = k.startsWith('earth')
    const s = 10 * pct(t, earth ? 0 : voice[2], earth ? voice[2] : voice[3] + 1)
    tag(earth ? '地球    /    1 g' : '月面    /    1.624 m/s²', 1423, 165, earth ? orange : blue, 28)
    two(
      m,
      null,
      k,
      ({ h, info }, i, x) => {
        caption(x, 258, names[i] + '    /    ' + (earth ? '保持接地' : '目标悬停 1 m'), paper, 32)

        num(
          earth ? info.ideal_ratio.toFixed(3) + ' ×' : Math.max(0, h).toFixed(2) + ' m',
          x - 183,
          839,
          47,
          earth ? orange : teal,
          'center',
        )
        caption(x - 183, 893, earth ? '理想推重比' : '脚底高度')
        num(
          earth ? info.trim_ratio.toFixed(3) + ' ×' : info.trim_m_s2.toFixed(2) + ' m/s²',
          x + 176,
          839,
          45,
          paper,
          'center',
        )
        caption(x + 176, 893, earth ? '配平推重比' : '配平上推加速度')
      },
      s,
      { axis: [-0.69, -1, 0.1], span: 42.7 },
    )
    if (t > voice[3]) caption(955, 943, '封闭全部脚底喷口时，两台在这个站姿下均无法离地。', orange, 25)
  },
  range({ m, t, d, voice }) {
    stage(t, { focus: 433, stars: 0.15 })
    title('地球跳远    /    同一条蹬伸曲线')
    const second = t >= voice[1] + 1.2
    const k = second ? 'earth_power' : 'earth_free'
    const a = view(m, 'rx78', k),
      r = a.summary
    const s = second
      ? clock(t, [
          [voice[1] + 1.2, 0],
          [voice[1] + 5, 1.6],
          [voice[2] + 2, 3.19],
          [voice[3] + 3, 7.5],
        ])
      : r.time * pct(t, 0, voice[1] + 1.2)
    const shot = onFloor(m, 'rx78', k, s, { target: [1.35, 0, 9.9], axis: [0.13, -1, 0.18], span: 38.6 })
    point(shot.p(shot.com), teal)
    tag(second ? '空中启用喷口' : '只用双腿', 102, 291, second ? teal : blue, 28)
    timer(s, r.time, 107, 907, 739)
    tag('高达    /    额定力矩 ×16    转速 ×4', 993, 290, pale, 28)
    bar(993, 418, 799, '只用双腿', view(m, 'rx78', 'earth_free').summary.range_m, 'm', 3, blue)
    bar(993, 571, 799, '双腿与喷口', view(m, 'rx78', 'earth_power').summary.range_m, 'm', 3, teal)
    readout('空中上推加速度', '1.60', 'm/s²', 993, 717, teal, 55)
    readout(
      '消耗推进剂',
      (view(m, 'rx78', 'earth_power').summary.fuel_kg * d.ratio).toFixed(2),
      'kg',
      1460,
      717,
      orange,
      55,
    )
    small('计量质心的空中水平位移。没有附加地效升力。', 990, 911, 26, pale)
  },
  lowjump({ m, t, voice, d, sec }) {
    stage(t, { focus: null, stars: 0.35 })
    title('月面跳远    /    落地以后还要站稳')
    const i = t < voice[2] ? 0 : t < voice[3] ? 1 : 2
    const n = ['moon_free', 'moon_half', 'moon_sprint'][i]
    const bounds = [0, voice[2], voice[3], sec]
    const f = clock(pct(t, bounds[i], bounds[i + 1]), [
      [0, 0],
      [0.13, 0.18],
      [0.77, 0.85],
      [0.94, 1],
      [1, 1],
    ])
    const s = f * view(m, 'rx78', n).summary.time
    tag(['只用腿', '空中修正与上推', '加快蹬伸并上推'][i], 1455, 169, teal, 29)
    two(
      m,
      d,
      n,
      ({ z, p, com, info }, j, x) => {
        arc(z, p)
        point(p(com), teal, 5)
        const c = info.passed ? teal : red
        caption(x, 256, names[j] + '    /    ' + (info.passed ? '落地稳定' : '未通过停稳检查'), c, 31)
        num(info.range_m.toFixed(2) + ' m', x - 185, 837, 47, c, 'center')
        caption(x - 185, 891, '空中水平位移')
        num((info.fuel_kg * d.ratio).toFixed(1) + ' kg', x + 185, 837, 47, paper, 'center')
        caption(x + 185, 891, '推进剂消耗')
      },
      s,
      {
        axis: [0.1, -1, 0.1],
        target: [
          [3.4, 0, 12.4],
          [6.7, 0, 16.2],
          [15.8, 0, 27.4],
        ][i],
        span: [57, 74, 123][i],
        floorX: 10,
      },
    )
  },
  runup({ m, t, u }) {
    stage(t, { focus: 488, stars: 0.14 })
    title('目标高度    /    两台高达叠起来')

    const s = clock(u, [
      [0, 0],
      [0.39, 0.01],
      [0.56, 0.056],
      [0.81, 0.142],
      [0.93, 0.232],
      [1, 0.49],
    ])
    const {
      p,
      com,
      a: q,
    } = onFloor(m, 'rx78', 'running', s, {
      axis: [0.22, -1, 0.19],
      target: [0.4, 0, 8.65 + Math.max(0, s - 0.143) * 23],
      span: 36,
    })
    const v = val(q, 'vz'),
      va = val(q, 'speed')
    const dirs = [Math.sqrt(Math.max(0, va * va - v * v)) * 0.59, 0, v * 0.285]
    arrow(p(com), p(com.map((n, i) => n + dirs[i])), orange, 6, 19)
    caption(487, 912, '助跑末段    /    高达    /    慢放', pale, 28)
    readout('障碍高度', '36.0', 'm', 980, 290, teal, 69)
    readout('入场水平速度', '6.0', 'm/s', 1420, 290, paper, 69)
    row('经过时间', s.toFixed(3) + ' s', 980, 532, 809, pale)
    row('质心竖直速度', v.toFixed(2) + ' m/s', 980, 654, 809, orange)
    row(
      '双脚支撑力',
      (val(q, 'reaction').reduce((a, b) => a + b, 0) * 0.001).toFixed(2) + ' MN',
      980,
      776,
      809,
      teal,
    )
    small('起点是最后一步两脚触地，未计算之前的助跑。', 975, 915, 27, mute)
  },
  wall({ m, d, t, u }) {
    stage(t, { focus: null, stars: 0.33 })
    title('足底最高点和越障净空是两回事')
    const s = clock(u, [
      [0, 0.1],
      [0.31, 2.26],
      [0.42, 2.75],
      [0.53, 3.21],
      [0.7, 3.73],
      [0.94, 6.37],
      [1, 9.2],
    ])
    const zoom = phase(u, 0.29, 0.42) * (1 - phase(u, 0.72, 0.82))
    tag('地球重力    /    障碍厚 1 m', 1408, 167, blue, 27)
    two(
      m,
      d,
      'running',
      ({ z, p, com }, i, x, k) => {
        const r = winner(d, 'bound', k, 'running')
        if (!zoom) {
          arc(z, p)
          point(p(com), teal, 5)
        }
        caption(x, 256, names[i] + '    /    水平跨越  ' + r.range_m.toFixed(2) + ' m', paper, 32)
        num(r.apex_sole_m.toFixed(2) + ' m', x - 187, 849, 46, pale, 'center')
        caption(x - 187, 909, '足底最高点')
        num(r.wall_margin_m.toFixed(2) + ' m', x + 186, 849, 49, teal, 'center')
        caption(x + 186, 909, '最小净空')
      },
      s,
      {
        wall: true,
        axis: [0.045, -1, 0.035],
        target: [19.2, 0, lerp(27.1, 40.6, zoom)],
        span: lerp(125, 32, zoom),
        floorX: 20,
      },
    )
  },
  pulse({ m, d, t, u }) {
    stage(t, { focus: 404, stars: 0.18 })
    title('越过 36 米，代价有多大？')
    const s =
      u < 0.46
        ? clock(u, [
            [0, 0.038],
            [0.32, 0.141],
            [0.46, 0.235],
          ])
        : clock(u, [
            [0.46, 6.15],
            [0.76, 6.363],
            [1, 7.1],
          ])
    const tr = view(m, 'rx78', 'running'),
      pos = tr.com[tr.t.findIndex((v) => v >= s)]
    const r = winner(d, 'bound', 'rx78', 'running')
    const shoot = onFloor(m, 'rx78', 'running', s, {
      axis: [0.19, -1, 0.09],
      x: 389,
      target: [pos[0], 0, pos[2] - 2.65],
      span: 27.9,
      clip: [72, 231, 658, 621],
      floorX: 19,
      mechanics: true,
    })

    for (let i = 0; i < 3; i++) {
      const frame = shoot.a.frames.get(['thigh_r', 'shin_r', 'foot_r'][i])
      const pt = V([0, 0, 0])
        .applyMatrix4(frame)
        .applyQuaternion(shoot.a.hull.quaternion)
        .add(shoot.a.hull.position)
      const xy = shoot.p(pt)
      if (xy[1] > 231 && xy[1] < 850) point(xy, [teal, blue, orange][i], 7)
    }
    caption(393, 909, '高达  /  ' + (s < 1 ? '起跳' : '着陆') + '段慢放', pale, 28)
    const xs = [818, 1266, 1780]
    ;['右腿屈伸', '力矩  MN·m', '转速  °/s'].forEach((l, i) =>
      small(l, xs[i], 315, 28, pale, i ? 'right' : 'left'),
    )
    ;[14, 17, 19].forEach((j, i) => {
      const a = r.joints[j],
        y = 423 + i * 102
      tx(['髋', '膝', '踝'][i], 825, y, 37, [teal, blue, orange][i], 650)
      num(
        (a.peak_Nm / 1e6).toFixed(1) + ' / ' + (a.limit_Nm / 1e6).toFixed(0),
        1265,
        y,
        43,
        paper,
        'right',
      )
      num(a.peak_deg_s.toFixed(0) + ' / ' + a.rated_deg_s.toFixed(0), 1781, y, 43, paper, 'right')
      line([823, y + 32], [1786, y + 32], rule)
    })
    small('实测峰值  /  试验上限', 820, 716, 28, mute)
    readout('蹬地峰值与自重之比', r.takeoff_reaction_g.toFixed(1), '×', 822, 814, orange, 61)
    readout('关节峰值正功率', r.peak_sum_MW.toFixed(0), 'MW', 1395, 814, teal, 61)
  },
  store({ m, d, t, u }) {
    stage(t, { focus: 437, stars: 0.14 })
    title('多蹲八度，还是多等三秒？')
    const s = clock(u, [
      [0, 0.32],
      [0.3, 1.79],
      [0.48, 2.44],
      [0.67, 2.799],
      [0.9, 2.915],
      [1, 3.04],
    ])
    const deep = winner(d, 'crouch'),
      shallow = winner(d, 'crouch', 'rx78', 'shallower')
    const { a } = onFloor(m, 'rx78', 'catch', s, {
      axis: [0.18, -1, 0.19],
      target: [0, 0, 8.9],
      span: 35.9,
    })
    caption(
      501,
      905,
      '高达   /   当前屈膝角  ' + ((val(a, 'q')[11] * 180) / PI).toFixed(1) + '°',
      pale,
      31,
    )
    tag('蹬地峰值与自重之比', 988, 272, pale, 29)
    bar(990, 381, 809, '屈膝 91°', shallow.kick_g, '×', 65, orange)
    bar(990, 522, 809, '屈膝 99°', deep.kick_g, '×', 65, teal)
    tag('同一动作    /    质心离地后上升高度', 989, 677, pale, 28)
    ;['now', 'catch', 'wait'].forEach((key, i) => {
      const r = winner(d, 'crouch', 'rx78', key),
        x = 1092 + i * 286
      num(r.rise.toFixed(2) + ' m', x, 792, 45, teal, 'center')
      caption(x, 855, '停留  ' + r.settings.hold + ' s', mute, 28)
    })
    small('此处先假定能量充足，随后单列储能需求。', 990, 931, 25, pale)
  },
  charge({ d, t, voice }) {
    stage(t, { focus: null, stars: 0.23, grid: true })
    title('靠低位停留，能攒够起跳的能量吗？')
    const r = winner(d, 'crouch', 'rx78', 'wait')
    const left = 104,
      width = 1067
    tag('高达    /    关节侧机械能', left, 308, teal, 29)
    const cap = r.buffer_required_MJ,
      gen = r.start_generator_MW
    const v0 = r.ready_MJ - r.hold_charge_MJ
    const f = clamp((t - voice[2] + 0.9) / 5.6)
    const v1 = f * r.hold_charge_MJ
    num((v0 + v1).toFixed(2) + ' MJ', left, 453, 75, teal)
    num('/ ' + cap.toFixed(2) + ' MJ', left + width, 453, 63, paper, 'right')
    box(left, 503, width, 83, rule, 5)
    box(left, 503, (width * v0) / cap, 83, blue)
    box(left + (width * v0) / cap, 503, (width * v1) / cap, 83, teal)
    for (let j = 1; j <= 10; j++)
      line([left + (width * j) / 10, 501], [left + (width * j) / 10, 589], '#0e1f31', 3)
    ;[
      ['下蹲期间净储能', v0, blue],
      ['低位停留 3 s', r.hold_charge_MJ, teal],
      ['仍需预先储备', cap - r.ready_MJ, orange],
    ].forEach(([l, v, c], i) => {
      const y = 683 + i * 92
      box(left, y - 26, 21, 21, c)
      tx(l, left + 43, y, 30, pale, 560)
      num(v.toFixed(2) + ' MJ', left + width, y, 39, c, 'right')
    })
    line([1263, 274], [1263, 862], rule)
    readout('参考发电功率', gen.toFixed(2), 'MW', 1340, 351, blue, 65)
    readout('所需峰值放电功率', r.buffer_peak_MW.toFixed(0), 'MW', 1340, 575, orange, 65)
    small('回收系数 60%    /    理想母线', 1341, 804, 26, pale)
    small('不含喷流功率与其他用电', 1341, 858, 26, mute)
  },
  apex({ m, t, u }) {
    stage(t, { focus: null, stars: 0.65 })
    title('最高点附近，给四肢 1.55 秒')
    tag('两台机体    /    目标偏航 10°', 1356, 165, blue, 28)
    const prog = clock(u, [
      [0, -0.63],
      [0.19, 0],
      [0.645, 1],
      [0.79, 1.12],
      [0.94, 1.79],
      [1, 1.965],
    ])
    for (let i = 0; i < 2; i++) {
      const k = duo[i],
        z = view(m, k, 'catch'),
        r = z.summary,
        x = 495 + 923 * i
      const start = z.t.findIndex((tt, j) => tt > r.takeoff + 1 && z.u[j].every((f) => f === 0))
      const s = z.t[start] + 1.55 * prog
      const a = m[k].pose('study', 'catch', s),
        angle = val(a, 'yaw'),
        f = z.u[a.i].reduce((a, b) => a + b, 0)
      const c = f > 0.001 ? orange : teal
      dial(x, 521, 254, t * 0.054, 0.32)
      draw3(a.object, {
        x,
        y: 522,
        span: 38,
        target: [0, 0, -0.8],
        axis: [0.66, -0.36, 0.95],
        clip: [x - 394, 269, 788, 498],
      })
      caption(x, 247, names[i] + '    /    ' + (f > 0.001 ? '喷口调节' : '全部喷口关闭'), c, 32)
      num(angle.toFixed(2) + '°', x - 179, 830, 49, paper, 'center')
      caption(x - 179, 893, '实时偏航角', pale)
      num(f.toFixed(1) + ' kN', x + 175, 830, 47, c, 'center')
      caption(x + 175, 893, '各喷口推力之和', pale)
    }
    line([961, 254], [961, 909], rule)
  },
  brake({ m, d, t, voice }) {
    stage(t, { focus: 450, stars: 0.17 })
    title('喷口负责减轻冲击，双腿负责停稳')
    const phase1 = t < voice[1] + 1.5
    const k = phase1 ? 'coast' : 'catch',
      a = view(m, 'rx78', k),
      r = a.summary
    const A = winner(d, 'crouch', 'rx78', 'coast'),
      B = winner(d, 'crouch')
    const x = phase1 ? pct(t, 0, voice[1] + 1.5) : pct(t, voice[1] + 1.5, voice[3] + 4.2)
    const s =
      r.touchdown +
      clock(x, [
        [0, -1.77],
        [0.42, -0.3],
        [0.62, 0.0],
        [0.84, 0.102],
        [1, 2.03],
      ])
    const here = a.com[a.t.findIndex((v) => v >= s)]
    onFloor(m, 'rx78', k, s, {
      axis: [0.45, -1, 0.125],
      span: 38,
      target: [0, 0, Math.max(8.5, here[2] - 0.36)],
    })
    caption(
      497,
      903,
      phase1 ? '下降段滑行    /    高达' : '下降时再开喷口    /    高达',
      phase1 ? orange : teal,
      29,
    )
    const xs = [960, 1477, 1800]
    ;['高达', '关闭', '制动与修正'].forEach((v, i) =>
      small(v, xs[i], 312, 30, [pale, orange, teal][i], i ? 'right' : 'left'),
    )
    ;[
      ['触地速度  m/s', 'contact_speed_m_s'],
      ['关节吸收功  MJ', 'descent_absorbed_MJ'],
      ['落地峰值  倍自重', 'landing_g'],
      ['下降耗剂  kg', 'landing_kg'],
    ].forEach(([n, k], i) => {
      const y = 422 + i * 113
      tx(n, 959, y, 30, pale, 560)
      num(A[k].toFixed(2), xs[1], y + 3, 45, orange, 'right')
      num(B[k].toFixed(2), xs[2], y + 3, 45, teal, 'right')
      line([959, y + 37], [1803, y + 37], rule)
    })
    small('两台机体的着陆吸收功均降低约 15%。', 958, 864, 29, teal)
    small('接触峰值随步长变化，表中为 0.05 ms 复算值。', 958, 925, 26, mute)
  },
  reach({ m, d, t, u }) {
    stage(t, { focus: 439, stars: 0.13 })
    title('触地计划提前 8 毫秒，双腿多出约 20 厘米行程')
    const a = view(m, 'rx78', 'reach'),
      b = view(m, 'rx78', 'catch')
    const offset = clock(u, [
      [0, -350],
      [0.16, -76],
      [0.38, -18],
      [0.48, 0],
      [0.732, 101],
      [0.84, 160],
      [1, 1803],
    ])
    const s = a.summary.touchdown + 0.001 * offset
    const q = onFloor(m, 'rx78', 'reach', s, {
      axis: [0.29, -1, 0.19],
      span: 36,
      target: [0, 0, 9 + Math.max(0, -0.024 * offset - 1)],
    })
    caption(484, 886, '高达   /   屈膝 ' + ((val(q.a, 'q')[11] * 180) / PI).toFixed(1) + '°', teal, 30)
    const x = 977,
      w = 827
    small('支撑力与自重之比   /   高达   /   10 毫秒滑动平均', x, 264, 29, pale)
    axisChart(x + 45, 375, w - 45, 217, {
      times: a.window.map((_, i) => 0.5 * i - 20),
      values: [b.window, a.window],
      names: ['原缓冲曲线', '提前触地并分散负荷'],
      min: 0,
      max: 51,
      labels: [0, 15, 30, 45],
      colors: [orange, teal],
      time: offset,
      xticks: 0,
    })
    for (let i of [0, 40, 80, 120, 160])
      num(
        i + (i === 160 ? ' ms' : ''),
        x + 45 + ((w - 45) * (i + 20)) / 180,
        629,
        24,
        mute,
        i === 160 ? 'right' : 'center',
      )
    small('各自首次接触为零点', x, 681, 25, mute)
    small('瞬时峰值   /   倍自重', x, 748, 27, pale)
    for (const [i, k] of duo.entries()) {
      const old = winner(d, 'crouch', k),
        newer = winner(d, 'flare', k, 'reach')
      const y = 816 + 79 * i
      tx(names[i], x, y, 33, paper, 550)
      num(old.landing_g.toFixed(2), x + 478, y, 43, orange, 'right')
      arrow([x + 521, y - 14], [x + 627, y - 14], mute, 3, 14)
      num(newer.landing_g.toFixed(2), x + w, y, 43, teal, 'right')
    }
  },
  retime({ m, d, t, u }) {
    stage(t, { focus: 460, stars: 0.18 })
    title('如果下降推力少了 10%')
    const measured = u >= 0.646
    const label = measured ? 'retime10' : 'fixed10'
    const z = view(m, 'rx78', label),
      r = z.summary
    const elapsed = measured
      ? clock(u, [
          [0.646, -68],
          [0.752, -20],
          [0.85, 70],
          [0.92, 180],
          [1, 2213],
        ])
      : clock(u, [
          [0, -940],
          [0.23, -68],
          [0.34, -66],
          [0.48, -17],
          [0.55, 8],
          [0.64, 250],
        ])
    const a = onFloor(m, 'rx78', label, r.planned_contact_s + 0.001 * elapsed, {
      axis: [0.16, -1, 0.1],
      span: 39,
      target: [0, 0, 8.8 + Math.max(0, -0.023 * elapsed - 1.5)],
    })
    const x = 938,
      w = 875
    const c = measured ? teal : orange
    caption(478, 887, '高达  /  ' + (measured ? '关阀后重新计算' : '沿用原定腿部动作'), c, 29)
    tag('同一推力偏差    /    两组均有姿态反馈', x, 271, pale, 26)
    readout('相对计划触地时刻', (elapsed > 0 ? '+' : '') + Math.round(elapsed), 'ms', x, 385, c, 60)
    readout('质心竖直速率', Math.abs(val(a.a, 'vz')).toFixed(2), 'm/s', x + 477, 385, paper, 60)
    const p = [x + 530, x + w]
    small('足部水平位移', x, 592, 29, pale)
    small('原计划', p[0], 592, 29, orange, 'right')
    small('重新计算', p[1], 592, 29, measured ? teal : mute, 'right')
    for (const [i, k] of duo.entries()) {
      const b = winner(d, 'flare', k, 'fixed10'),
        a = winner(d, 'flare', k, 'retime10'),
        y = 682 + i * 94
      line([x, y + 25], [x + w, y + 25], rule)
      tx(names[i], x, y, 32, paper, 530)
      num((100 * b.landing_drift_m).toFixed(1) + ' cm', p[0], y, 41, orange, 'right')
      num(
        measured ? (100 * a.landing_drift_m).toFixed(1) + ' cm' : '—',
        p[1],
        y,
        41,
        measured ? teal : mute,
        'right',
      )
    }
    small('验收上限 10 cm   /   关阀时读取质心高度与竖直速度', x, 897, 28, measured ? teal : pale)
  },
}
