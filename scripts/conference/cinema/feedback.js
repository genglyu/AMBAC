import { stamp } from './ink.js'
import {
  save,
  back,
  path,
  line,
  g,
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
  tau,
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
  degrees,
  zh,
  glow,
} from './ink.js'
import {
  at,
  readAt,
  draw,
  halfLine,
  reticle,
  V,
  sampleAt,
  file,
  rigs,
  fitted,
  readout,
  scaleRuler,
  id,
  optics,
} from './view.js'
import { plot, bar, key } from './chart.js'
const craft = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
const obs = (k) => file('new/observed-' + k + '.json')
const read = (k) => file('measure/' + k + '.json')
const tagPose = (name, time, meta = false) => ({
  key: 'ball',
  which: 'observed-' + name,
  mechanics: meta,
  time,
})
export async function transfer(c, t) {
  const data = await read('transfer')
  const order = ['legacy', 'ports', 'replay', 'ordinary', 'resolved']
  const labels = ['原模型', '只换喷口布局', '再换关节轴与惯量', '按新模型重解', '重解时约束间距']
  const stages = [0, 1.9, 8, 13.95, 17.61],
    stage = stages.filter((a) => t >= a).length - 1
  const matrix = order.map((method) =>
    craft.map((k) =>
      data.results
        .filter((v) => v.key === k && v.method === method)
        .sort((a, b) => a.angle - b.angle || a.direction - b.direction),
    ),
  )
  const cols = [sea, gold, fire, muted]
  const code = (r) =>
    r.ok ? 0 : r.reason.startsWith('Terminal') ? 1 : r.reason.startsWith('forward') ? 2 : 3
  const x = 81,
    y = 240
  tag('同一批目标', x, 166, pale)
  for (let [i, title] of ['通过', '终点偏差', '前向拒绝', '规划无解'].entries())
    key(880 + 240 * i, 168, title, cols[i], 27)
  for (let j = 0; j < 5; j++) txt(rigs[craft[j]].name, 535 + 251 * j, y + 25, 28, pale, 600, 'center')
  txt('通过', 1775, y + 25, 27, pale, 600, 'center')
  for (let i = 0; i < 5; i++) {
    let yy = y + 113 + i * 102,
      show = phase(t, stages[i], stages[i] + 1.7)
    if (i === stage) filled(60, yy - 46, 1792, 92, color(blue, 0.1))
    save(0.22 + 0.78 * show)
    txt(labels[i], x, yy, 30, i === stage ? white : pale, i === stage ? 700 : 500)
    const row = matrix[i]
    for (let j = 0; j < 5; j++)
      for (let h = 0; h < 27; h++) {
        const xx = 435 + 251 * j + 23 * (h % 9),
          top = yy - 32 + 23 * Math.floor(h / 9)
        const cell = row[j][h]
        filled(xx, top, 19, 19, h + j * 27 < 135 * show ? cols[code(cell)] : '#293b4b')
      }
    if (show > 0.92)
      num(row.flat().filter((r) => r.ok).length, 1821, yy, 48, i === 2 ? fire : sea, 'right', 700)
    back()
  }
  line(73, 826, 1836, 826, color(grey, 0.39))
  const counts = cols.map((_, i) => matrix[stage].flat().filter((r) => code(r) === i).length)
  const extra = [
    '原关节参考',
    '原关节参考，喷口关闭',
    '终点偏差 ' + counts[1] + '  ·  前向拒绝 ' + counts[2],
    '还剩 21 个任务，其中 20 个来自吉翁号',
    '可转到且停稳  ·  此处不限制 18 秒',
  ][stage]
  txt('每机 26 次 1° 及 1 次 30° 转姿', 80, 902, 29, pale, 500)
  txt(extra, 1824, 903, 31, stage === 2 ? fire : white, 600, 'right')
  header(c, '构型迁移  /  纯肢体  /  135 个目标')
}
function linkPoint(a, l, name, offset) {
  return l.project(
    V(offset).applyMatrix4(a.frames.get(name)).applyQuaternion(a.hull.quaternion).add(a.hull.position),
  )
}
export async function survey(c, t) {
  const z = await obs('refit')
  const data = z.evidence,
    e = z.summary.estimate
  const dt = clamp((t - 8.24) * 0.02, 0, 0.24)
  const turn = phase(t, 1.5, 7.4)
  const late = t > 19.16
  const current = Math.min(5, Math.floor(dt / 0.04))
  await draw(tagPose('refit', dt, t > 4.13), {
    x: 38,
    y: 166,
    w: 775,
    h: 503,
    ortho: true,
    axis: [0.3, 1, 0.44],
    turn: -turn * 0.77,
    span: 21.5,
    target: [5, 0, -0.22],
    halo: blue,
    haze: 0.13,
    after(a, l) {
      const [x, y] = linkPoint(a, l, 'fore_l', [4.4, 0, 0])
      circ(x, y, 25, color(fire, 0.31))
      reticle(x, y, fire, 22)
      line(x, y - 22, x, y - 114, fire, 2)
      txt('左前臂', x, y - 150, 28, fire, 700, 'center', 190, zh, 6)
    },
  })
  id('ball', 80, 165)
  halfLine(830, 152, 769)
  tag('试探', 81, 723, sea)
  mono(format(dt * 1000, 0) + ' ms', 746, 727, 37, sea, 'right', 700)
  for (let j = 0; j < 6; j++) {
    const col = j === 5 ? gold : sea,
      xx = 83 + 112 * j
    filled(xx, 785, 103, 19, color(col, 0.16))
    filled(xx, 785, 103 * clamp((dt - j * 0.04) / 0.04), 19, col)
    mono(j + 1, xx + 51, 840, 26, j === current ? white : grey, 'center')
  }
  txt('前五拍估计', 84, 910, 26, sea, 500)
  txt('最后一拍复核', 744, 910, 26, gold, 500, 'right')
  const graph = plot(976, 229, 803, 197, [0.5, 6.5], [-15, 15], {
    yt: [-15, 0, 15],
    xt: [1, 2, 3, 4, 5, 6],
    ylabel: '力矩切换时的加速度差  /  (mm/s²)',
  })
  for (let [j, s] of ['前', '左', '上'].entries()) key(1459 + j * 116, 189, s, [sea, blue, fire][j], 24)
  filled(graph.X(5.5), graph.y, graph.w / 6, graph.h, color(gold, 0.09))
  for (let i = 0; i < 6; i++)
    for (let j = 0; j < 3; j++) {
      let x = graph.X(i + 1) + (j - 1) * 25,
        y0 = graph.Y(0),
        val = 1000 * data.jump[i][j]
      const y = graph.Y(val * phase(t, 8.24 + 2 * i, 8.48 + 2 * i))
      filled(x - 10, Math.min(y0, y), 20, Math.abs(y - y0), [sea, blue, fire][j])
    }
  const q = plot(976, 565, 803, 180, [0, 240], [-1, 60], {
    yt: [0, 20, 40, 60],
    xt: [0, 40, 80, 120, 160, 200, '240'].map((v) => [Number(v), +v === 240 ? '240 ms' : v]),
    ylabel: '空间观测的肘关节角   /   10⁻³ °',
  })
  key(1458, 525, '左肘', sea, 24)
  key(1631, 525, '右肘', blue, 24)
  filled(q.X(200), q.y, q.w / 6, q.h, color(gold, 0.09))
  const xs = data.t.map((v) => v * 1000)
  for (let [i, index] of [2, 5].entries()) {
    const ys = data.q.map((v) => degrees(v[index]) * 1000)
    const col = i ? blue : sea
    q.draw(xs, ys, col, dt * 1000, { fade: 0, width: 3, dash: i ? [6, 6] : [] })
    for (let j = 0; j < xs.length && xs[j] < dt * 1000 + 0.0001; j++) circ(q.X(xs[j]), q.Y(ys[j]), 3.5, col)
  }
  if (late) {
    save(phase(t, 19.45, 20.3))
    readout(927, 852, 392, '估计损失', format(e.loss_fraction * 100, 3) + '%', sea)
    save(phase(t, 20.4, 21.2))
    readout(1415, 852, 399, '仿真设定', format(z.summary.scene.loss.fraction * 100, 3) + '%', gold)
    txt(
      '留出加速度残差   ' +
        format(1000 * e.held_out_accel_m_s2, 3) +
        '   <   ' +
        format(1000 * e.threshold_m_s2, 3) +
        ' mm/s²',
      925,
      920,
      29,
      pale,
      500,
    )
    back()
    back()
  } else {
    txt('损失比例  ·  等待观测', 921, 881, 30, grey, 500)
  }
  header(
    c,
    t < 8.24
      ? '左前臂局部缺损  /  质量未知'
      : dt < 0.24
        ? '仿真传感器  /  0.02×'
        : '试探时长 240 ms  /  结果复核',
  )
}
export async function mind(c, t) {
  const z = await obs('refit'),
    servo = z.control
  const real = t >= 17.42
  const T = z.summary.time
  const dt = real ? clamp(t - 17.42 + 0.28, 0.28, T) : 0.24
  const col = real ? sea : blue
  if (real) {
    await fitted(
      tagPose('refit', dt),
      { x: 30, y: 178, w: 816, h: 600, axis: [0.69, 1, 0.35], halo: sea },
      T,
      18,
      0.93,
    )
  } else {
    // A view of the estimated joint tree, no planned state is treated as a measurement.
    await draw(tagPose('refit', dt, true), {
      x: 30,
      y: 182,
      w: 818,
      h: 602,
      ortho: true,
      target: [5, 0, -0.4],
      span: 22,
      axis: [0.4, 1, 0.27],
      turn: -phase(t, 0.2, 14.6) * 1.25,
      halo: blue,
      haze: 0.14,
    })
  }
  halfLine(863, 161, 738)
  tag(real ? '执行仿真  /  原速' : '试探末姿  /  关节分组', 81, 168, col)
  if (!real) {
    let row = z.summary.shape
    const stages = [1.15, 6.73, 8.92, 10.43]
    txt('取回路径，结合估计的质量修正', 957, 200, 34, white, 700)
    txt('轮次', 958, 305, 27, grey)
    txt('预测角差', 1434, 305, 27, grey, 500, 'right')
    txt('规划间隙缺口', 1798, 305, 27, grey, 500, 'right')
    for (let [i, v] of row.entries()) {
      const y = 403 + i * 100,
        lit = phase(t, stages[i], stages[i] + 0.55)
      save(lit)
      line(953, y - 50, 1817, y - 50, color(grey, 0.37), 1.5)
      txt(i === 0 ? '初始' : String(i), 958, y, 28, pale)
      mono(format(v.error_deg, 5) + '°', 1434, y, 33, i === row.length - 1 ? sea : white, 'right', 600)
      const gap = v.gap_deficit_m * 1000
      mono(format(gap, 2) + ' mm', 1798, y, 33, gap > 0.5 ? fire : pale, 'right', 600)
      back()
    }
    save(phase(t, 11.62, 12.57))
    tag('在估计模型上试走', 952, 825, blue)
    txt('通过', 1796, 825, 35, sea, 700, 'right')
    back()
    save(phase(t, 14.6, 15.5))
    txt('建议已生成   ·   等待新观测', 955, 901, 32, gold, 600)
    back()
    txt('每次修正都保留原目标', 77, 833, 29, pale)
    num('30°', 786, 833, 50, blue, 'right')
    txt('要求规划间隙', 77, 909, 27, pale)
    mono('18 mm', 788, 909, 34, pale, 'right', 700)
  } else {
    const tick = sampleAt(dt, servo.t),
      i = tick[2] === 1 ? tick[1] : tick[0]
    const co = dt >= T - 1e-6,
      theme = co ? grey : sea
    mono(stamp(dt), 779, 169, 34, white, 'right', 700)
    readout(77, 833, 704, '离目标', format(atTime(z, dt), 4) + '°', sea)
    band(81, 904, 702, dt, T, sea)
    tag(co ? '执行结束  /  已撤力' : '新观测  →  局部反馈  →  平台写入', 939, 187, theme)
    readout(939, 283, 415, '本拍光学帧数', co ? '—' : servo.samples[i], pale)
    readout(1443, 283, 375, '控制周期', '40 ms', pale)
    txt('关节', 941, 380, 27, grey)
    txt('观测角度', 1362, 380, 27, grey, 500, 'right')
    txt('下发力矩   /   kN·m', 1786, 380, 27, grey, 500, 'right')
    for (let [j, n] of ['左肩俯仰', '左肩外展', '左肘', '右肩俯仰', '右肩外展', '右肘'].entries()) {
      const y = 465 + j * 72,
        m = co ? 0 : servo.command_Nm[i][j] * 0.001
      txt(n, 944, y, 27, pale)
      mono(co ? '—' : format(degrees(servo.joint_rad[i][j]), 2) + '°', 1363, y, 31, white, 'right')
      line(1438, y, 1632, y, color(grey, 0.21), 11)
      line(1535, y - 15, 1535, y + 15, pale, 1.5)
      line(1535, y, 1535 + (95 * m) / 62, y, m >= 0 ? sea : gold, 9)
      mono(format(m, 2), 1813, y, 29, m < 0 ? gold : theme, 'right')
    }
    txt('跟踪指令', 942, 917, 27, grey)
    num(i + 1 + ' / ' + servo.t.length, 1815, 916, 39, theme, 'right')
  }
  header(c, real ? '铁球  /  一拍一条指令' : '织翎  /  AMBAC 转姿技能')
}
function atTime(z, t) {
  return readAt(z, 'error', t)
}

const gapSize = (v, precision = 2) => (v > 99.995 ? '≥ 100 mm' : format(v, precision) + ' mm')
function cropped(z, left, right, field) {
  const a = Math.max(0, sampleAt(left, z.t)[0]),
    b = sampleAt(right, z.t)[1] + 1
  return [z.t.slice(a, b), z[field].slice(a, b)]
}
export async function contact(c, t) {
  const both = t >= 14.9
  const time = both
    ? clamp(4.34 + (t - 14.9) * 0.126, 4.34, 5.34)
    : clamp(4.34 + (t - 0.47) * 0.0815, 4.34, 5.34)
  const k = both ? 'guard' : 'unsafe',
    col = both ? sea : fire
  const p = await obs(k)
  const witness = p.summary.witness
  const { a } = await draw(
    { ...tagPose(k, time, true), fixed: true, at: [0, 0, 0] },
    {
      x: 27,
      y: 152,
      w: 835,
      h: 608,
      axis: [0.72, 1, 0.32],
      target: [5.7, 0, 2.5],
      span: 23,
      ortho: true,
      halo: col,
      haze: 0.09,
      after(a, l) {
        const [x, y] = l.project(witness.point)
        circ(x, y, 43, color(col, 0.14))
        reticle(x, y, col, 35)
        line(x + 19, y - 39, x + 112, y - 110, col, 2)
        txt('左前臂', x + 125, y - 121, 28, col, 700, 'left', 162, zh, 5)
      },
    },
  )
  tag(both ? '改用末端避碰反馈' : '未启用末端避碰反馈', 72, 168, col)
  mono(stamp(time, 3), 818, 171, 34, white, 'right', 700)
  readout(78, 801, 715, '离目标', format(at(a, 'error'), 5) + '°', pale)
  readout(78, 879, 715, '最近间隙', gapSize(at(a, 'clearance')), at(a, 'clearance') > 0 ? sea : fire)
  halfLine(883, 155, 782)
  const q = plot(1062, 310, 713, 342, [4.34, 5.34], [-15, 30], {
    xt: [4.4, 4.6, 4.8, 5, 5.2],
    yt: [-10, 0, 10, 20, 30],
    xlabel: '仿真时间  /  s',
    ylabel: '前臂与机身的最小间隙  /  mm',
  })
  filled(q.l, q.Y(0), q.w, q.b - q.Y(0), color(fire, 0.1))
  key(997, 168, '无末端避碰', fire)
  if (both) key(1444, 168, '启用避碰', sea)
  q.guide(time)
  const old = await obs('unsafe')
  q.draw(...cropped(old, 4.34, 5.34, 'clearance'), fire, both ? 5.34 : time, {
    fade: 0,
    dash: both ? [5, 6] : [],
    dot: !both,
  })
  if (both) q.draw(...cropped(p, 4.34, 5.34, 'clearance'), sea, time, { fade: 0 })
  line(q.X(4.52), q.y, q.X(4.52), q.b, color(pale, 0.85), 2, [8, 6])
  txt('开始微调', q.X(4.52) + 17, q.Y(26.5), 24, pale, 500)
  line(q.l, q.Y(0), q.r, q.Y(0), white, 2)
  txt('重叠', q.l + 18, q.Y(-9), 25, fire, 700)
  if (time > 5.06 || both) {
    readout(995, 804, 775, '未避碰  /  全程最小间隙', gapSize(old.summary.witness.gap_mm), fire)
    if (both) readout(995, 885, 775, '启用避碰  /  全程最小间隙', gapSize(witness.gap_mm), sea)
    else txt('终姿角差合格，接触检查失败', 995, 891, 30, fire, 600)
  }
  header(c, '铁球  /  机身坐标系  /  ' + (both ? '0.126×' : '0.0815×'))
}

function scorePair(x, y, w, title, r, max, col, amount = 1) {
  tag(title, x, y, col)
  num(r.success + ' / ' + max, x + w, y + 3, 43, col, 'right', 700)
  bar(x, y + 57, w, 19, r.success * amount, max, col)
  filled(x, y + 57, ((r.within_18s * amount) / max) * w, 19, white)
  readout(x, y + 129, w, '其中 18 秒内', String(r.within_18s), white)
}
export async function practice(c, t) {
  const demo = t < 15.3
  const s = demo ? clamp((t - 0.46) * 6.8, 0, 88.48) : clamp(64 + (t - 15.3), 0, 88.48)
  const z = await obs('single')
  const { a } = await fitted(
    { key: 'zeong', which: 'observed-single', time: s, mechanics: true },
    {
      x: 44,
      y: 157,
      w: 831,
      h: 601,
      axis: demo ? [1, 0.09, 0.25] : [-0.1, -1, 0.26],
      halo: blue,
      haze: 0.135,
      dial: [760, 509, 41],
    },
    88.48,
    50,
    0.87,
  )
  tag('吉翁号  /  缺左臂', 75, 164, blue)
  mono(stamp(s), 816, 168, 34, white, 'right', 700)
  readout(76, 786, 745, '离目标', format(at(a, 'error')) + '°', blue)
  scaleRuler(89, 890, 723, 90, [{ value: s, c: s < 18 ? sea : gold }], {
    step: 1,
    main: 15,
    mark: [18, '18 秒'],
  })
  halfLine(899, 145, 746)
  if (demo) {
    const plotArea = plot(1063, 303, 729, 380, [0, 90], [0, 36], {
      xt: [0, 15, 30, 45, 60, 75, 90],
      yt: [0, 10, 20, 30],
      xlabel: '仿真时间  /  s',
      ylabel: '离目标角差  /  °',
    })
    const p = plotArea
    tag('单臂  /  躯干质量再减少 10%', 984, 165)
    filled(p.X(18), p.y, p.r - p.X(18), p.h, color(gold, 0.065))
    line(p.X(18), p.y, p.X(18), p.b, gold, 2.6)
    txt('超过时限', p.X(18) + 17, p.y + 31, 25, gold, 500)
    p.draw(z.t, z.error, blue, s)
    txt('用时', 987, 843, 30, pale, 500)
    save(phase(t, 10.71, 12.24))
    num('88.48 s', 1788, 836, 64, gold, 'right')
    back()
    txt('无驱动滑行 2 秒另计', 987, 914, 26, grey)
  } else {
    const records = (await read('optical')).studies.directions.factors
    tag('换目标轴  /  五机共 80 项', 990, 169, white)
    scorePair(994, 316, 788, '原有路径修正', records.repair, 80, blue, phase(t, 15.55, 17.25))
    scorePair(994, 592, 788, '加入单臂练习', records.practice, 80, sea, phase(t, 18.25, 20))
    line(993, 807, 1788, 807, color(grey, 0.45), 1.5)
    txt('多通过 8 项，失去 1 项', 993, 891, 31, pale, 500)
    num('+7', 1789, 888, 51, sea, 'right')
  }
  header(c, demo ? '左图  /  单臂转身  /  6.8×' : '左图  /  同一动作局部原速回放')
}
export async function preview(c, t) {
  const stage = t < 14.37
  const dt = stage ? clamp(t - 0.33, 0, 12.72) : clamp(5.55 + (t - 14.37) * 0.475, 0, 12.72)
  const old = t < 5.33
  const z = await obs('ahead')
  const p = await obs('forearm')
  const { a } = await fitted(
    tagPose(old ? 'forearm' : 'ahead', dt, true),
    {
      x: 40,
      y: 192,
      w: 821,
      h: 546,
      axis: [0.71, -1, 0.27],
      halo: old ? fire : sea,
    },
    12.72,
    47,
    0.94,
  )
  tag('铁球  /  仅右臂', 75, 166, sea)
  mono(stamp(dt), 811, 167, 34, white, 'right', 700)
  readout(78, 798, 730, '当前最小间隙', gapSize(at(a, 'clearance')), sea)
  band(
    84,
    899,
    720,
    dt,
    12.72,
    old ? fire : sea,
    old
      ? [[10.44, '开始微调']]
      : [
          [5.64, '提前修正'],
          [10.44, '开始微调'],
        ],
  )
  halfLine(906, 154, 759)
  if (stage) {
    tag('末端避碰的时机', 986, 171)
    key(1005, 260, '只在末端修正', fire)
    key(1454, 260, '提前分配角差', sea)
    const q = plot(1079, 381, 714, 287, [10.1, 11.4], [-40, 40], {
      xt: [10.2, 10.5, 10.8, 11.1, 11.4],
      yt: [-40, -20, 0, 20, 40],
      ylabel: '最后一段的最近间隙   /   mm',
      xlabel: '仿真时间  /  s',
    })
    filled(q.l, q.Y(0), q.w, q.b - q.Y(0), color(fire, 0.07))
    line(q.l, q.Y(0), q.r, q.Y(0), white, 2)
    q.guide(10.44, gold)
    if (dt > 10.1 && dt < 11.4) q.guide(dt)
    for (const [j, sz] of [p, z].entries()) {
      const [x, y] = cropped(sz, 10.1, 11.4, 'clearance')
      if (j && old) continue
      q.draw(x, y, j ? sea : fire, Math.max(10.1, dt), { fade: 0.35, dot: dt >= 10.35 })
      readout(
        984,
        820 + 73 * j,
        798,
        j ? '提前修正  /  全程最小间隙' : '末端修正  /  全程最小间隙',
        gapSize(sz.summary.witness.gap_mm),
        j ? sea : fire,
      )
    }
  } else {
    const stats = (await read('optical')).studies.fresh.factors
    tag('独立抽样  /  单臂任务 240 项', 981, 172, white)
    for (let [j, k] of ['practice', 'angle', 'anticipate'].entries()) {
      const y = 311 + 125 * j,
        q = stats[k],
        col = [blue, sea, gold][j]
      const a = phase(t, [14.4, 17.5, 21.5][j], [15.35, 18.5, 22.4][j])
      save(a)
      txt(['只在末端修正', '提前修正', '提前修正并复估惯量'][j], 991, y, 28, pale, 600)
      num(q.success, 1786, y, 43, col, 'right')
      bar(991, y + 47, 799, 16, q.success * a, 240, col)
      back()
    }
    save(phase(t, 22, 23.4))
    line(982, 682, 1798, 682, color(grey, 0.36), 2)
    txt('两种提前修正共同通过 151 项', 990, 743, 29, white, 600)
    txt('微调前角差中位数   /   2.5 ms 步长', 994, 813, 26, pale)
    num(format(stats.angle.fine.before_trim_deg.median, 5) + '°', 990, 894, 49, sea)
    beam(1290, 897, 1436, 897, pale, 4, 18)
    num(format(stats.anticipate.fine.before_trim_deg.median, 5) + '°', 1786, 894, 49, gold, 'right')
    back()
  }
  header(c, stage ? (old ? '末端修正  /  原速' : '提前修正  /  原速') : '提前修正局部回放  /  0.475×')
}

export async function neighbours(c, t) {
  const z = await obs('nearby'),
    book = await read('sphere')
  const rows = (await read('recovery')).studies.general.comparison
  const records = z.lookups,
    search = t < 11.2
  const elapsed = clamp((t - 11.24) * 6.05, 0, 70.8)
  if (search) {
    tag('取回的路径只用来初始化', 76, 170, sea)
    const turn = phase(t, 0.3, 9.7)
    const p = optics({
      w: 816,
      h: 763,
      span: 2.55,
      ortho: true,
      turn: turn * 0.81,
      axis: [0.23, -1, 0.28],
      target: [0, 0, 0],
    })
    const start = p.project([0, 0, 0]),
      [x, y] = start
    const u = V(z.summary.direction).normalize()
    const end = p.project(u)
    const r = 763 / 2.55
    save()
    g.translate(47, 189)
    glow(x, y, r + 35, '#2b516270', '#24567500')
    circ(x, y, r, color(blue, 0.39), 1.4)
    for (let i = 0; i < 3; i++) {
      const points = ticks(144, (j) => {
        const alpha = (tau * j) / 143,
          b = [Math.sin(alpha), Math.cos(alpha)]
        b.splice(i, 0, 0)
        return p.project(b)
      })
      path(points, color(pale, 0.26), 1.3)
    }
    for (const q of book.results.filter((q) => q.vehicle === 'oggo')) {
      const [x, y] = p.project(q.direction)
      circ(x, y, 4.5, muted)
    }
    for (let [i, h] of records.entries()) {
      let a = book.results.find((r) => r.axis === h.direction).direction
      const [x1, y1] = p.project(a)
      const col = i < 4 ? gold : sea
      save(phase(t, [1.1, 5.1, 6.2, 7.3, 8.4][i], [1.7, 5.65, 6.75, 7.85, 8.95][i]))
      path(
        [
          [x, y],
          [x1, y1],
        ],
        color(col, 0.69),
        2,
        [5, 6],
      )
      circ(x1, y1, 21, black)
      circ(x1, y1, 21, col, 2.2)
      num(i + 1, x1, y1, 25, col, 'center', 700)
      back()
    }
    beam(x, y, end[0], end[1], white, 4, 18)
    line(end[0], end[1], end[0] + 105, end[1] + 5, white, 2)
    txt('目标轴', end[0] + 119, end[1] + 4, 27, white, 600, 'left', 158, zh, 5)
    back()
    tag('食人魔机动舱  /  缺左臂', 976, 171, blue)
    for (let [i, s] of ['次序', '轴间夹角', '检查结果'].entries())
      txt(s, [984, 1383, 1793][i], 288, 27, grey, 500, i ? 'right' : 'left')
    for (let [i, h] of records.entries()) {
      const y = 393 + 100 * i,
        v = V(book.results.find((r) => r.axis === h.direction).direction)
      const result =
        h.skipped === 'outside_grant'
          ? '超出时限'
          : h.skipped === 'shape_residual'
            ? '形状残差过大'
            : h.reviews.at(-1).outcome === 'success'
              ? '推演通过'
              : '关节超速'
      const col = i === 4 ? sea : gold
      line(981, y - 48, 1795, y - 48, color(grey, 0.39))
      save(phase(t, [1.1, 5.1, 6.2, 7.3, 8.4][i], [1.7, 5.65, 6.75, 7.85, 8.95][i]))
      mono(i + 1, 1004, y, 32, col, 'center', 700)
      mono(format(degrees(u.angleTo(v)), 1) + '°', 1386, y, 32, pale, 'right')
      txt(result, 1791, y, 31, col, 600, 'right')
      back()
    }
    txt('目标沿原轴转 30°', 981, 905, 28, pale)
  } else {
    const { a } = await fitted(
      { key: 'oggo', which: 'observed-nearby', mechanics: true, time: elapsed },
      { x: 32, y: 177, w: 856, h: 577, axis: [1, -0.44, 0.23], halo: gold, haze: 0.11 },
      70.8,
      39,
      0.94,
    )
    tag('由第 5 条路径重解  /  执行', 79, 165, gold)
    mono(stamp(elapsed), 820, 170, 34, white, 'right', 700)
    readout(79, 799, 738, '离目标', format(at(a, 'error'), 4) + '°', blue)
    scaleRuler(92, 889, 738, 90, [{ value: elapsed, c: gold }], { step: 1, main: 15, mark: [18, '18 秒'] })
    tag('独立抽样  /  单臂任务 240 项', 972, 165, pale)
    scorePair(979, 295, 812, '原搜索', rows.left_counts, 240, blue, phase(t, 11.7, 13.32))
    scorePair(979, 536, 812, '至多追加四个起点', rows.right_counts, 240, sea, phase(t, 14.65, 16.4))
    save(phase(t, 18.1, 19.37))
    line(980, 755, 1794, 755, color(grey, 0.39), 2)
    readout(977, 818, 811, '新增 35 项中按时完成', '0', gold)
    readout(977, 905, 811, '新增解时长中位数', format(rows.new.simulated_s.median) + ' s', gold)
    back()
  }
  halfLine(914, 143, 766)
  header(c, search ? '相同目标  /  更换初始猜测' : '左图为其中一例  /  6.05×')
}
export async function gap(c, t) {
  const old = await obs('skipped'),
    rev = await obs('checked')
  const d = (await read('windows')).results.filter(
    (r) => r.batch === 'cargo' && r.coarse_us === 2500 && r.refined_us === 25,
  )
  const compare = t >= 16.51
  const group = compare ? 1 : 0,
    col = compare ? sea : fire
  const z = compare ? rev : old
  const time =
    t < 8.65
      ? Math.min(85.16, 81.72 + 0.425 * t)
      : 85.16 + 0.04 * clamp((t - (compare ? 16.51 : 8.65)) / 6.44)
  const point = old.summary.witness.point
  await fitted(
    { key: 'zeong', which: 'observed-' + (compare ? 'checked' : 'skipped'), mechanics: true, time },
    {
      x: 23,
      y: 169,
      w: 797,
      h: 604,
      axis: [1, -0.32, 0.25],
      halo: col,
      haze: 0.14,
      after(a, l) {
        if (time < 85.16) return
        const [x, y] = l.project(V(point).applyQuaternion(a.hull.quaternion).add(a.hull.position))
        reticle(x, y, col, 32)
        line(x + 32, y - 16, x + 81, y - 73, col, 2)
        txt('右前臂', x + 96, y - 84, 24, pale, 700, 'left', 170, zh, 4)
      },
    },
    90,
    31,
    0.87,
  )
  tag('吉翁号  /  单臂带载', 76, 167, blue)
  mono(stamp(time, 4), 766, 171, 31, white, 'right', 700)
  readout(77, 813, 687, '仿真载荷', format(z.summary.scene.attachment.mass_kg, 1) + ' kg', pale)
  readout(77, 893, 687, '全程最小间隙  /  2.5 ms', gapSize(z.summary.witness.gap_mm), col)
  halfLine(849, 148, 747)
  tag(compare ? '在推演中增加拍间检查' : '只查修正后每拍的端点', 937, 167, compare ? sea : gold)
  const q = plot(1022, 313, 771, 334, [0, 40], [-10, 60], {
    xt: [0, 10, 20, 30, 40],
    yt: [-10, 0, 10, 20, 30, 40, 50, 60],
    xlabel: '从 85.16 s 开始  /  ms',
    ylabel: '同一对盒的几何距离   /   mm',
  })
  filled(q.l, q.Y(0), q.w, q.b - q.Y(0), color(fire, 0.11))
  line(q.l, q.Y(0), q.r, q.Y(0), white, 2)
  txt('重叠', q.l + 21, q.Y(-5), 23, fire, 600)
  const now = clamp((time - 85.16) * 1000, 0, 40)
  for (let i = 0; i <= group; i++) {
    const tone = i ? sea : fire
    const e = d[i]
    const ys = e.engine_mm,
      xs = e.t_s.map((v) => (v - 85.16) * 1000)
    if (t > 8.65) {
      q.draw(xs, ys, tone, i === group ? now : 40, {
        fade: 0,
        width: 4.5,
        dash: i === group ? [] : [7, 6],
        dot: i === group,
      })
    }
    for (const at of [0, 40]) {
      const v = at === 0 ? ys[0] : ys.at(-1)
      const xx = q.X(at),
        yy = q.Y(v)
      if (!compare || i) {
        marker(xx, yy, i ? sea : gold, 7)
        txt(
          format(v),
          xx + (at ? -16 : 16),
          yy - 29,
          25,
          i ? sea : gold,
          600,
          at ? 'right' : 'left',
          150,
          zh,
          4,
        )
      }
    }
  }
  if (t > 8.65) q.guide(now, grey)
  if (t < 8.65) {
    txt('两个端点都超过 8 mm', 1410, 388, 32, gold, 600, 'center')
    txt('检查的是待采纳的修正', 943, 797, 28, pale)
    txt('间隔 40 ms  /  25 Hz', 945, 887, 36, gold, 600)
  } else {
    if (now > 30.2 || compare)
      readout(942, 807, 857, '原动作  /  该拍最小值', gapSize(Math.min(...d[0].engine_mm)), fire)
    if (compare)
      readout(942, 895, 857, '拒绝修正后  /  该拍最小值', gapSize(Math.min(...d[1].engine_mm)), sea)
    else txt('原力矩不变  /  每 25 微秒重新积分', 944, 895, 27, pale)
  }
  header(c, t < 8.65 ? '右图  /  执行轨迹的两个时刻' : '右图  /  40 ms 指令内每 25 µs 复算')
}
