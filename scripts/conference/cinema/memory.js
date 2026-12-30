// All poses, costs and rank changes are read back from the held-out trial logs.
import {
  save,
  back,
  phase,
  clamp,
  color,
  line,
  filled,
  circ,
  path,
  beam,
  header,
  txt,
  tag,
  num,
  mono,
  stamp,
  format,
  duration,
  band,
  white,
  grey,
  pale,
  muted,
  sea,
  blue,
  gold,
  fire,
  black,
  marker,
} from './ink.js'
import { file, fitted, draw, halfLine, at, readout, plane, reticle, rigs } from './view.js'
import { plot, key, bar, progressCells } from './chart.js'

const data = (k) => file('measure/' + k + '.json')
const response = (i, m = 'transfer') => file('new/response-learning-' + i + '-' + m + '.json')
const cfg = (i, time, m = 'transfer') => ({
  key: 'rx78',
  which: 'learning-' + i + '-' + m,
  mode: 'line',
  time,
})
const ready = (c, t, i) => phase(t, c.voice[i] - 0.12, c.voice[i] + 0.54)
const age = (c, t, total) => total * clamp((t - 0.42) / (c.frames / 30 - 1.65))
const pct = (a) => format(100 * a, 1) + '%'
const work = (m) => format(m.positive_work_J / 1000, 2) + ' kJ'
const delta = (a, p = 2) => (a > 0 ? '+' : '') + format(a, p)
const station = (z, t) =>
  [
    [z.estimate.com_time_s, z.estimate.payload_kg],
    ...z.reviews.filter((r) => r.updated).map((r) => [r.t_s, r.payload_kg]),
  ].filter((r) => r[0] <= t + 1e-7)
const m0 = [0.26, -1, 0.31]
function arrow(a, l, withForce = false) {
  const p = l.project(at(a, 'cargo')),
    q = l.project(at(a, 'anchor'))
  reticle(p[0], p[1], gold, 10)
  reticle(q[0], q[1], sea, 6)
  if (!withForce) return
  const dx = p[0] - q[0],
    dy = p[1] - q[1],
    r = Math.hypot(dx, dy)
  if (r < 8) return
  const d = -at(a, 'force') / 22
  beam(p[0], p[1] - 30, p[0] + (d * dx) / r, p[1] - 30 + (d * dy) / r, black, 10, 26)
  beam(p[0], p[1] - 30, p[0] + (d * dx) / r, p[1] - 30 + (d * dy) / r, gold, 5.5, 20)
}

export async function problem(c, t) {
  const time = age(c, t, 1.4)
  const z = await response(3)
  await fitted(
    cfg(3, time),
    {
      x: 35,
      y: 130,
      w: 937,
      h: 787,
      axis: [0.54, -1, 0.37],
      halo: blue,
      haze: 0.15,
      after(a, l) {
        arrow(a, l, true)
        const p = l.project(at(a, 'com'))
        save(ready(c, t, 1))
        reticle(p[0], p[1], white, 12)
        const x = p[0] + 162,
          y = p[1] - 184
        line(p[0] + 12, p[1] - 12, x, y, pale, 1.7)
        txt('系统质心', x + 8, y - 11, 26, white, 600)
        back()
      },
    },
    1.4,
    12,
    0.93,
  )
  halfLine(998, 149, 771)
  tag('简化高达   /   任务 003', 1074, 180, blue)
  txt('保持指定推力，同时转姿', 1072, 274, 48, white, 700)
  const target = z.request.goal
  num(format(Math.hypot(...target.relative_rotvec_deg), 2) + '°', 1070, 381, 75, sea)
  num(format(target.force_N / 1000, 2) + ' kN', 1442, 381, 75, gold)
  for (const [i, [title, sub]] of [
    ['试探', '采集机身响应和关节反馈'],
    ['辨识', '估计缺损、物体质量与推力'],
    ['推演', '检查备选动作和接触约束'],
    ['执行', '用新观测复核动作效果'],
  ].entries()) {
    const y = 505 + 91 * i
    const active = phase(t, c.voice[2] - 2 + 2.6 * i, c.voice[2] - 1.23 + 2.6 * i)
    save(0.29 + 0.71 * active)
    if (i < 3) line(1089, y, 1089, y + 90, color(muted, 0.52), 2)
    marker(1089, y, sea, 6)
    txt(title, 1132, y, 33, sea, 600)
    txt(sub, 1289, y, 30, pale)
    back()
  }
  line(1072, 833, 1820, 833, color(muted, 0.45), 1.5)
  txt('控制器输入不含真值', 1072, 887, 30, white, 500)
  mono(stamp(time), 1812, 887, 30, sea, 'right')
  txt('碰撞体和物体位置来自仿真记录', 82, 940, 25, grey)
  header(c, '织翎   /   自主学习型 AMBAC 控制')
}

export async function blind(c, t) {
  const z = await response(3),
    fixed = await response(3, 'nominal')
  const time = 1.4 * clamp((t - 0.38) / (c.voice[1] + 0.23))
  const hist = station(z, time)
  const end = hist.at(-1)
  const state = (await data('learning')).local.sphere
  const right = t >= c.voice[2] - 0.12
  await fitted(
    cfg(3, time),
    {
      x: 46,
      y: 154,
      w: 761,
      h: 531,
      axis: m0,
      halo: gold,
      haze: 0.1,
      after(a, l) {
        arrow(a, l, true)
      },
    },
    1.4,
    15,
    0.93,
  )
  tag('推物   /   003   /   ' + stamp(time), 80, 153, gold)
  readout(85, 732, 676, '物体质量估计', end ? format(end[1], 1) + ' kg' : '试探中', sea)
  readout(
    85,
    794,
    676,
    '评估真值',
    hist.length === 4 ? format(z.scene.attachment.mass_kg, 1) + ' kg' : '执行时隐藏',
    gold,
  )
  for (let j = 0; j < 4; j++) {
    const p = hist[j],
      x = 95 + 180 * j
    line(x, 863, x + 142, 863, p ? sea : muted, 4)
    if (p) mono(stamp(p[0]), x + 71, 907, 24, pale, 'center')
  }
  halfLine(831, 141, 782)
  if (!right) {
    key(984, 185, '标称分配', fire)
    key(1220, 185, '辨识与反馈', sea)
    key(1490, 185, '目标推力', gold)
    const q = plot(985, 324, 796, 447, [0, 1.4], [1, 2.7], {
      xt: [0, 0.2, 0.4, 0.6, 0.8, 1, 1.2, 1.4],
      yt: [1, 1.5, 2, 2.5],
      ylabel: '作用于物体的推力  /  kN',
      xlabel: '时间  /  s',
    })
    filled(q.X(1.16), q.y, q.r - q.X(1.16), q.h, color(sea, 0.08))
    const y = q.Y(z.request.goal.force_N / 1000)
    line(q.l, y, q.r, y, gold, 2.5, [8, 6])
    for (const [record, col] of [
      [fixed, fire],
      [z, sea],
    ]) {
      q.draw(
        record.t,
        record.force.map((v) => -v / 1000),
        col,
        time,
        { fade: 0.1 },
      )
    }
    txt('末尾 0.24 s 同时检查保持推力和转姿效果', 991, 898, 28, pale, 500)
  } else {
    tag('独立测试   /   五种条件，各 80 项', 917, 182, sea)
    for (const [i, [name, label, col]] of [
      ['nominal', '标称分配', fire],
      ['six', '辨识，推演六路', blue],
      ['local', '辨识，近似选一', pale],
      ['transfer', '辨识，学习选一', sea],
    ].entries()) {
      const y = 316 + 136 * i
      const row = state.states[name]
      bar(
        921,
        y,
        866,
        16,
        row.success * phase(t, c.voice[2] + i * 0.4, c.voice[2] + 1.3 + i * 0.4),
        400,
        col,
        label,
        row.success + ' / 400',
      )
    }
    txt('标称组同时缺少载荷改判和力反馈', 919, 837, 27, grey, 500)
    txt('标称组有 249 项失败，2 项未知', 919, 892, 29, pale, 500)
  }
  header(c, '机体惯性观测   /   物体相对运动   /   双步长')
}

const names = ['等权', '惯量', '余量']
export async function regress(c, t) {
  const z = await response(233),
    d = z.decision
  const time = age(c, t, z.t.at(-1))
  await fitted(
    cfg(233, time),
    {
      x: 59,
      y: 168,
      w: 646,
      h: 506,
      axis: [0.43, -1, 0.21],
      halo: blue,
      haze: 0.17,
      after(a, l) {
        arrow(a, l, true)
      },
    },
    z.t.at(-1),
    14,
    0.93,
  )
  tag('冻结权重后   /   新推物目标 233', 89, 174, sea)
  txt('96 次练习', 109, 731, 42, white, 700)
  beam(336, 734, 445, 734, muted, 3, 17)
  num('160', 484, 731, 53, sea)
  txt('个系数', 582, 731, 31, pale, 500)
  txt('输入为控制器当时已有的读数', 106, 830, 29, pale)
  txt('六路推演只用来复核排序', 106, 891, 29, grey)
  halfLine(747, 151, 767)
  const v = ready(c, t, 2),
    u = ready(c, t, 1)
  const order = [0, 1, 2, 3, 4, 5]
  const fields = [
    ['approx', '近似', blue, 1],
    ['six', '六路推演', gold, u],
    ['learned', '学习修正后', sea, v],
  ]
  txt('分配', 828, 208, 30, pale, 600)
  txt('动作段', 1103, 208, 28, pale, 600, 'right')
  for (const [j, [label, title, col, alpha]] of fields.entries()) {
    const x = 1328 + j * 246
    save(alpha)
    txt(title, x, 208, 29, col, 600, 'right')
    const values = label === 'six' ? d.six.map((r) => r.cost) : d[label]
    for (const i of order) {
      const val = values[i],
        best = val === Math.min(...values),
        y = 313 + i * 83
      if (best) {
        filled(x - 165, y - 35, 179, 72, color(col, 0.14))
        circ(x - 141, y, 6, col)
      }
      mono(format(val, 3), x, y, 32, best ? col : pale, 'right', best ? 700 : 400)
    }
    back()
  }
  for (const i of order) {
    const y = 313 + i * 83
    line(826, y - 42, 1831, y - 42, color(muted, i === 3 ? 0.74 : 0.25), 1.25)
    txt(names[i % 3], 827, y, 28, white, 500)
    mono(i < 3 ? '0.64 s' : '0.96 s', 1102, y, 26, pale, 'right')
  }
  txt('列内取最小值。列与列之间不比较绝对高低。', 825, 831, 28, grey)
  save(ready(c, t, 3))
  tag('本次首选从“惯量”改为“等权”，与全算六路相同', 830, 901, sea)
  back()
  header(c, '首轮动作   /   估计模型内的代价')
}

export async function cables(c, t) {
  const reveal = ready(c, t, 1),
    final = ready(c, t, 2)
  for (const [j, id] of [233, 89].entries()) {
    const z = await response(id),
      before = await response(id, 'local')
    const y = 137 + j * 401,
      col = j === 0 ? sea : gold
    const time = age(c, t, z.t.at(-1))
    const m = z.measurements,
      n = before.measurements
    txt(j ? '牵引 089' : '推物 233', 83, y + 38, 32, col, 700)
    await fitted(
      cfg(id, time),
      {
        x: 103,
        y: y + 31,
        w: 586,
        h: 326,
        axis: [0.4, -1, 0.4],
        halo: col,
        after(a, l) {
          arrow(a, l, true)
        },
      },
      z.t.at(-1),
      9,
      0.94,
    )
    mono(stamp(time), 83, y + 322, 24, pale)
    if (j && time >= z.replans[0].at_ns * 1e-9) tag('已重规划', 488, y + 315, gold)
    const vals = [
      ['行程', format(n.joint_travel_rad) + ' rad', format(m.joint_travel_rad) + ' rad', reveal],
      ['峰值力矩占比', pct(n.torque_frac), pct(m.torque_frac), final],
      ['正功', work(n), work(m), ready(c, t, 3)],
    ]
    for (const [i, [label, b, a, k]] of vals.entries()) {
      const x = 727 + 390 * i
      txt(label, x, y + 67, 28, pale, 500)
      mono(b, x, y + 161, 35, grey)
      line(x, y + 209, x + 309, y + 209, color(muted, 0.4), 1.6)
      save(k)
      num(a, x, y + 280, 51, j && i ? fire : col)
      back()
    }
  }
  line(86, 537, 1821, 537, color(muted, 0.48), 1.6)
  header(c, '灰字   冻结近似     /     彩色   学习修正')
}

export async function crossmatch(c, t) {
  const z = await data('crossed'),
    r = z.ranking,
    e = z.effects.local.measured
  if (z.n !== 240 || z.effects.local.common !== 240) throw Error('Incomplete crossed pairs')
  tag('与六路推演选中同一动作', 89, 184, pale)
  const reveal = ready(c, t, 1)
  for (const [i, how] of ['local', 'transfer'].entries()) {
    const col = i ? sea : blue
    const y = 322 + i * 303
    const n = r[how].agreed
    txt(i ? '学习修正' : '冻结近似', 91, y - 63, 34, white, 600)
    num(n + ' / ' + z.n, 804, y - 61, 48, col, 'right')
    progressCells(93, y, Math.round(n * phase(t, 1.3 + i * 2.6, 5.9 + i * 1.9)), z.n, 30, 24, col)
  }
  txt('每格一项。两组均完成全部任务。', 89, 898, 28, grey)
  halfLine(888, 148, 773)
  const total = z.methods
  const m = ready(c, t, 2)
  tag('首轮推演分支合计', 964, 182, pale)
  num(format(total.six.forecasts.total, 0), 960, 288, 74, white)
  beam(1173, 289, 1372, 289, muted, 3, 15)
  num(format(total.transfer.forecasts.total, 0), 1441, 287, 74, sea)
  txt('六路', 966, 368, 29, pale)
  txt('两种近似各自', 1444, 368, 29, pale)
  for (const [i, [label, field]] of [
    ['总行程', 'travel_rad'],
    ['正机械功', 'work_kJ'],
    ['执行代价', 'cost'],
  ].entries()) {
    const row = e[field],
      y = 489 + 146 * i
    save(0.15 + 0.85 * (i === 2 ? ready(c, t, 3) : m))
    const col = row.ratio > 1 ? fire : sea
    txt(label, 970, y, 33, pale, 600)
    num(delta((row.ratio - 1) * 100, 2) + '%', 1802, y - 4, 57, col, 'right')
    const left = 1388
    const width = (row.ratio - 1) * 2280
    line(972, y + 61, 1804, y + 61, color(muted, 0.22), 15)
    line(left, y + 61, left + width, y + 61, col, 14)
    line(left, y + 39, left, y + 82, white, 2)
    back()
  }
  txt('学习修正相对冻结近似   /   完整执行记录', 974, 915, 25, grey)
  header(c, '推与拉   ×   臂状态   ×   阻尼   ×   噪声')
}

const idOf = (i, rule) => 'observed-skill-nearby-' + i + '-' + rule
const readSingle = (i, rule = 'transfer') => file('new/' + idOf(i, rule) + '.json')
const single = (z, time) => ({
  key: z.summary.vehicle,
  which: z.summary.id,
  mechanics: false,
  armMask: true,
  time,
})
export async function library(c, t) {
  const info = (await data('learning')).large
  const z = await readSingle(85)
  const time = age(c, t, z.summary.time)
  await fitted(
    single(z, time),
    {
      x: 35,
      y: 149,
      w: 825,
      h: 591,
      axis: [0.93, 1, 0.21],
      halo: gold,
      haze: 0.14,
      dial: [83, 511, 39],
    },
    z.summary.time,
    34,
    0.91,
  )
  tag('吉翁号   /   失去左臂', 81, 176, gold)
  readout(96, 809, 717, '练习路径再修正', stamp(time) + ' / ' + duration(z.summary.time), white)
  band(99, 898, 707, time, z.summary.time, sea, [[18, '18 s 时限']])
  halfLine(889, 143, 764)
  const q = info.drill
  tag('转角 30°   /   同机型、同缺侧保留', 975, 182, sea)
  for (const [j, vehicle] of ['ball_ms_crown', 'zeong_ms_wire', 'oggo_ms_rcs'].entries()) {
    const n = q.by_vehicle[vehicle],
      key = vehicle.split('_')[0]
    const y = 325 + 157 * j
    txt(rigs[key].name, 973, y - 46, 32, pale, 600)
    num(n + ' / 52', 1808, y - 49, 43, sea, 'right')
    const show = phase(t, c.voice[1] + j * 1.19, c.voice[1] + j * 1.19 + 1.1)
    progressCells(974, y, Math.round(n * show), 52, 26, 32, sea)
  }
  save(ready(c, t, 2))
  txt('入库', 974, 788, 33, pale)
  num(q.retained + ' / ' + q.states.n, 1807, 781, 57, sea, 'right')
  back()
  save(ready(c, t, 3))
  txt('左侧是未练过的新目标，完成但超时。', 971, 900, 30, gold)
  back()
  header(c, '练习集   /   双步长验收   /   左图为新任务')
}

async function comparison(c, t, id) {
  const isLong = id === 45
  const clips = await Promise.all(['closest', 'transfer'].map((method) => readSingle(id, method)))
  const row = clips[1].summary
  const total = Math.max(...clips.map((z) => z.summary.time))
  const drive = clamp((t - 0.43) / (c.voice[3] + (isLong ? 2.6 : -0.81)))
  const now = drive * total
  const col = isLong ? fire : sea
  for (const [i, z] of clips.entries()) {
    const x = i * 954,
      hue = i ? col : blue,
      s = z.summary
    if (s.survey !== row.survey || s.trial !== row.trial || row.direction_id !== s.direction_id)
      throw Error('Unequal recovery tasks')
    const time = Math.min(now, s.time)
    tag(i ? '从练习路径开始修正' : '从原目录开始修正', x + 81, 174, hue)
    mono(duration(s.time), x + 862, 176, 43, hue, 'right', 700)
    await fitted(
      single(z, time),
      {
        x: x + 42,
        y: 242,
        w: 512,
        h: 416,
        axis: isLong ? [0.64, -1, 0.19] : [0.57, 1, 0.23],
        halo: hue,
        haze: 0.21,
        dial: [64, 344, 31],
      },
      s.time,
      23,
      0.88,
    )
    const q = plot(x + 618, 332, 250, 202, [0, isLong ? 30 : 15], [0, 40], {
      xt: isLong ? [0, 10, 18, 30] : [0, 5, 10, 15],
      yt: [0, 20, 40],
      ylabel: '与目标的角差  /  °',
      xlabel: '时间  /  s',
    })
    if (isLong) {
      line(q.X(18), q.y, q.X(18), q.b, gold, 2, [5, 4])
    }
    q.draw(z.t, z.error, hue, time)
    const ready = now >= s.time - 1e-7
    txt(ready ? '已撤去驱动' : '转姿中', x + 88, 683, 25, ready ? hue : pale, 600)
    mono(stamp(time), x + 472, 684, 26, white, 'right')
    const m = s.measurements
    const readoutText = isLong ? '原节奏下预测力矩占比' : '执行正功'
    const value = isLong ? format(s.timing.predicted_torque, 2) + ' ×' : work(m)
    readout(x + 91, 781, 767, readoutText, value, hue)
    const label = isLong ? '修正后路径拍数' : '路径起点编号'
    const right = isLong ? s.ticks + ' × 40 ms' : '# ' + s.direction_id
    readout(x + 91, 860, 767, label, right, pale)
  }
  halfLine(959, 141, 783)
  header(
    c,
    '铁球   /   ' +
      (isLong ? '缺右臂' : '缺左臂') +
      '   /   目标 ' +
      format(Math.hypot(...row.direction), 2) +
      '°',
  )
}
export const borrow = (c, t) => comparison(c, t, 30)
export const trap = (c, t) => comparison(c, t, 45)

export async function selection(c, t) {
  const z = await readSingle(45)
  const g0 = await readSingle(45, 'closest')
  const old = (await data('learning')).large
  const expand = ready(c, t, 2)
  const clips = [g0, z]
  const pos = clamp((t - 0.35) / 11.35)
  if (expand < 1) {
    save(1 - expand)
    for (const [i, run] of clips.entries()) {
      const s = run.summary,
        y = 211 + 338 * i,
        limit = Math.ceil((s.timing.original_s * s.timing.dilation) / 0.04)
      const hue = i ? gold : sea
      await fitted(
        single(run, pos * s.time),
        { x: 54, y: y - 49, w: 387, h: 305, axis: [0.74, -1, 0.19], halo: hue, haze: 0.16 },
        s.time,
        14,
        0.88,
      )
      txt(i ? '练习路径' : '原目录路径', 497, y + 13, 33, white, 700)
      mono('× ' + format(s.timing.dilation, 2), 1254, y + 12, 38, pale, 'right')
      num(limit + ' 拍', 1801, y + 10, 46, hue, 'right')
      bar(496, y + 93, 1308, 22, limit * phase(t, 0.5 + i * 0.5, 2.2 + i * 0.5), 700, hue)
      txt('原始时长 ' + duration(s.timing.original_s), 498, y + 179, 29, pale)
      if (!i) {
        save(ready(c, t, 1))
        txt('优先推演', 1797, y + 176, 33, sea, 700, 'right')
        back()
      }
    }
    txt('只比较路径段。试探、交接和收尾另计。', 96, 899, 29, pale, 500)
    back()
  }
  if (expand > 0) {
    const fresh = await data('screen')
    save(expand)
    const states = fresh.methods
    if (!fresh.n || Object.values(states).some((v) => v.n !== fresh.n))
      throw Error('Mismatched sample size')
    const oldPass = (k) => old.nearby.states[k].within_18 + old.sphere.states[k].within_18
    const oldAll = (k) => old.nearby.states[k].success + old.sphere.states[k].success
    for (const [i, block] of [
      [
        '先前 240 项   /   可调整方向次序',
        240,
        [
          ['最近轴', oldPass('closest'), oldAll('closest')],
          ['换序并替换', oldPass('transfer'), oldAll('transfer')],
        ],
      ],
      [
        (fresh.n === 360 ? '新增 ' : '校样子集 ') + fresh.n + ' 项   /   统一方向次序',
        fresh.n,
        [
          ['原目录', 'catalogue'],
          ['直接替换', 'substitute'],
          ['修正后筛选', 'screen'],
        ].map(([label, k]) => [label, states[k].within_18, states[k].success]),
      ],
    ].entries()) {
      const [title, n, rows] = block,
        x = 87 + 887 * i
      tag(title, x, 191, i ? sea : pale)
      for (const [j, [label, timely, pass]] of rows.entries()) {
        const y = 331 + j * 180
        const a = phase(
          t,
          c.voice[2] + 0.3 + (i * 2 + j) * 0.45,
          c.voice[2] + 1.1 + (i * 2 + j) * 0.45,
        )
        txt(label, x, y - 9, 30, white, 600)
        mono(timely + ' / ' + n, x + 500, y - 9, 34, sea, 'right', 700)
        mono(pass + ' / ' + n, x + 764, y - 9, 31, grey, 'right')
        bar(x, y + 43, 765, 20, pass * a, n, grey)
        filled(x, y + 43, (765 * timely * a) / n, 20, sea)
      }
    }
    halfLine(924, 159, 649)
    key(91, 874, '18 秒内完成', sea)
    key(417, 874, '全部通过数，含超时', grey)
    txt('分母包括未知结果', 1774, 873, 27, grey, 500, 'right')
    back()
  }
  header(
    c,
    expand < 0.5 ? '同号候选   /   速度和力矩留余量' : '只用剩余关节   /   两种时间步长复核',
  )
}
