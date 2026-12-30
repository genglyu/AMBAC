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
  txt,
  tag,
  phase,
  lerp,
  color,
  header,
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
  glow,
} from './ink.js'
import { draw, halfLine, reticle, V, file, rigs, readout, id, optics } from './view.js'
import { plot, bar, key } from './chart.js'
const fleet = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
const scheme = [sea, blue, gold, fire, '#d7aef3']
const read = (name) => file('measure/' + name + '.json')
export async function coverage(c, t) {
  const one = await read('sphere'),
    two = await read('practice'),
    three = await read('expanded'),
    routes = (await read('repath')).results,
    jets = await read('jet_sphere')
  const all = [...one.results, ...two.results, ...three.results]
  const joint = t >= c.voice[4]
  const paired = joint ? (await read('selection')).vehicles : null
  const stage = joint ? 6 : t < 13.6 ? 0 : t < 16.2 ? 1 : t < 19.3 ? 3 : t < c.voice[3] ? 5 : 4
  const s = three.stages[Math.min(stage, 3)]
  const answers = fleet.map((k) =>
    ticks(26, (i) => {
      if (joint) {
        const task = paired[k][i]
        const { limbs, jets, allow } = task.choices
        if (task.axis !== i || [limbs, jets, allow].some((r) => !Number.isInteger(r.ticks) || r.ticks < 1))
          throw Error('Mismatched coverage')
        const gain = Math.min(limbs.ticks, jets.ticks) - allow.ticks
        if (gain < 0 || gain !== task.gain_ticks) throw Error('Invalid task gain')
        return gain > 0
      }
      if (stage === 4) return jets.results.find((j) => j.vehicle === k && j.axis === i).passed
      const record = all[s.witness[k + '-' + String(i).padStart(2, '0')]]
      if (!record) return null
      if (record.vehicle !== k || record.axis !== i) throw Error('Unmatched direction')
      if (stage === 5 && !record.on_time) {
        const trial = routes.find((row) => row.key === k + '-' + String(i).padStart(2, '0'))
        if (!trial) throw Error('Missing replanning case')
        return trial.passed && trial.ticks <= 450
      }
      return record.on_time
    }),
  )
  const total = answers.flat().filter(Boolean).length
  const at = joint ? 2 : t < 6 ? 2 : Math.min(4, Math.floor((t - 6) / 2.9))
  const k = fleet[at]
  const col = (v) =>
    joint ? (v ? gold : '#637887') : v === null ? muted : v ? (stage === 4 ? blue : sea) : fire
  const rot = optics({
    w: 758,
    h: 730,
    span: 2.62,
    axis: [1, -0.57, 0.39],
    target: [0, 0, 0],
    turn: 1.73 + t * 0.24,
    ortho: true,
  })
  let paths = ticks(26, (i) => {
    const a = one.results.find((r) => r.axis === i).direction
    return { p: rot.project(a), i }
  }).sort((u, v) => v.p[2] - u.p[2])
  save()
  g.translate(1, 178)
  const ox = 379,
    oy = 365,
    r = 730 / 2.62
  glow(ox, oy, r * 1.4, '#35759340', '#5ba7d100')
  circ(ox, oy, r, color(blue, 0.45), 1.6)
  for (let j = 0; j < 3; j++) {
    const pts = ticks(145, (i) => {
      const a = (i * tau) / 144,
        p = [Math.cos(a), Math.sin(a)]
      p.splice(j, 0, 0)
      return rot.project(p)
    })
    path(pts, color(blue, 0.33), 1.2)
  }
  const start = rot.project([0, 0, 0])
  function layer(backLayer) {
    for (const { p, i } of paths) {
      if (p[2] > start[2] !== backLayer) continue
      const colorOf = t < 5.77 ? blue : col(answers[at][i])
      save(phase(t, 0.4 + i * 0.104, 1.0 + i * 0.104) * (backLayer ? 0.58 : 1))
      line(ox, oy, p[0], p[1], color(colorOf, 0.46), 1.8)
      circ(p[0], p[1], 10, black)
      circ(p[0], p[1], 8, colorOf)
      back()
    }
  }
  layer(true)
  await draw(
    { key: k, which: 'rated', time: 0 },
    {
      x: 222,
      y: 210,
      w: 314,
      h: 309,
      axis: [1, -0.57, 0.39],
      turn: 1.73 + t * 0.24,
      span: rigs[k].size * 1.26,
      ortho: true,
    },
  )
  layer(false)
  back()
  txt(rigs[k].name + '  /  26 根有向轴', 375, 160, 31, white, 700, 'center')
  txt('格点方向归一化  ·  分别转 30°', 377, 897, 27, pale, 500, 'center')
  halfLine(728, 160, 735)
  tag(
    [
      '纯肢体  /  每个方向一次',
      '纯肢体  /  借用邻近形状',
      '',
      '纯肢体  /  增加控制点与初值',
      '仅喷口  /  指定 18 秒',
      '纯肢体  /  重规划超时的 22 条路线',
      '允许联合  /  与两种单独方案中的快者比较',
    ][stage],
    787,
    174,
    joint ? gold : stage === 4 ? blue : sea,
  )
  if (t > 5.65) txt(joint ? '更快' : '按时', 1789, 186, 26, pale, 500, 'center')
  for (let [i, k] of fleet.entries()) {
    const y = 264 + i * 97
    if (i === at) filled(757, y - 42, 1098, 84, color(blue, 0.095))
    txt(rigs[k].name, 782, y, 28, i === at ? white : pale, 600)
    for (let j = 0; j < 26; j++) {
      const x = 984 + j * 28.4,
        v = answers[i][j]
      const paint = phase(t, 5.74 + j * 0.076 + i * 0.26, 6.08 + j * 0.076 + i * 0.26)
      filled(x, y - 17, 23.5, 34, '#2d4051')
      save(paint)
      if (v === null) {
        line(x + 4, y + 10, x + 20, y - 10, grey, 2)
      } else filled(x, y - 17, 23.5, 34, col(v))
      back()
    }
    save(phase(t, 7.6 + i * 0.26, 8.21 + i * 0.26))
    num(answers[i].filter(Boolean).length + ' / 26', 1794, y, 29, white, 'center')
    back()
  }
  for (const [j, v] of (joint ? [true, false] : [true, false, null]).entries()) {
    const x = 789 + j * 290
    if (v === null) line(x, 740, x + 22, 717, grey, 3)
    else filled(x, 718, 23, 23, col(v))
    txt(joint ? ['联合更快', '持平'][j] : ['按时', '超时', '未找到解'][j], x + 43, 729, 26, pale)
  }
  line(782, 788, 1840, 788, color(grey, 0.44), 2)
  txt(
    joint
      ? '联合动作缩短用时'
      : stage === 4
        ? '固定时长，仅用喷口'
        : stage === 5
          ? '其中 8 条赶上时限'
          : '累计 ' + s.attempts + ' 次尝试',
    790,
    874,
    32,
    pale,
    500,
  )
  save(phase(t, 9.2, 10.1))
  num(total + ' / 130', 1826, 873, 73, joint ? gold : stage === 4 ? blue : sea, 'right', 700)
  back()
  header(c, joint ? '五机各 26 个方向  /  最快通过候选' : '五机各 26 个方向  /  时限 18 s')
}
export async function pairs(c, t) {
  const jets = (await read('jet_sphere')).results
  const rows = (await read('envelope')).results
  const eq = (a, b) => a.vehicle === b.vehicle && a.axis === b.axis
  const records = rows
    .filter((r) => r.mode === 'hybrid' && r.matched)
    .map((r) => {
      const a = jets.find((z) => eq(z, r)),
        b = rows.find((z) => z.mode === 'jets' && eq(z, r))
      return {
        k: r.vehicle,
        x: (r.matched[1].kg_2000 / a.readings[1].kg_2000 - 1) * 100,
        y: (r.bracket_ticks[1] / b.bracket_ticks[1] - 1) * 100,
      }
    })
  const select = t < c.voice[2] ? null : t < c.voice[3] ? 0 : 2
  const graph = plot(174, 278, 909, 529, [-105, 110], [-36, 76], {
    xt: [-100, -75, -50, -25, 0, 25, 50, 75, 100],
    yt: [-30, -15, 0, 15, 30, 45, 60, 75],
    xlabel: '给足 18 秒，耗剂改变量   /   %',
    ylabel: '各自缩时，用时改变量   /   %',
  })
  const { X, Y } = graph
  if (select != null) {
    let b = select === 0 ? Y(-36) : Y(0),
      top = select === 0 ? Y(0) : Y(76)
    filled(graph.l, top, X(0) - graph.l, b - top, color(select === 0 ? sea : gold, 0.105))
  }
  line(graph.l, Y(0), graph.r, Y(0), pale, 2)
  line(X(0), graph.y, X(0), graph.b, pale, 2)
  let tally = [
    [0, 0],
    [0, 0],
    [0, 0],
  ]
  for (let [i, r] of records.entries()) {
    let group = Math.sign(r.y) + 1,
      side = Number(r.x >= 0)
    tally[group][side]++
    let selected = select === null || (group === select && !side)
    const hue = scheme[fleet.indexOf(r.k)]
    save(phase(t, 0.35 + i * 0.024, 0.8 + i * 0.024) * (selected ? 1 : 0.26))
    circ(X(r.x), Y(r.y), selected ? 8.5 : 6.8, black)
    circ(X(r.x), Y(r.y), selected ? 7 : 5.3, hue, selected && select !== null ? 0 : 3)
    back()
  }
  for (let [i, k] of fleet.entries()) {
    let x = [118, 284, 449, 607, 804][i]
    circ(x, 161, 7.7, scheme[i])
    txt(rigs[k].name, x + 22, 160, 25, pale, 500)
  }
  save(phase(t, 4.5, 5.3))
  beam(577, 342, 241, 342, sea, 4)
  txt('更省推进剂', 409, 309, 25, sea, 700, 'center')
  back()
  save(phase(t, 8.5, 9.7))
  beam(1020, 636, 1020, 764, blue, 4)
  txt('更快', 1000, 731, 26, blue, 700, 'right')
  back()
  halfLine(1155, 162, 717)
  tag('固定幅度协同与仅喷口', 1210, 167)
  num(records.length + ' / 130', 1219, 278, 64, white)
  txt('两种方案都可用', 1827, 287, 25, pale, 500, 'right')
  for (let j = 0; j < 2; j++) {
    txt(j ? '耗剂增加' : '耗剂减少', 1510 + j * 211, 400, 28, grey, 500, 'center')
  }
  for (let i = 0; i < 3; i++) {
    const y = 485 + i * 105
    txt(
      ['协同更快', '用时相同', '协同更慢'][i],
      1209,
      y,
      30,
      i === select ? white : pale,
      i === select ? 700 : 500,
    )
    for (let j = 0; j < 2; j++) {
      const x = 1510 + j * 211,
        lit = i === select && j === 0,
        c = i === 0 ? sea : gold
      filled(x - 102, y - 49, 203, 98, color(lit ? c : grey, lit ? 0.19 : 0.076))
      num(tally[i][j], x, y, lit ? 59 : 43, lit ? c : pale, 'center', lit ? 700 : 500)
    }
  }
  txt('另有 14 个协同候选未通过', 1211, 833, 27, grey)
  txt('分配失败 8 个，姿势冲突 6 个', 1211, 886, 25, grey)
  header(c, '固定幅度试验  /  一点一个任务')
}
export async function inertia(c, t) {
  const r = (await read('authority')).results.filter((q) => q.vehicle === 'ball' && !q.arms_only)
  const v = [0, 0.05].map((a) => r.find((q) => q.shifted_fraction === a))
  const rotate = phase(t, 1.5, 7.5)
  const body = t > 2.5,
    part = phase(t, 2.6, 5.4)
  const k = 'ball'
  await draw(
    { key: k, mechanics: body, time: 0 },
    {
      x: 20,
      y: 200,
      w: 894,
      h: 537,
      target: [4, 0, -0.28],
      span: 23,
      axis: [0.18, -1, 0.54],
      turn: rotate * 0.99 + 0.32 * phase(t, 8, 21),
      ortho: true,
      halo: blue,
      haze: 0.115,
      after(a, l) {
        if (!body) return
        const U = l.project(a.hull.position.clone())
        for (let name of ['fore_l', 'fore_r']) {
          const p = V([3.77, 0, 0]).applyMatrix4(a.frames.get(name))
          const [x, y] = l.project(p.applyQuaternion(a.hull.quaternion).add(a.hull.position))
          const f = clamp(1 - 24 / Math.hypot(x - U[0], y - U[1]))
          beam(U[0], U[1], lerp(U[0], x, f), lerp(U[1], y, f), color(gold, 0.85), 4, 17)
          const u = lerp(U[0], x, part),
            v = lerp(U[1], y, part)
          glow(u, v, 46, '#ffb84999', '#ffb84900')
          marker(u, v, gold, 12)
        }
        reticle(U[0], U[1], white, 14)
      },
    },
  )
  id(k, 75, 162, blue)
  txt(body ? '质量转移示意' : '初始姿态', 878, 163, 28, pale, 500, 'right')
  halfLine(945, 164, 762)
  readout(81, 798, 769, '整机质量', '25,000 kg', white)
  readout(81, 883, 769, '每条前臂增加', format(part * 625, 0) + ' kg', gold)
  tag('初姿的最弱方向', 1039, 167, sea)
  key(1050, 260, '原配重', blue)
  key(1333, 260, '前臂增重后', gold)
  for (let i = 0; i < 2; i++) {
    const y = 368 + i * 287
    const list = v.map((q) => q[i ? 'acceleration_deg_s2' : 'speed_deg_s'].semiaxes.at(-1))
    txt(i ? '起动角加速度   /   (°/s²)' : '机身角速率   /   (°/s)', 1047, y, 30, pale, 500)
    for (let j = 0; j < 2; j++) {
      const yy = y + 78 + j * 65,
        f = j ? phase(t, i ? 11.68 : 6.42, i ? 13.17 : 7.93) : 1
      bar(1048, yy - 12, 611, 24, list[j] * f, 18, j ? gold : blue)
      save(f)
      num(format(list[j]), 1816, yy, 37, j ? gold : blue, 'right', 600)
      back()
    }
    const col = i ? fire : sea
    save(phase(t, 15.8, 17))
    num((i ? '' : '+') + format((list[1] / list[0] - 1) * 100, 1) + '%', 1812, y, 40, col, 'right')
    back()
  }
  txt('按额定值归一化，输入向量长度不超过 1', 1043, 914, 26, grey)
  header(c, '质量平分给两条前臂  /  总质量不变')
}
