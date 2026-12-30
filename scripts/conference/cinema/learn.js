import { stamp } from './ink.js'
import {
  save,
  back,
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
  beam,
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
  zh,
  code,
} from './ink.js'
import { at, readAt, draw, halfLine, reticle, V, file, fitted, readout } from './view.js'
import { plot, bar, key } from './chart.js'
const signals = () => file('measure/signals.json')
const lineCase = (name) => file('new/response-' + name + '.json')
function loadReport(z, t) {
  const candidates = z.reviews.filter((r) => r.updated && r.t_s <= t + 1e-7)
  return candidates.at(-1)?.payload_kg ?? (t < 0.24 ? null : z.estimate.payload_kg)
}
function direction(a, l, hue) {
  const ball = V(at(a, 'cargo')),
    end = V(at(a, 'anchor'))
  let force = at(a, 'force')
  const vector = end
    .clone()
    .sub(ball)
    .normalize()
    .multiplyScalar(force / 1550)
  const x = l.project(ball)
  const u = l.project(ball.clone().add(vector))
  beam(x[0], x[1] - 15, u[0], u[1] - 15, black, 12, 28)
  beam(x[0], x[1] - 15, u[0], u[1] - 15, hue, 7, 23)
}
export async function tow(c, t) {
  const weak = t >= 19.5
  const detail = t >= 6.77
  const dt = weak
    ? clamp((t - 19.5) * 0.31, 0, 2.12)
    : detail
      ? clamp((t - 6.77) * 0.117, 0, 1.4)
      : clamp((t - 0.36) * 0.22, 0, 1.4)
  const names = weak ? ['weak-damping'] : ['tow', 'push']
  for (const [j, k] of names.entries()) {
    const z = await lineCase(k)
    const push = j === 1,
      col = push ? gold : sea
    const x = 960 * j,
      T = z.t.at(-1)
    const s = { key: 'rx78', mode: 'line', which: k, time: dt }
    const lens = {
      x: x + 45,
      y: 205,
      w: 868,
      h: detail ? 326 : 490,
      axis: detail ? [0, -1, 0.28] : [-0.75, -0.81, 0.47],
      halo: col,
      haze: 0.135,
      ortho: true,
    }
    let center = weak ? [-2.2, -5.7, 0] : [2.38, -3.11, -1.36]
    if (!detail) {
      await fitted(
        s,
        {
          ...lens,
          after(a, l) {
            const [x, y] = l.project(at(a, 'cargo'))
            reticle(x, y, col, 21)
            line(x - 22, y, x - 147, y - 59, col, 2)
            txt('负载', x - 159, y - 61, 26, col, 500, 'right', 146, zh, 4)
          },
        },
        T,
        9,
        0.94,
      )
    } else {
      await draw(s, {
        ...lens,
        target: center,
        span: weak ? 2.68 : 2.48,
        after(a, l) {
          direction(a, l, col)
          const [x, y] = l.project(at(a, 'cargo'))
          const [u, v] = l.project(at(a, 'anchor'))
          reticle(u, v, white, 8)
          txt(weak ? '有初速度的物体' : '物体', x, y - 69, 25, white, 500, 'center', 206, zh, 4)
          txt('右手连接点', u - 25, v + 68, 25, white, 500, 'center', 180, zh, 4)
          line(x, 296, u, 296, color(pale, 0.83), 2)
          line(x, 286, x, 306, pale, 2)
          line(u, 286, u, 306, pale, 2)
          txt(format(at(a, 'distance'), 3) + ' m', (x + u) / 2, 266, 26, white, 600, 'center', 175, code, 4)
        },
      })
    }
    tag(weak ? '另一场拖拽  /  含阻尼' : push ? '推杆  /  只传压力' : '拖绳  /  只传拉力', x + 75, 166, col)
    mono(stamp(dt), x + 879, 168, 34, white, 'right', 600)
    const val = loadReport(z, dt)
    const F = readAt(z, 'force', dt)
    if (detail) {
      const q = plot(x + 184, 608, 664, 139, [0, T], [0, 2000], {
        xt: weak ? [0, 0.5, 1, 1.5, 2] : [0, 0.35, 0.7, 1.05, 1.4],
        yt: [0, 1000, 2000],
        ylabel: '连接力大小   /   N',
      })
      q.draw(z.t, z.force.map(Math.abs), col, dt)
      q.guide(dt)
      line(q.l, q.Y(z.request.goal.force_N), q.r, q.Y(z.request.goal.force_N), color(pale, 0.9), 2, [5, 7])
      txt('时间  /  s', x + 867, 814, 23, pale, 400, 'right')
      mono(format(Math.abs(F), 0) + ' N', x + 842, 571, 30, col, 'right', 600)
    } else {
      txt(push ? '推触  /  压缩' : '拖拽  /  拉伸', x + 82, 770, 29, pale, 500)
      num(format(Math.abs(F), 0) + ' N', x + 863, 770, 46, col, 'right')
    }
    readout(x + 80, 889, 406, '估计质量', val === null ? '—' : format(val, 1) + ' kg', col)
    readout(x + 537, 889, 344, '设定', format(z.scene.attachment.mass_kg, 0) + ' kg', grey)
  }
  if (weak) {
    const z = await lineCase(names[0]),
      proposal = z.replans[0]
    const at = proposal.at_ns / 1e9
    tag('由新观测触发推演', 1042, 171, white)
    const entries = [
      [0.24, '初次拟合', '未识别出阻尼'],
      [0.8, '观测到速度相关误差', '提出带阻尼的模型'],
      [at, '新读数再次支持', '重试六种方案'],
      [at + 0.04, '读取下一拍', '继续局部控制'],
    ]
    for (let j = 0; j < entries.length; j++) {
      const [v, label, result] = entries[j],
        y = 319 + j * 128,
        active = dt >= v - 1e-6
      if (j < 3) line(1060, y + 10, 1060, y + 124, color(grey, 0.51), 2)
      circ(1060, y, 10, active ? sea : muted)
      mono(format(v) + ' s', 1103, y, 32, active ? white : grey)
      txt(label, 1299, y, 27, active ? white : grey, 600)
      save(phase(dt, v - 0.001, v + 0.06))
      txt(result, 1299, y + 47, 26, sea, 500)
      back()
    }
    save(phase(dt, at, at + 0.14))
    readout(1050, 843, 755, '阻尼估计', format(proposal.estimate.damping_Ns_m, 1) + ' N·s/m')
    readout(1050, 911, 755, '仿真设定', format(z.scene.attachment.damping_Ns_m, 1) + ' N·s/m', pale)
    back()
  }
  halfLine(960, 137, 778)
  header(
    c,
    weak ? '模型更新  /  0.31×' : detail ? '箭头为物体所受连接力  /  0.117×' : '缺左臂后剩 16 轴  /  0.22×',
  )
}
const scoreNames = {
  full: '遍历六项',
  projection: '冻结构型近似',
  linear: '线性排序',
  generate: '小模型生成',
}
const scoreColor = { full: grey, linear: gold, projection: blue, generate: sea }
function activations(data, t, x, y, w, h, k) {
  const cols = k ? 4 : 5
  const rows = Math.ceil(data.length / cols)
  const cell = Math.min(w / cols, h / rows),
    side = cell * 0.74
  const xx = x + w * 0.5 - cols * cell * 0.5,
    yy = y + h * 0.5 - rows * cell * 0.5
  for (let [i, a] of data.entries()) {
    const val = k === 0 ? Math.tanh(a) : a
    const qx = xx + (i % cols) * cell,
      qy = yy + Math.floor(i / cols) * cell
    filled(qx, qy, side, side, '#223647')
    save(phase(t, 0.23 + i * 0.022, 0.59 + i * 0.022))
    filled(qx, qy, side, side, color(val < 0 ? gold : blue, Math.pow(Math.abs(val), 0.68)))
    back()
  }
}
export async function learned(c, t) {
  const data = await signals()
  if (t < 14.55) {
    const idx = t < 9.32 ? 0 : t < 11.72 ? 1 : 2
    let q = data.trials[idx],
      out = q.layers.at(-1)
    tag(['拖拽示例', '推触示例', '带阻尼的拖拽示例'][idx], 78, 172, sea)
    txt('亮度表示响应大小', 1821, 173, 27, pale, 500, 'right')
    for (let i = 0; i < 3; i++) {
      const x = 100 + 400 * i
      const layer = q.layers[i]
      activations(layer, t - 1.83 * i, x, 311, 280, 473, i)
      txt(i ? '隐藏层 ' + i : '输入', x + 140, 274, 31, pale, 600, 'center')
      num(layer.length, x + 140, 815, 45, white, 'center')
      save(phase(t, 1.4 + i * 1.86, 1.94 + i * 1.86))
      beam(x + 298, 537, x + 381, 537, i === 2 ? sea : grey, 4, 15)
      back()
    }
    for (let [j, s] of ['动作时长', '惯性分配权重', '余量模式'].entries()) {
      let y = 329 + j * 174
      save(phase(t, 5.68 + j * 0.54, 6.26 + j * 0.54))
      tag(s, 1344, y, sea)
      num(
        [q.duration + ' 拍', q.share + '%', out[2] >= 0 ? '启用' : '关闭'][j],
        1783,
        y + 67,
        56,
        white,
        'right',
      )
      back()
    }
    key(85, 914, '正响应', blue, 25)
    key(277, 914, '负响应', gold, 25)
    txt('输出后仍须推演和复核', 1810, 914, 30, sea, 600, 'right')
    header(c, '生成器  /  ' + data.parameters.toLocaleString('en-US') + ' 个参数')
  } else {
    tag('高达  /  完好或缺左臂  /  转角 0.75° 至 7.5°', 83, 163)
    for (let [j, k] of ['full', 'generate'].entries()) {
      let x = 87 + j * 919,
        series = data.summary[k],
        seen = series.outcomes.success
      let col = j ? sea : blue
      const current = t - [19.87, 14.9][j]
      save(phase(current, 0.14, 0.75))
      txt(scoreNames[k], x, 284, 35, pale, 600)
      num(seen + ' / 1,000', x + 786, 286, 55, col, 'right')
      let n = Math.floor(1000 * phase(current, 0.31, 2.93))
      for (let i = 0; i < 1000; i++) {
        const u = x + (i % 40) * 19.8,
          v = 373 + Math.floor(i / 40) * 19.8
        const passed = i < seen,
          missed = i === 999
        filled(u, v, 16, 16, i >= n ? '#1c3242' : passed ? col : missed ? muted : fire)
        if (i >= n || passed) continue
        g.strokeStyle = white
        g.lineWidth = 2
        g.strokeRect(u - 1, v - 1, 18, 18)
      }
      txt(
        '通过 ' +
          seen +
          '   ·   失败 ' +
          (series.outcomes.failure || 0) +
          '   ·   未知 ' +
          series.outcomes.unknown,
        x,
        922,
        27,
        white,
        500,
      )
      back()
    }
    halfLine(950, 222, 693)
    header(c, '同一批 1,000 个任务  /  按结果分组')
  }
}
export async function learncost(c, t) {
  const data = await signals(),
    z = data.paired
  tag('生成器相对遍历六项的变化', 75, 169, sea)
  const r = plot(337, 302, 535, 440, [-11, 7], [0, 5], {
    xt: [-10, -8, -6, -4, -2, 0, 2, 4, 6],
    xlabel: '共同通过 998 对   /   相对变化  %',
  })
  line(r.X(0), r.y, r.X(0), r.b, white, 2.3)
  const names = ['综合代价', '关节正功', '峰值力矩占比', '关节累计行程', '驱动时长']
  const sequence = [1, 3, 2, 4, 0]
  for (let j = 0; j < 5; j++) {
    const i = sequence[j],
      y = r.Y(4.5 - j),
      x = r.X(100 * z.fraction[i])
    const [l, h] = z.interval.map((v) => r.X(100 * v[i]))
    const col = i === 2 ? fire : i === 4 ? grey : sea
    txt(names[i], 74, y, 28, pale, 500)
    save(phase(t, [2.5, 4.7, 7.8, 9.4, 10.2][j], [3.3, 5.5, 8.8, 10.1, 10.9][j]))
    line(l, y, h, y, col, 5)
    for (let u of [l, h]) line(u, y - 11, u, y + 11, col, 2.5)
    circ(x, y, 9, col)
    const a = i === 2 || i === 4
    mono(
      (z.fraction[i] >= 0 ? '+' : '') + format(100 * z.fraction[i]) + '%',
      a ? l - 16 : h + 16,
      y,
      27,
      col,
      a ? 'right' : 'left',
      700,
    )
    back()
  }
  txt('点为配对结果，线段为重采样 95% 区间', 80, 909, 27, grey)
  halfLine(943, 143, 780)
  tag('完整记录中的推演分支总数', 1025, 171, white)
  for (let [j, k] of ['full', 'generate', 'projection'].entries()) {
    let x = 1030,
      y = 349 + 147 * j,
      n = data.summary[k].forecasts
    save(phase(t, [0.35, 13.18, 17.1][j], [1.45, 14.25, 18.2][j]))
    bar(x, y, 716, 22, n, 5994, scoreColor[k], scoreNames[k], n.toLocaleString('en-US'))
    back()
  }
  save(phase(t, 16.98, 18.27))
  line(1027, 722, 1752, 722, color(grey, 0.35))
  txt('单独计时 80 项  /  生成器', 1029, 782, 27, grey)
  const s = data.timing.generate
  readout(1029, 849, 726, '读数到建议的中位数', format(s.frame_to_advice_ms[0]) + ' ms', sea)
  readout(1029, 919, 726, '超过 40 ms', s.frame_over_40ms + ' / 80', gold)
  back()
  header(c, '小角度  /  同一批复验  /  逐项比较')
}
