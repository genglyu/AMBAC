import { stamp } from './ink.js'
import {
  save,
  back,
  line,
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
  white,
  grey,
  gold,
  pale,
  sea,
  format,
} from './ink.js'
import { at, halfLine, file, fitted, readout, scaleRuler } from './view.js'
import { plot, bar } from './chart.js'
const data = (k) => file('measure/' + k + '.json')
const archive = (k) => file('new/observed-order-' + k + '.json')
const label = ['按轴夹角排序', '使用小模型排序']
export async function order(c, t) {
  if (t < c.voice[3]) {
    const time = Math.max(0, (t - 0.5) * 2.36)
    for (let [i, k] of ['shared', 'learned'].entries()) {
      let z = await archive(k),
        duration = z.summary.time
      const x = 960 * i,
        hue = i ? sea : gold,
        dt = Math.min(duration, time)
      const { a } = await fitted(
        { key: 'ball', which: 'observed-order-' + k, time: dt, mechanics: true },
        {
          x: x + 14,
          y: 205,
          w: 932,
          h: 462,
          halo: hue,
          haze: 0.15,
          axis: [0.55, -1, 0.38],
          dial: [765, 314, 53],
        },
        duration,
        23,
        0.92,
      )
      tag(label[i], x + 81, 168, hue)
      mono(stamp(dt), x + 869, 170, 38, white, 'right', 600)
      const axis = at(a, 'error')
      readout(
        x + 84,
        729,
        777,
        time >= duration ? '已撤力  /  末帧定格' : '离目标',
        format(axis, 3) + '°',
        hue,
      )
      const u = x + 88,
        w = 757
      scaleRuler(u, 852, w, 40, [{ value: dt, c: hue }], { mark: [18, '18 秒时限'], main: 5 })
      txt('时间  /  s', u + w, 934, 24, grey, 500, 'right')
    }
    halfLine(960, 149, 763)
    header(c, '铁球缺右臂  /  相同目标与初始观测  /  2.36×')
    return
  }
  const q = (await data('ranking')).studies.order
  const a = q.steps['5000'],
    b = q.comparison
  const v = t - c.voice[3]
  tag('共同通过的 201 对  /  5 ms 批次', 87, 177, white)
  halfLine(964, 144, 741)
  for (let [j, row] of [a.nearest, a.ordered].entries()) {
    const hue = j ? sea : gold
    save(phase(v, j * 0.36, j * 0.36 + 0.6))
    bar(91, 377 + j * 122, 702, 23, row.first, 201, hue, label[j], row.first + ' / 201')
    back()
  }
  txt('第一次即找到通过方案的任务', 88, 260, 29, pale, 600)
  save(phase(v, 3.53, 4.36))
  txt('尝试的起点总数', 90, 630, 29, pale, 600)
  for (let [j, row] of [a.nearest, a.ordered].entries()) {
    bar(91, 737 + j * 119, 702, 23, row.starts, 280, j ? sea : gold, label[j], row.starts)
  }
  back()
  tag('全部 240 个任务  /  两种步长都要通过', 1054, 177, white)
  txt('18 秒内完成', 1058, 268, 32, pale, 500)
  for (let j = 0; j < 2; j++) {
    const k = j ? 'right' : 'left',
      u = b.timely[k] + b.timely.both
    const hue = j ? sea : gold
    let y = 392 + j * 239
    save(phase(v, 5.65 + 0.98 * j, 6.73 + 0.98 * j))
    txt(label[j], 1056, y, 29, pale, 500)
    num(u + ' / 240', 1794, y, 54, hue, 'right')
    for (let i = 0; i < 240; i++)
      filled(1059 + 18.35 * (i % 40), y + 45 + 18.35 * Math.floor(i / 40), 15, 15, i < u ? hue : '#2a4051')
    back()
  }
  save(phase(v, 8.4, 9.13))
  txt('都按时 27 项   ·   仅按轴 13 项   ·   仅模型 9 项', 1051, 877, 29, white, 600)
  back()
  header(c, '单臂转姿  /  30°  /  其余 39 项未知')
}

export async function budget(c, t) {
  const first = c.voice[1],
    change = c.voice[2]
  if (t < change) {
    const q = (await data('rollouts')).studies.reuse.timing['5000'].frame_to_advice_ms
    tag('计算规划建议  /  78 对共同通过', 79, 169, white)
    const r = await archive('shared')
    await fitted(
      {
        key: 'ball',
        which: 'observed-order-shared',
        mechanics: true,
        time: clamp(t / change) * r.summary.time,
      },
      { x: 60, y: 230, w: 691, h: 524, axis: [0.76, -1, 0.24], halo: sea, haze: 0.1 },
      r.summary.time,
      18,
      0.93,
    )
    txt('铁球示例  /  动作进度缩放', 392, 815, 26, pale, 500, 'center')
    halfLine(798, 151, 762)
    txt('从最后一次读数到给出建议', 899, 260, 35, white, 600)
    for (let [j, k] of ['left', 'right'].entries()) {
      let hue = j ? sea : gold,
        b = q[k],
        y = 391 + 211 * j
      save(phase(t, j ? first + 0.35 : 0.3, j ? first + 1.41 : 1.2))
      txt(j ? '同一次决策只算一遍' : '重复推演', 910, y, 29, pale, 500)
      num(format(b.median / 1000, 3) + ' s', 1794, y, 55, hue, 'right')
      const w = 850
      filled(909, y + 59, w, 16, color(grey, 0.28))
      filled(909, y + 59, (w * b.median) / 2500, 16, hue)
      back()
    }
    save(phase(t, first + 4, first + 5))
    txt('指令、推演决定和仿真结果一致', 910, 803, 31, sea, 600)
    txt('各方法主机耗时中位数  /  积分步长 5 ms', 910, 878, 26, pale, 500)
    back()
    header(c, '单臂规划  /  90 个任务  /  两边均通过 78 项')
  } else {
    const d = await data('servo'),
      z = d.all
    tag('在运动中修正  /  回放仿真传感器记录', 78, 171, white)
    txt('仿真传感器  ·  933 条记录', 1810, 169, 27, pale, 500, 'right')
    const s = t - change
    const q = plot(180, 345, 811, 415, [0, 56], [0, 5], {
      xt: [0, 10, 20, 30, 40, 50],
      xlabel: '局部控制调用的耗时  /  ms',
    })
    q.guide(40, white)
    txt('40 ms 周期', q.X(40), q.y - 44, 28, white, 600, 'center')
    for (let [j, k] of ['all_gradients', 'filtered'].entries()) {
      let hue = j ? sea : gold,
        b = z[k],
        y = q.Y(j ? 1.32 : 3.64)
      let p = phase(s, 1 + j * 4, 2.83 + j * 4)
      save(p)
      txt(j ? '只算必要的梯度' : '计算全部距离梯度', q.l, y - 56, 28, pale, 500)
      line(q.X(b.ms.median), y, q.X(b.ms.p95), y, hue, 5)
      circ(q.X(b.ms.median), y, 10, hue)
      line(q.X(b.ms.p95), y - 16, q.X(b.ms.p95), y + 16, hue, 4)
      mono(format(b.ms.median), q.X(b.ms.median), y + 45, 28, hue, 'center')
      mono(format(b.ms.p95), q.X(b.ms.p95), y + 45, 28, hue, 'center')
      back()
    }
    txt('圆点为中位数，竖线为第 95 百分位', 180, 918, 28, grey, 500)
    halfLine(1097, 225, 702)
    txt('超过 40 ms', 1196, 313, 35, white, 600)
    for (let [j, k] of ['all_gradients', 'filtered'].entries()) {
      const y = 470 + 185 * j
      save(phase(s, 2.2 + 5.24 * j, 3.14 + 5.24 * j))
      num(z[k].late + ' / 3,604', 1797, y, 72, j ? sea : gold, 'right')
      back()
    }
    save(phase(s, 8.76, 9.66))
    txt('仍有超时  ·  不含读入和写出', 1195, 836, 32, white, 600)
    back()
    header(c, '优化前后 1,175,085 拍指令相同')
  }
}

export async function timed(c, t) {
  const study = (await data('deadline_test')).studies.timing
  const title = ['最近轴优先', '兼顾平均用时', '直接预测按时概率']
  const methods = ['shared', 'learned', 'due'],
    cols = [grey, gold, sea]
  const N = study.tasks
  const at = (t * 30) / c.frames
  tag('同一组五个起点  /  只换顺序', 80, 167)
  txt('独立抽取 ' + N + ' 个带噪声任务', 1815, 168, 28, pale, 500, 'right')
  for (let [j, k] of methods.entries()) {
    const x = 128 + 587 * j,
      z = study.methods[k],
      hue = cols[j]
    txt(title[j], x, 284, 35, white, 600)
    if (j) halfLine(x - 60, 245, 632)
    save(phase(at, 0.11 + j * 0.105, 0.18 + j * 0.105))
    num(z.timely + ' / ' + N, x, 397, 58, hue)
    const n = Math.min(N, Math.round(N * phase(at, 0.16 + j * 0.11, 0.36 + j * 0.11)))
    for (let i = 0; i < N; i++) {
      const px = x + (i % 30) * 15.5,
        py = 500 + Math.floor(i / 30) * 15.5
      filled(
        px,
        py,
        12.5,
        12.5,
        i < n ? (i < z.timely ? hue : i < z.passed ? '#426078' : '#1a3041') : '#172c3d',
      )
    }
    txt('18 秒内完成', x, 455, 26, hue, 500)
    txt('不限时共通过 ' + z.passed + ' 项', x, 859, 28, pale, 500)
    back()
  }
  txt('按结果分组，亮色为按时完成，蓝灰色为超时完成，深色为其余任务', 940, 930, 25, grey, 500, 'center')
  header(c, '30° 单臂转姿  /  双步长复核')
}
