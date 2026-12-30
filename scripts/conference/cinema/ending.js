import {
  save,
  back,
  line,
  filled,
  clamp,
  num,
  mono,
  txt,
  tag,
  phase,
  lerp,
  color,
  header,
  band,
  stamp,
  white,
  grey,
  gold,
  pale,
  sea,
  blue,
  fire,
  muted,
  format,
  gradient,
} from './ink.js'
import { draw, halfLine, file, rigs, fitted, rail, trail } from './view.js'
const fleet = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
const scheme = [sea, blue, gold, fire, '#d7aef3']
const facts = (k) => file('measure/' + k + '.json')
const playback = (k) => file('new/' + k + '.json')
const axis = (k) =>
  k === 'zeong' ? [0.89, -0.78, 0.17] : k === 'oggo' ? [1, -0.33, 0.16] : [0.86, -1, 0.31]
async function rows(which, fraction, lift = 0) {
  const cards = []
  for (let [i, k] of fleet.entries()) {
    let z =
      which === 'closed' ? await playback('closed-' + k) : (await playback('fuel-' + k)).active
    let duration = which === 'closed' ? z.summary.time : 18
    let x = i * 364 + 65
    let h = which === 'closed' ? 382 : 460
    const state = await fitted(
      { key: k, time: fraction * duration, which },
      {
        x,
        y: 244 + lift,
        w: 334,
        h,
        halo: scheme[i],
        haze: 0.12,
        axis: axis(k),
      },
      duration,
      23,
      0.957,
    )
    txt(rigs[k].name, x + 166, 183 + lift, 33, white, 600, 'center')
    cards.push({ x, u: x + 166, z, duration, col: scheme[i], k, ...state })
  }
  return cards
}
export async function design(c, t) {
  if (t < 11.7) {
    const u = clamp((t - 0.44) / 10.53)
    const cards = await rows('closed', u)
    for (let { x, k, col, duration } of cards) {
      const first = (await playback(k)).rated.summary.time
      num(format(duration) + ' s', x + 167, 699, 49, duration > 18 ? fire : sea, 'center')
      mono('+' + format(duration - first) + ' s', x + 167, 765, 31, pale, 'center')
      band(x + 40, 823, 254, u, 1, col)
    }
    txt('上排是转姿并复位的总时长，下排是相对自由末姿增加的用时', 960, 926, 31, pale, 500, 'center')
    header(c, '初期样条  /  要求复位  /  动作进度对齐')
  } else {
    const [turns, records] = await Promise.all(['showcase', 'selection'].map(facts))
    const focus = t < 15.1 ? 0 : t < 19.42 ? 3 : 4
    const k = fleet[focus],
      selection = turns.vehicles[k].limbs
    const duration = selection.ticks / 25
    const which = selection.source.startsWith('spline/')
      ? 'rated'
      : 'observed-joint-' + k + '-limbs'
    const start = [11.7, 0, 0, 15.1, 19.42][focus],
      stop = [15.1, 0, 0, 19.42, c.frames / 30][focus]
    await fitted(
      { key: k, which, time: clamp((t - start) / (stop - start)) * duration },
      {
        x: 47,
        y: 204,
        w: 596,
        h: 563,
        axis: axis(k),
        halo: scheme[focus],
        haze: 0.125,
      },
      duration,
      32,
      0.971,
    )
    txt(rigs[k].name, 339, 163, 38, white, 600, 'center')
    txt('纯肢体  /  斜轴 30°', 340, 832, 30, scheme[focus], 500, 'center')
    mono(format(duration) + ' s', 339, 905, 47, white, 'center', 600)
    halfLine(683, 138, 787)
    const labels = ['机体', '按时方向', '峰值正功率', '正功']
    for (let [j, txt1] of labels.entries())
      txt(txt1, [761, 1220, 1552, 1796][j], 202, 28, pale, 500, j ? 'right' : 'left')
    for (let [i, k] of fleet.entries()) {
      const z = turns.vehicles[k].limbs
      const n = records.vehicles[k].filter(({ choices }) => {
        const clock = choices.limbs?.ticks
        if (clock != null && clock <= 0) throw Error('Invalid slew duration')
        return clock > 0 && clock <= 450
      }).length
      const y = 326 + i * 105
      line(747, y - 54, 1812, y - 54, color(muted, 0.39), 1.7)
      if (i === focus) filled(747, y - 53, 1064, 104, color(scheme[i], 0.08))
      txt(rigs[k].name, 760, y, 33, white, 600)
      mono(n + ' / 26', 1223, y, 33, n === 26 ? sea : gold, 'right', 600)
      save(phase(t, 13.9 + i * 0.1, 14.5 + i * 0.1))
      mono(format(z.peak_kW, 0) + ' kW', 1554, y, 31, white, 'right')
      mono(format(z.work_kJ, 0) + ' kJ', 1796, y, 31, white, 'right')
      back()
    }
    txt('按时数来自 26 个方向，功率与功来自左侧目标', 1801, 877, 25, pale, 500, 'right')
    txt('各机独立缩放，动作时长按镜头调整', 1801, 925, 25, grey, 500, 'right')
    header(c, '纯肢体  /  扩展搜索  /  时限 18 s')
  }
}

export async function close(c, t) {
  const transition = c.voice[2] - 0.17,
    finish = c.frames / 30
  const flight = finish - 9.8
  if (t < transition) {
    const u = clamp((t - 0.26) / (transition - 1.2))
    const cards = await rows('fuel-active', u, -24)
    const cases = (await facts('fuel')).rated.example
    for (let { k, u: center } of cards) {
      const row = cases[k]
      const units = (v) => format(v / 1e3, 2)
      const saving = row.selected_Ns === 0 ? '关阀' : units(row.selected_Ns)
      mono(units(row.baseline_Ns) + '  →  ' + saving, center, 736, 32, sea, 'center', 600)
      mono(
        units(row.base_work_kJ) + '  →  ' + units(row.selected_work_kJ),
        center,
        805,
        32,
        gold,
        'center',
        600,
      )
    }
    txt('关节锁定  →  关节参与', 84, 909, 30, pale, 600)
    txt('姿控冲量  /  kN·s', 960, 909, 30, sea, 600, 'center')
    txt('正机械功  /  MJ', 1832, 909, 30, gold, 600, 'right')
    header(c, '全程总量   /   同一目标   /   ' + stamp(u * 18) + '  ·  18 s')
  } else if (t < flight) {
    const q = clamp((t - transition) / (flight - transition - 0.21))
    for (let [j, i] of [3, 30, 45].entries()) {
      const x = 640 * j,
        hue = [blue, sea, gold][j]
      if (j) halfLine(x, 183, 669)
      const id = j
        ? 'observed-skill-nearby-' + i + '-' + (j === 2 ? 'closest' : 'transfer')
        : 'learning-3-transfer'
      const z = await playback(j ? id : 'response-' + id)
      const duration = j ? z.summary.time : z.t.at(-1)
      const time = duration * q
      const state = j
        ? { key: z.summary.vehicle, which: id, time, armMask: true }
        : { key: 'rx78', which: id, mode: 'line', time }
      txt(['推着未知物体', '左臂缺损', '右臂缺损'][j], x + 320, 209, 39, hue, 700, 'center')
      await fitted(
        state,
        {
          x: x + 24,
          y: 269,
          w: 586,
          h: 431,
          axis: [
            [0.53, -1, 0.3],
            [0.57, 1, 0.23],
            [0.64, -1, 0.19],
          ][j],
          halo: hue,
          haze: 0.14,
        },
        duration,
        24,
        0.92,
      )
      txt(['更新载荷估计', '练习路径更快', '原路径更快'][j], x + 320, 774, 32, white, 600, 'center')
      const updated = !j && z.reviews.filter((r) => r.updated && r.t_s <= time).at(-1)
      const message = j
        ? stamp(duration)
        : updated
          ? '更新 ' + format(updated.payload_kg, 0) + ' kg'
          : time >= z.estimate.com_time_s
            ? '初估 ' + format(z.estimate.payload_kg, 0) + ' kg'
            : '试探中'
      mono(message, x + 320, 859, 40, hue, 'center', 600)
    }
    header(c, '推物与单臂转姿  /  进度对齐  /  各自缩放')
  } else {
    const u = clamp((t - flight) / (finish - flight))
    const time = 8 + 16 * u,
      last = phase(u, 0.39, 0.65),
      slope = phase(u, 0.01, 0.57)
    await draw(
      { key: 'rx78', mode: 'space', which: 'barrel', time },
      {
        axis: [0.4, -1, 0.35],
        turn: lerp(-0.68, 1.61, slope),
        span: lerp(29.8, 36, slope) - 4 * last,
        halo: blue,
        haze: 0.135,
        cx: lerp(900, 1383, slope),
        cy: 536,
        target: (a) => a.origin,
        behind(a, l) {
          let alpha = 1 - 0.79 * last
          save(alpha)
          rail(l, a, { height: -45, wide: 80, long: 275, step: 29, labels: false })
          trail(l, a.z, time, a.z.com, sea, { prior: 4, width: 5 })
          back()
        },
      },
    )
    if (u < 0.53) {
      save(1 - phase(u, 0.37, 0.53))
      tag('横向合力  /  改变质心航迹', 86, 98, sea)
      txt('横截面半径 32 m', 85, 171, 34, white, 600)
      mono(format(16 / (finish - flight)) + '×', 1804, 97, 26, grey, 'right')
      back()
    }
    save(last)
    filled(
      0,
      0,
      1312,
      1080,
      gradient(0, 0, 1312, 0, [
        [0, '#07101efa'],
        [0.6, '#08121bd1'],
        [1, '#09132100'],
      ]),
    )
    tag('面向未知构型与载荷', 99, 233, sea)
    num('AMBAC', 81, 381, 186, white, 'left', 750)
    txt('自主学习型姿态控制', 96, 541, 64, pale, 600)
    save(phase(u, 0.56, 0.68))
    line(102, 666, 778, 666, color(grey, 0.49), 2)
    txt('多体仿真   MuJoCo       控制框架   织翎', 101, 730, 30, pale, 500)
    txt('合成旁白   Kokoro       画面为仿真回放', 102, 792, 26, grey, 500)
    back()
    back()
  }
}
