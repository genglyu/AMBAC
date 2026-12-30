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
  ticks,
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
import { draw, halfLine, file, rigs, fitted, rail, trail, plane } from './view.js'
import {} from './chart.js'
const fleet = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
const scheme = [sea, blue, gold, fire, '#d7aef3']
const facts = (k) => file('measure/' + k + '.json')
const playback = (k) => file('new/' + k + '.json')
const axis = (k) =>
  k === 'zeong' ? [0.89, -0.78, 0.17] : k === 'oggo' ? [1, -0.33, 0.16] : [0.86, -1, 0.31]
async function rows(which, fraction, lift = 0) {
  const cards = []
  for (let [i, k] of fleet.entries()) {
    let z = which === 'closed' ? await playback('closed-' + k) : (await playback(k))[which]
    let duration = z.summary.time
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
    header(c, '样条方案  /  要求复位  /  动作进度对齐')
  } else {
    const [turns, s, p, e] = await Promise.all(['maneuvers', 'sphere', 'practice', 'expanded'].map(facts))
    const paths = (await facts('repath')).results
    const all = [...s.results, ...p.results, ...e.results],
      w = e.stages[3].witness
    const focus = t < 15.1 ? 0 : t < 19.42 ? 3 : 4
    const k = fleet[focus],
      data = (await playback(k)).rated
    const duration = data.summary.time
    const start = [11.7, 0, 0, 15.1, 19.42][focus],
      stop = [15.1, 0, 0, 19.42, c.frames / 30][focus]
    await fitted(
      { key: k, which: 'rated', time: clamp((t - start) / (stop - start)) * duration },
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
      const z = turns.vehicles[k].trials.rated.refined
      const n = ticks(26, (j) => {
        const name = k + '-' + String(j).padStart(2, '0')
        if (all[w[name]].on_time) return true
        const row = paths.find((p) => p.key === name)
        if (!row) throw Error('Missing path check ' + name)
        return row.passed && row.ticks <= 450
      }).filter(Boolean).length
      const y = 326 + i * 105
      line(747, y - 54, 1812, y - 54, color(muted, 0.39), 1.7)
      if (i === focus) filled(747, y - 53, 1064, 104, color(scheme[i], 0.08))
      txt(rigs[k].name, 760, y, 33, white, 600)
      mono(n + ' / 26', 1223, y, 33, n === 26 ? sea : gold, 'right', 600)
      save(phase(t, 13.9 + i * 0.1, 14.5 + i * 0.1))
      mono(format(z.peak_power_kW, 0) + ' kW', 1554, y, 31, white, 'right')
      mono(format(z.work_kJ, 0) + ' kJ', 1796, y, 31, white, 'right')
      back()
    }
    txt('按时数来自 26 个方向，功率与功来自左侧目标', 1801, 877, 25, pale, 500, 'right')
    txt('各机独立缩放，动作时长按镜头调整', 1801, 925, 25, grey, 500, 'right')
    header(c, '纯肢体样条  /  重规划后  /  时限 18 s')
  }
}

export async function close(c, t) {
  if (t < 8.67) {
    const u = clamp((t - 0.14) / 7.39)
    const cards = await rows('rated', u)
    for (let { x, u: center, duration, col } of cards) {
      num(format(duration) + ' s', center, 762, 56, col, 'center')
      band(x + 12, 842, 306, duration * u, 18, col, [[18]])
    }
    txt('从静止到撤力，另加 2 秒无驱动滑行复核', 960, 926, 31, pale, 500, 'center')
    header(c, '样条方案  /  同一斜轴 30°  /  进度对齐')
  } else if (t < 15.6) {
    const q = (t - 8.67) / (15.6 - 8.67)
    const m = await playback('observed-single')
    const bottom = 8.67
    for (let [j, k] of ['ball', 'zaku', 'zeong'].entries()) {
      let x = 640 * j,
        color0 = [sea, blue, gold][j]
      if (j) halfLine(x, 183, 669)
      save(phase(t, bottom + j * 1.54, bottom + 0.48 + j * 1.54))
      txt(['换方向', '换装备', '缺一条手臂'][j], x + 320, 236, 39, color0, 700, 'center')
      const dt = clamp((q - j * 0.21) / (1 - j * 0.21))
      if (j === 0) {
        const timing = (await playback('ball')).rated.summary.time
        await fitted(
          { key: k, time: timing * dt },
          {
            x: x + 23,
            y: 322,
            w: 581,
            h: 416,
            axis: axis(k),
            halo: color0,
            haze: 0.1,
            dial: [477, 321, 53],
          },
          timing,
          13,
          0.95,
        )
      } else if (j === 1) {
        await draw(
          { key: k, mode: 'ground', which: 'launcher', time: 3.1 + dt * 4.7 },
          {
            x: x + 23,
            y: 312,
            w: 581,
            h: 430,
            axis: [0.43, -1, 0.225],
            span: 26.9,
            ortho: true,
            halo: color0,
            haze: 0.11,
            behind(a, l) {
              plane(l, { center: [a.origin[0], 0, 0], z: 0, step: 4, polar: false, r: 19 })
            },
            target: (a) => [a.origin[0] + 1.48, 0, a.origin[2] + 0.83],
          },
        )
      } else {
        await fitted(
          { key: k, which: 'observed-single', mechanics: true, time: dt * m.summary.time },
          {
            x: x + 23,
            y: 316,
            w: 581,
            h: 431,
            axis: [0.76, 1, 0.32],
            halo: color0,
            haze: 0.12,
          },
          m.summary.time,
          23,
          0.92,
        )
      }
      txt(['重查可达性与用时', '重估惯量与负荷', '重新分配动作'][j], x + 320, 830, 31, white, 500, 'center')
      back()
    }
    header(c, '动作节选  /  各自调整时长  /  缺损显示惯性模型')
  } else {
    const u = clamp((t - 15.6) / 11.91)
    const time = 8 + 16 * u,
      last = phase(u, 0.47, 0.73),
      slope = phase(t, 16.6, 22.6)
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
    if (t < 21.92) {
      save(1 - phase(t, 20.56, 21.91))
      tag('横向合力  /  改变质心航迹', 86, 98, sea)
      txt('横截面半径 32 m', 85, 171, 34, white, 600)
      mono('1.34×', 1804, 97, 26, grey, 'right')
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
    tag('五机构型  /  多体动力学仿真', 99, 233, sea)
    num('AMBAC', 81, 381, 186, white, 'left', 750)
    txt('肢体转姿与喷口协同', 96, 541, 64, pale, 600)
    save(phase(t, 23.1, 24.14))
    line(102, 666, 778, 666, color(grey, 0.49), 2)
    txt('动力学   MuJoCo       控制   织翎', 101, 730, 30, pale, 500)
    txt('合成旁白   Kokoro       画面为仿真回放', 102, 792, 26, grey, 500)
    back()
    back()
  }
}
