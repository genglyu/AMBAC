import * as T from 'three'
import { V, clamp, phase, lerp, mix, draw3, interpolate } from './studio.js'
import {
  small,
  tx,
  line,
  num,
  stage,
  title,
  teal,
  mute,
  pale,
  blue,
  orange,
  rule,
  paper,
  red,
  box,
  poly,
  point,
  circle,
  axisChart,
  ink,
  timer,
  readout,
} from './draw.js'
import { val, caption, row, clock } from './ground.js'

const col = [orange, blue],
  sides = ['l', 'r']
function armData(a, x, y, w) {
  for (let j = 0; j < 2; j++) {
    const z = a.z.lines[sides[j]],
      c = col[j],
      b = y + j * 104
    tx(j ? '右缆' : '左缆', x, b, 30, c, 600)
    num(interpolate(z.paid, a.pair).toFixed(2) + ' m', x + w * 0.54, b, 39, paper, 'right')
    num(interpolate(z.force, a.pair).toFixed(2) + ' kN', x + w, b, 39, c, 'right')
    line([x, b + 29], [x + w, b + 29], rule)
  }
}
const tagSides = (p, a) => {
  for (const [i, s] of sides.entries()) {
    const r = p(interpolate(a.z.lines[s].end, a.pair)),
      k = i ? -1 : 1
    point(r, col[i], 6)
    poly([r, [r[0] + k * 34, r[1] - 42], [r[0] + k * 84, r[1] - 42]], col[i], 2)
    small(i ? '右' : '左', r[0] + k * 65, r[1] - 56, 26, col[i], 'center')
  }
}
export const special = {
  deploy({ t, u, m }) {
    const s = clock(u, [
      [0, 0],
      [0.31, 9.55],
      [0.57, 19.2],
      [0.66, 22.2],
      [1, 33.1],
    ])
    const a = m.zeong.pose('turn', 'turn', s, { fixed: true })
    stage(t, { focus: 575 })
    const zoom = phase(s, 0, 18) * (1 - 0.2 * phase(s, 23, 34))
    const p = draw3(a.object, {
      x: 544,
      y: 548,
      axis: [1, -0.2 + 0.32 * u, -0.1],
      turn: 0.1 * Math.sin(t * 0.18),
      target: [9 * zoom, 0, -1.7 - 3.4 * zoom],
      span: 31 + 14 * zoom,
    })
    tagSides(p, a)
    title('两只手分别飞向不同的方向')
    const x = 1110,
      w = 711
    small('放缆长度', x + w * 0.54, 268, 26, mute, 'right')
    small('拉力', x + w, 268, 26, mute, 'right')
    armData(a, x, 347, w)
    axisChart(x + 48, 604, w - 48, 182, {
      times: a.z.t,
      values: sides.map((l) => a.z.lines[l].force),
      min: 0,
      max: 20,
      labels: [0, 10, 20],
      names: ['左缆张力   kN', '右缆张力   kN'],
      colors: col,
      time: s,
    })
    timer(s, a.z.summary.time, 103, 897, 810)
    small(
      s < 6.2
        ? '两侧同时弹出，每侧冲量 16 kN·s'
        : s < 19
          ? '手部各有 4 个独立矢量喷口'
          : s < 22.2
            ? '两手在随母机转动的坐标系里驻留'
            : '收缆时，母机喷口补偿线缆反力',
      x,
      915,
      30,
      teal,
    )
  },
  wire({ t, u, m }) {
    const s = clock(u, [
      [0, 6.2],
      [0.19, 19.2],
      [0.38, 32],
      [0.45, 40],
      [0.55, 51],
      [0.66, 56.6],
      [0.87, 62.68],
      [1, 62.68],
    ])
    const a = m.zeong.pose('turn', 'turn', s, { fixed: u >= 0.447 }),
      z = a.z
    stage(t, { focus: 570 })
    const x = 1173,
      w = 643
    if (u < 0.447) {
      a.hull.position.copy(V(val(a, 'world')))
      const p = draw3(a.object, {
        axis: [-0.43, -0.53, 0.42],
        span: 88,
        target: [22, -8, 4],
        x: 600,
        y: 510,
        clip: [0, 193, 1145, 672],
      })
      for (const [j, track] of z.tracks.entries()) {
        const c = [teal, ...col][j],
          pos = p(interpolate(track, a.pair))
        poly(track.map(p), c + '55', 2, [6, 7])
        poly([...track.slice(0, a.pair[0] + 1).map(p), pos], c, 3)
        point(pos, c, 5)
      }
      for (const [j, label] of ['母机质心', '左手', '右手'].entries()) {
        const k = 218 + 253 * j
        line([k, 824], [k + 40, 824], [teal, ...col][j], 5)
        small(label, k + 53, 833, 26, pale)
      }
    } else {
      const zoom = 1 - phase(s, 56.36, 62.68)
      draw3(a.object, {
        x: 559,
        y: 541,
        axis: [1, -1, 0.13],
        target: mix([0, 0, -1], [6, -6.5, -0.2], zoom),
        span: lerp(38, 13, zoom),
        clip: [82, 215, 1003, 608],
      })
      caption(
        575,
        860,
        s < 56.36 ? '右侧接口   /   低张力接近' : s < 62.68 ? '两侧进入导向套' : '锁合完成，合并动量',
        teal,
      )
    }
    title('边加速，边转身，边回收')
    readout('速度方向变化', '91.01', '°', x, 266, teal, 64)
    readout('机身总转角', '45.18', '°', x + 361, 266, orange, 64)
    small('速度比较时刻为 19.20 和 32.00 秒', x, 411, 25, mute)
    const milestones = [
      ['左手捕获', 53.28],
      ['右手捕获', 56.36],
      ['同时锁合', 62.68],
    ]
    milestones.forEach(([k, v], j) => {
      const y = 515 + j * 75,
        c = s >= v - 0.0001 ? teal : mute
      if (j !== 2) line([x + 8, y - 7], [x + 8, y + 69], rule, 3)
      circle(x + 8, y - 10, 7, c)
      tx(k, x + 38, y, 30, s >= v - 0.0001 ? paper : mute, 550)
      num(v.toFixed(2) + ' s', x + w, y, 34, c, 'right')
    })
    row('母机速率', val(a, 'speed').toFixed(3) + ' m/s', x, 786, w, teal, 36)
    row('母机角速率', val(a, 'spin').toFixed(3) + ' °/s', x, 879, w, orange, 36)
    timer(s, 62.68, 102, 904, 903)
  },
  winding({ t, u, m }) {
    const s = clock(u, [
      [0, 5.8],
      [0.26, 20.2],
      [0.56, 30],
      [0.71, 38.2],
      [1, 55.1],
    ])
    const a = m.zeong.pose('turn', 'turn', s, { fixed: true })
    stage(t, { focus: 550 })
    const spread = phase(s, 3, 19) * (1 - phase(s, 25, 53))
    const p = draw3(a.object, {
      x: 537,
      y: 542,
      axis: [0.62, -0.05, 0.93],
      target: [6 + 3 * spread, 0, -1 - 4 * spread],
      span: 42 + 18 * spread,
      clip: [60, 195, 980, 667],
    })
    const loc = (k, s) => p(interpolate(a.z.lines[s][k], a.pair))
    const tail = sides.map((s) => loc('start', s)),
      ends = sides.map((s) => loc('end', s))
    for (let i = 0; i < 2; i++) {
      line(tail[i], ends[i], col[i] + '55', 15)
      line(tail[i], ends[i], col[i], 3)
      point(ends[i], col[i], 6)
    }
    line(...tail, teal, 3, [5, 7])
    title('缆线会在半路交叉吗？')
    const x = 1090,
      w = 725
    readout('全程净距下界', a.z.summary.minGap.toFixed(2), 'm', x, 277, teal, 82)
    row('两缆最大相对绕转', '3.86°', x, 483, w, orange)
    row('两端最大偏角', '3.49°', x, 583, w, blue)
    row('允许的导缆偏角', '20°', x, 683, w, paper)
    small('轨迹复核覆盖 12,536 个时间区间。', x, 798, 30, pale)
    small('大幅松缆、打结和自动解缠尚未验证。', x, 869, 30, orange)
    timer(s, 62.68, 102, 904, 852)
  },
  guard({ t, u, m }) {
    const s = clock(u, [
        [0, 0],
        [0.11, 0.08],
        [0.43, 2.64],
        [0.6, 4],
        [0.99, 4.4],
      ]),
      a = m.rx78.pose('guard', 'ambac', s)
    stage(t, { focus: 554 })
    const cfg = a.p.shield
    proxy.matrix
      .copy(a.frames.get('fore_l'))
      .multiply(new T.Matrix4().makeTranslation(...cfg.center))
      .scale(V(cfg.size))
    proxy.matrixWorldNeedsUpdate = true
    a.hull.add(proxy)
    const p = draw3(a.object, {
      x: 513,
      y: 548,
      axis: [1, 0.26, 0.16],
      turn: 0.51 - 0.98 * phase(u, 0.1, 0.72) + phase(u, 0.72, 1) * 0.29,
      span: 34.4,
      target: [0, 0.6, -0.25],
    })
    a.hull.remove(proxy)
    for (const [j, vec] of a.z.shoulder[a.i].entries()) point(p(vec), a.z.clear[a.i][j] ? teal : red, 6)
    title('举盾时，给左肩喷口留出空间')
    const x = 1044,
      w = 767
    tx('左前臂固定   /   3 吨矩形盾', x, 300, 36, paper, 650)
    row('关节累计正功', val(a, 'work').toFixed(1) + ' kJ', x, 409, w, orange)
    row('左肩可用喷口', a.z.clear[a.i].filter(Boolean).length + ' / 2', x, 509, w, teal)
    const q = phase(u, 0.535, 0.625)
    ink(1 - q, () => {
      small('红点表示喷流被挡，绿点表示可以点火。', x, 656, 29, pale)
      small('右臂与双腿反向补偿，举盾全程关闭喷口。', x, 732, 29, teal)
    })
    ink(q, () => {
      small('举盾后的球面平均加速度    m/s²', x, 620, 30, pale)
      for (const [j, value] of [0.264, 0.436].entries()) {
        const y = 699 + j * 82,
          c = j ? teal : mute
        tx(j ? '开放两口' : '关闭两口', x, y, 29, pale, 510)
        box(x + 169, y - 24, 916 * value * phase(u, 0.54, 0.68), 23, c)
        num(value.toFixed(3), x + w, y, 39, c, 'right')
      }
      small('同一姿势下，平均加速度提高约 65%。', x, 889, 31, teal)
    })
    timer(s, 4.4, 99, 902, 800)
  },
  throw({ t, u, m }) {
    const s = clock(u, [
      [0, 0],
      [0.16, 0.56],
      [0.34, 1.7],
      [0.49, 2.8],
      [0.77, 6.99],
      [1, 7.6],
    ])
    const a = m.rx78.pose('retimed', 'oblique_1600ms', s)
    const z = a.z.summary,
      b = m.rx78.data.latest.rush.keep.summary
    stage(t, { focus: 554, space: true })
    const focus = phase(u, 0.25, 0.57)
    draw3(a.object, {
      axis: [1, 0.64, 0.3],
      turn: 0.1 + 1.41 * focus,
      span: 35.5,
      target: [0, 2, -1.1],
      x: 573,
      y: 551,
      clip: [34, 200, 990, 651],
    })
    title('向斜后方甩盾，收益有多大？')
    const x = 1040,
      w = 766
    small('左手预握刀柄   /   19 条候选轨迹', x, 279, 30, pale)
    const old = x + 509,
      neu = x + w
    tx('保留盾牌', old, 392, 32, mute, 530, 'right')
    tx('斜后甩出', neu, 392, 32, teal, 530, 'right')
    for (const [j, [label, v, h]] of [
      ['通过 60 米   s', b.t60.toFixed(3), z.t60.toFixed(3)],
      ['过线速度   m/s', '28.54', '29.15'],
      ['关节正功   kJ', b.work.toFixed(1), z.work.toFixed(1)],
    ].entries()) {
      const y = 485 + j * 98
      tx(label, x, y, 29, pale, 500)
      num(v, old, y, 42, paper, 'right')
      num(h, neu, y, 42, j === 2 ? orange : teal, 'right')
      line([x, y + 31], [neu, y + 31], rule)
    }
    ink(phase(u, 0.4, 0.544), () => {
      readout('过线提前', Math.round(1000 * (b.t60 - z.t60)), 'ms', x, 806, teal, 63)
      readout('关节正功增至', (z.work / b.work).toFixed(1), '倍', x + 417, 806, orange, 63)
    })
    timer(s, 7.6, 100, 904, 760)
  },
  draw({ t, u, m }) {
    const s = clock(u, [
      [0, 0],
      [0.1, 0.56],
      [0.32, 4.24],
      [0.45, 5.24],
      [0.65, 8.4],
      [0.91, 12.39],
      [1, 13.12],
    ])
    stage(t, { focus: 1212 })
    title('同一把刀，两个点火时机')
    for (const [j, id] of ['draw', 'powered'].entries()) {
      const y = 376 + 326 * j,
        c = j ? teal : orange
      const z = m.rx78.data.latest.rush[id],
        stop = z.summary.t60,
        now = Math.min(stop, s),
        a = m.rx78.pose('rush', id, now, { fixed: true })
      const lineX = (time) => 675 + (1116 * time) / 13.12
      draw3(a.object, {
        x: 376,
        y: y + 22,
        axis: [1, 0.83, 0.14],
        turn: 0.48 * Math.sin(u * 3.15) - 0.12,
        roll: -0.21,
        span: 69,
        target: [0, 0.62, -1],
        clip: [94, y - 141, 548, 300],
      })
      tx(j ? '握柄时点火' : '完成取刀和转向后点火', 672, y - 59, 38, paper, 620)
      num(stop.toFixed(3) + ' s', 1790, y - 59, 51, c, 'right')
      line([lineX(0), y + 18], [lineX(stop), y + 18], rule, 16)
      line([lineX(z.summary.ignition), y + 18], [lineX(stop), y + 18], c + '74', 16)
      line([lineX(0), y + 18], [lineX(now), y + 18], paper, 5)
      for (const [txt, time, where] of [
        ['握柄', 4.24, 'center'],
        ['点火', z.summary.ignition, 'center'],
      ]) {
        const v = lineX(time)
        if (j > 0 && txt === '握柄') continue
        line([v, y + 2], [v, y + 49], c, 3)
        small((j ? '握柄点火' : txt) + '   ' + time.toFixed(2) + ' s', v, y + 88, 26, c, where)
      }
      point([lineX(now), y + 18], c, 8)
      small('60 m', lineX(stop), y + 88, 26, pale, 'center')
    }
    timer(s, 13.12, 101, 904, 697)
    tx('缩短 3.99 秒，过线前多用 2.90 kg 推进剂。', 1007, 909, 33, teal, 580)
  },
  readiness({ t, u, m }) {
    stage(t, { focus: 563 })
    title('终点移到 30 米，要求过线前完成配平')
    const x = 1010,
      w = 790
    const s = clock(u, [
      [0, 4.24],
      [0.22, 6.52],
      [0.48, 7.12],
      [0.55, 7.18],
      [0.68, 7.237],
      [1, 7.237],
    ])
    for (const [j, id] of ['powered', 'quick'].entries()) {
      const y = 388 + j * 333,
        c = j ? teal : orange,
        z = m.rx78.data.latest.rush[id],
        end = z.summary.t30,
        now = Math.min(end, s),
        a = m.rx78.pose('rush', id, now, { fixed: true })
      draw3(a.object, {
        x: 493,
        y: y + 13,
        axis: [0.53, 1, 0.15],
        span: 47,
        roll: -0.9,
        target: [0, 2, -0.4],
        clip: [97, y - 160, 795, 309],
      })
      tx(j ? '缩短刀臂动作' : '原并行方案', x, y - 80, 37, paper, 620)
      num('30 m   /   ' + end.toFixed(3) + ' s', x + w, y - 80, 37, c, 'right')
      const at = (v) => x + (w * (v - 6.15)) / 2.29
      const cursor = at(clamp(now, 6.15, 8.44))
      line([x, y], [x + w, y], rule, 6)
      line([x, y], [cursor, y], c, 6)
      line([at(end), y - 41], [at(end), y + 24], paper, 3, [5, 4])
      for (const [text, val] of [
        ['亮刃', z.summary.blade],
        ['配平', z.summary.settled],
      ]) {
        const v = at(val)
        circle(v, y, 7, now >= val ? teal : mute)
        small(
          text + '   ' + val.toFixed(2) + ' s',
          v,
          y + 66,
          27,
          now >= val ? teal : pale,
          text === '配平' && !j ? 'right' : !j ? 'center' : text === '亮刃' ? 'left' : 'center',
        )
      }
      point([cursor, y], c, 8)
      tx(
        now < end
          ? '距终点 ' + Math.max(0, 30 - val(a, 'along')).toFixed(2) + ' m'
          : j
            ? '过线时已配平'
            : '过线时尚未亮刃',
        111,
        y - 112,
        26,
        c,
        590,
      )
    }
    timer(s, 7.237, 104, 904, 715)
    tx('晚 57 毫秒过线，配平后还剩 117 毫秒。', x, 907, 32, teal, 580)
  },
}
const proxy = new T.Mesh(
  new T.BoxGeometry(),
  new T.MeshStandardMaterial({
    color: '#317899',
    metalness: 0.13,
    opacity: 0.71,
    transparent: true,
    depthWrite: false,
  }),
)
proxy.add(
  new T.LineSegments(new T.EdgesGeometry(proxy.geometry), new T.LineBasicMaterial({ color: '#81e0dd' })),
)
proxy.matrixAutoUpdate = false
