import { Vector3 } from 'three'
import { clamp, rad } from './mechanics.js'
import { actions, label, rollLead } from './mission.js'
import { labelItem } from './equipment.js'
import { turnPlot } from './turn_plot.js'
import { burstSpec } from './propulsion.js'
const $ = (id) => document.getElementById(id)
const aqua = '#71f6ea',
  amber = '#ffc371',
  white = '#f2faff'
const two = (n) => String(n).padStart(2, '0')
const elapsed = (seconds) => (seconds > 0 ? seconds.toFixed(seconds < 0.05 ? 3 : 1) : '—')
const deg = (n) => String((Math.round(n) + 360) % 360).padStart(3, '0')
const text = (node, value) => {
  if (node.textContent !== value) node.textContent = value
}
function scale(c, w, h) {
  const d = Math.min(2, devicePixelRatio || 1)
  if (c.canvas.width !== Math.round(w * d) || c.canvas.height !== Math.round(h * d)) {
    c.canvas.width = Math.round(w * d)
    c.canvas.height = Math.round(h * d)
  }
  c.setTransform(d, 0, 0, d, 0, 0)
  c.clearRect(0, 0, w, h)
}
function line(g, x, y, x2, y2, color, width = 1) {
  g.strokeStyle = color
  g.lineWidth = width
  g.beginPath()
  g.moveTo(x, y)
  g.lineTo(x2, y2)
  g.stroke()
}
function arc(g, x, y, r, color, width = 1, start = 0, end = 2 * Math.PI) {
  g.strokeStyle = color
  g.lineWidth = width
  g.beginPath()
  g.arc(x, y, r, start, end)
  g.stroke()
}
function point(v, w, h, limit = 0.84) {
  const k = Math.max(1, Math.abs(v.x) / limit, Math.abs(v.y) / (0.76 * limit))
  return {
    x: (w / 2) * (1 + v.x / k),
    y: (h / 2) * (1 + v.y / k),
    edge: v.behind || k > 1,
  }
}
// A triangular base and three facets. Positive Z points toward the viewer,
// so the base occludes the tip when the indicated direction is behind us.
function pointer(g, x, y, axis, roll, gold, size) {
  const n = axis.clone()
  n.z *= 0.26
  n.normalize()
  const u = new Vector3(-n.y, n.x, 0)
  if (u.lengthSq() < 1e-12) u.set(1, 0, 0)
  u.normalize()
  const v = new Vector3().crossVectors(n, u)
  const vertices = [n.clone().multiplyScalar(27)]
  for (let i = 0; i < 3; i++) {
    const angle = roll + 0.43 + (2 * i * Math.PI) / 3
    vertices.push(
      n
        .clone()
        .multiplyScalar(-14)
        .addScaledVector(u, 12 * Math.cos(angle))
        .addScaledVector(v, 12 * Math.sin(angle)),
    )
  }
  const faces = [
    [0, 1, 2],
    [0, 2, 3],
    [0, 3, 1],
    [1, 2, 3],
  ]
  const colors = gold
    ? ['#ffe6a8', '#e8923b', '#90532a', '#704127']
    : ['#affff8', '#35bfb9', '#1b707b', '#154759']
  const depth = (i) => faces[i].reduce((z, k) => z + vertices[k].z, 0)
  g.save()
  g.translate(x, y)
  g.scale(size, size)
  g.lineJoin = 'round'
  g.strokeStyle = gold ? '#fff0bd' : '#d0fffe'
  g.lineWidth = 1.25
  for (const i of [0, 1, 2, 3].sort((a, b) => depth(a) - depth(b))) {
    g.beginPath()
    for (const k of faces[i]) {
      const p = vertices[k]
      const scale = 110 / (110 - p.z)
      g.lineTo(p.x * scale, p.y * scale)
    }
    g.closePath()
    g.fillStyle = colors[i]
    g.fill()
    g.stroke()
  }
  g.restore()
}
function tape(g, s, w, h) {
  const f = new Vector3(1, 0, 0).applyQuaternion(s.camera)
  const bearing = Math.atan2(-f.y, f.x) / rad
  const span = Math.min(w - 820, 414),
    y = h < 560 ? 16 : 32
  if (span < 130) return
  g.save()
  g.textAlign = 'center'
  g.font = '11px monospace'
  for (let i = Math.floor(bearing) - 36; i < bearing + 36; i++) {
    if (i % 2) continue
    const d = (i - bearing) * 5.8,
      x = w / 2 + d
    if (Math.abs(d) > span / 2 || Math.abs(d) < 32) continue
    g.globalAlpha = 0.88 * clamp((span / 2 - Math.abs(d)) / 53, 0, 1)
    line(g, x, y, x, y + (i % 10 === 0 ? 11 : 5), white)
    if (i % 10 === 0) {
      g.fillStyle = white
      g.fillText(deg(i), x, y + 26)
    }
  }
  g.restore()
  g.fillStyle = white
  g.font = 'bold 16px monospace'
  g.textAlign = 'center'
  g.fillText(deg(bearing) + '°', w / 2, y + 12)
  line(g, w / 2 - 4, y + 19, w / 2, y + 23, amber, 2)
  line(g, w / 2, y + 23, w / 2 + 4, y + 19, amber, 2)
}
function reticles(g, w, h, meta, s) {
  if (s.free) return
  const x = w / 2,
    y = h / 2,
    p = point(meta.nose, w, h, 0.78)
  g.save()
  g.shadowColor = '#041222'
  g.shadowBlur = 4
  g.save()
  g.translate(x, y)
  for (let i = 0; i < 4; i++) {
    line(g, 10, 0, 19, 0, white, 1.6)
    g.rotate(Math.PI * 0.5)
  }
  arc(g, 0, 0, 1.3, white, 2.3)
  g.restore()
  const l = Math.hypot(x - p.x, y - p.y)
  if (l > 90 || p.edge) {
    const fraction = p.edge ? 1 : 0.43
    pointer(
      g,
      x + (p.x - x) * fraction,
      y + (p.y - y) * fraction,
      meta.nose.axis,
      meta.roll,
      false,
      Math.min(1.1, l / 155),
    )
  }
  if (!p.edge) {
    g.save()
    g.translate(p.x, p.y)
    g.rotate(meta.roll)
    for (let i = 0; i < 2; i++) {
      line(g, 25, 0, 43, 0, aqua, 2)
      line(g, 25, 0, 19, 6, aqua, 2)
      arc(g, 0, 0, 27, aqua, 1.1, 0.3, 1.0)
      g.scale(-1, 1)
    }
    if (l > 18) arc(g, 0, 0, 5, aqua, 1.7)
    g.restore()
  }
  if (l > 70) {
    g.fillStyle = aqua
    g.textAlign = 'center'
    g.font = 'bold 12px sans-serif'
    g.fillText(
      (meta.nose.behind ? '机头向后  ' : '机头  ') + s.aiming.toFixed(1) + '°',
      clamp(p.x, 58, w - 58),
      p.y + (p.edge ? 30 : 38),
    )
  }
  if (meta.gate && !s.trial && !s.reversal) {
    const a = point(meta.gate, w, h, 0.89)
    if (a.edge) {
      if (Math.hypot(a.x - p.x, a.y - p.y) < 88) {
        if (Math.abs(a.x - x) > Math.abs(a.y - y)) a.y = p.y + (p.y > y ? -78 : 78)
        else a.x = p.x + (p.x > x ? -111 : 111)
      }
      pointer(g, a.x, a.y, meta.gate.axis, 0, true, 0.73)
      g.fillStyle = amber
      g.textAlign = 'center'
      g.font = 'bold 13px monospace'
      g.fillText(
        two(s.gate + 1) + ' · ' + Math.round(meta.distance) + ' m',
        clamp(a.x, 51, w - 51),
        a.y + 26,
      )
    }
  }
  if (meta.drift) {
    const u = point(meta.drift, w, h, 0.8)
    if (!u.edge) {
      arc(g, u.x, u.y, 5.5, white, 1.3)
      line(g, u.x - 13, u.y, u.x - 6, u.y, white)
      line(g, u.x, u.y - 12, u.x, u.y - 6, white)
      line(g, u.x + 6, u.y, u.x + 13, u.y, white)
    }
  }
  g.restore()
}
function trend(v) {
  const c = $('velocity'),
    g = c.getContext('2d')
  const w = c.clientWidth,
    h = c.clientHeight
  if (!w || !h) return
  scale(g, w, h)
  const count = 38,
    step = (w - 2) / count,
    value = Math.min(1, v / 65)
  for (let i = 0; i <= count; i++) {
    const big = i % 5 === 0
    line(
      g,
      1 + i * step,
      0,
      1 + i * step,
      big ? h * 0.76 : h * 0.38,
      i <= value * count ? aqua : '#c6e7ff77',
      big ? 2 : 1.35,
    )
  }
}
export function refreshKeys(keys) {
  for (const node of document.querySelectorAll('[data-key]'))
    text(node, label(keys[node.dataset.key]))
  for (const node of document.querySelectorAll('#mobile [data-step]')) {
    if (['forward', 'left', 'right', 'back', 'rollLeft', 'rollRight'].includes(node.dataset.step))
      text(node, label(keys[node.dataset.step]))
  }
  for (const [id, action] of [
    ['settings', 'setup'],
    ['switch', 'switch'],
    ['trial', 'trial'],
    ['pause', 'pause'],
  ])
    $(id).title = actions[action][0] + ' · ' + label(keys[action])
}
function reserve(p) {
  const state = p.manifold.burst,
    el = $('reserve')
  el.hidden = !state || !!p.noPropellant
  if (el.hidden) return
  const fraction = state.left / burstSpec.full_s
  const hot = state.last > 1 + 1e-8
  el.classList.toggle('firing', hot)
  el.classList.toggle('cooling', state.cooling)
  el.style.setProperty('--level', (100 * fraction).toFixed(2) + '%')
  text(
    $('reserveLabel'),
    hot ? '峰值 ' + state.last.toFixed(2) + '×' : state.cooling ? '恢复中' : '峰值余量',
  )
  const seconds = state.cooling ? (1 - fraction) * burstSpec.recovery_s : state.left
  text($('reserveValue'), (seconds < 0.01 ? '<0.01' : seconds.toFixed(2)) + ' s')
}
export function hud(s, m, meta) {
  const p = s.pilot,
    v = p.velocity.length()
  const canvas = $('glass'),
    g = canvas.getContext('2d'),
    w = innerWidth,
    h = innerHeight
  scale(g, w, h)
  tape(g, s, w, h)
  reticles(g, w, h, meta, s)
  text($('speed'), v.toFixed(v > 0 && v < 0.1 ? 3 : v < 1 ? 2 : 1))
  const c = p.chain,
    ports = p.manifold.ports
  const coast = p.noPropellant
  reserve(p)
  text($('impulseLabel'), coast ? '本段冲量' : '总冲量')
  text($('impulse'), impulse(p.impulse - (coast?.impulse || 0), 1))
  $('pure').setAttribute('aria-pressed', String(s.pure))
  $('combined').setAttribute('aria-pressed', String(!s.pure))
  text($('installed'), String(ports.length))
  text($('ignition'), String(ports.filter((x) => x.force > 0).length))
  text($('rate'), (p.w.length() / rad).toFixed(1))
  text($('drivePower'), Math.round(p.power.total / 1000).toString())
  text($('error'), (p.turnError / rad).toFixed(1))
  text(
    $('distance'),
    coast
      ? '本段 Δv ' + coast.dv.toFixed(4) + ' m/s'
      : s.position
        ? '偏离标记点 ' + s.position.distanceTo(p.xyz).toFixed(2) + ' m'
        : '距起点 ' + p.xyz.length().toFixed(1) + ' m',
  )
  text(
    $('task'),
    s.reversal ? '换向测试' : s.trial ? '定向测试' : s.gate === 5 ? '全程完成' : '穿越航环',
  )
  text(
    $('number'),
    s.reversal
      ? s.seconds < 6
        ? '前进'
        : '后退'
      : s.trial
        ? s.degrees + '°'
        : two(Math.min(5, s.gate + 1)) + ' / 05',
  )
  if (!$('route').children.length)
    for (let i = 0; i < 5; i++) $('route').append(document.createElement('span'))
  ;[...$('route').children].forEach((c, i) => {
    const idx =
      s.reversal || s.trial ? Math.min(5, Math.floor((5 * s.seconds) / s.duration)) : s.gate
    const next = i < idx ? 'past' : i === idx ? 'now' : ''
    if (c.className !== next) c.className = next
  })
  text(
    $('goal'),
    s.reversal
      ? (s.initialReversal ? '加速 · ' : '普通 · ') + elapsed(s.seconds) + ' / 18.0 s'
      : s.trial
        ? elapsed(s.seconds) + ' / ' + s.duration.toFixed(1) + ' s'
        : s.gate === 5
          ? '自由飞行'
          : s.missed[s.selected]
            ? '返回入环侧'
            : two(s.gate + 1) + ' 号环  ·  ' + Math.round(meta.distance) + ' m',
  )
  text(
    $('pilotName'),
    s.selected ? (s.pure ? '关节锁定对照' : '仅喷口对照') : s.pure ? '肢体转姿' : 'AMBAC 协同',
  )
  $('switch').classList.toggle('other', !!s.selected)
  const parking = p.station?.held
    ? p.w.length() > 0.5 * rad
      ? '位置保持中 · 机体仍在转动'
      : '位置保持中'
    : p.station?.inBand
      ? '已到标记点附近 · 检查残速'
      : p.station?.near
        ? '推演点火时机 · 修正漂移'
        : '转向制动 · 尝试定位'
  text($('modeLine'), status(s, parking))
  livePlan(p, s)
  text($('poseLabel'), p.returning ? '收姿中' : p.standard ? '标准姿势' : '收姿')
  const pending = s.flights.some((p) => p.chain.change)
  text(
    $('inHand'),
    c.change
      ? c.change.waiting
        ? '准备换装'
        : '换装 ' + Math.floor((100 * c.change.elapsed) / c.duration) + '%'
      : pending
        ? '等待对照组挂稳'
        : labelItem[c.current] || '',
  )
  text($('onArm'), c.loose ? '已离盾' : c.throw ? '后抛中' : s.charging ? '按住后抛' : '抛盾')
  for (const node of document.querySelectorAll('[data-gear]')) {
    node.hidden =
      node.dataset.gear === 'trim'
        ? s.pure
        : node.dataset.gear === 'weapon'
          ? !c.kit
          : !c.items.has('shield') || s.pure
    if (node.dataset.step === 'shield') node.disabled = !c.shield || s.pure
  }
  $('lock').classList.toggle('lit', p.returning || p.standard)
  $('watch').classList.toggle('lit', s.free)
  $('pin').classList.toggle('lit', !!s.anchors)
  $('brake').classList.toggle('lit', !!s.temporary)
  text($('clock'), m.scale + '×')
  for (const b of document.querySelectorAll('[data-step],[data-key]')) {
    const k = b.dataset.step || b.dataset.key
    b.classList.toggle(
      'lit',
      s.pressed.has(k) ||
        (k === 'trim' && s.preparing) ||
        (k === 'park' && !!s.anchors) ||
        (k === 'hold' && (p.returning || p.standard)),
    )
  }
  trend(v)
}
const impulse = (v, d = 2) =>
  v > 0 && v < 1000 * 10 ** -d ? '<' + (10 ** -d).toFixed(d) : (v / 1000).toFixed(d)
function outlets(p) {
  const { chain: c, manifold: e } = p
  const gear = c.kit
    ? [
        c.change ? '换装中' : labelItem[c.current],
        c.shield ? '持盾' : c.loose ? '盾牌已脱离' : '',
      ].filter(Boolean)
    : []
  text(
    $('mounts'),
    [(c.mass / 1000).toFixed(2) + ' 吨', ...gear, e.ports.length + ' 个实装喷口'].join('  /  '),
  )
  const rows = $('byValve')
  rows.replaceChildren()
  const angles = []
  for (const [i, port] of e.ports.entries()) {
    const row = rows.insertRow()
    const display = port.blocked
      ? port.blocked === 'slewing'
        ? '偏转中'
        : port.blocked === 'absent'
          ? '缺失'
          : '受阻'
      : impulse(port.force, 3)
    for (const value of [port.name, display, impulse(e.delivered[i], 3)])
      row.insertCell().textContent = value
    if (port.drive === 'bell') {
      const [x, y] = port.servo
        .toArray()
        .map((z) => (Math.abs(z) < Math.tan(0.05 * rad) ? 0 : Math.atan(z) / rad).toFixed(1) + '°')
      angles.push((port.name.endsWith('_l') ? '左' : '右') + ' ' + x + ' / ' + y)
    }
  }
  text($('vectors'), angles.length ? '背包主喷口偏转角（前向 / 侧向）  ' + angles.join('，') : '')
  const b = e.burst
  text(
    $('burstDetail'),
    b
      ? '单口与各供给支路中最高负载 ' +
          b.maximum.toFixed(2) +
          '× 额定值。累计超额 ' +
          b.excess.toFixed(3) +
          ' s，折合三倍出力 ' +
          b.used.toFixed(3) +
          ' s。'
      : '额定出力对照，已关闭短时峰值。',
  )
}
export function summary(s) {
  outlets(s.pilot)
  const [a, b] = s.flights
  timeline(s)
  turnPlot(s)
  strategy(s)
  outcomes(s)
  $('reverseNormal').disabled = $('reverseBoost').disabled = s.pure
  $('example').hidden = s.pure
  text(
    $('reverseGuide'),
    s.pure
      ? '纯肢体转姿可用 60 秒观察窗。切回「允许喷射」可测试换向。'
      : '换向先前进 6 秒，再后退 12 秒。加速漂移容差 ' + Math.round(s.tolerance * 100) + '%。',
  )
  text(
    $('comparisonTitle'),
    s.reversal
      ? s.initialReversal
        ? '加速换向测试'
        : '普通换向测试'
      : s.trial
        ? (s.testBoost ? '快速转姿' : '综合转姿') +
          '  /  ' +
          s.degrees +
          '°  (' +
          s.axis.map((v) => Number(v.toPrecision(4))).join(', ') +
          ')'
        : '同输入对照',
  )
  text($('branchA'), s.pure ? '纯 AMBAC' : 'AMBAC 协同')
  text($('branchB'), s.pure ? '关节锁定' : '仅喷口')
  text(
    $('summaryLine'),
    s.src.label +
      '  /  已仿真 ' +
      s.seconds.toFixed(2) +
      ' 秒  /  当前跟踪' +
      (s.selected ? '对照机体' : '协同机体') +
      '  /  发电 ' +
      s.src.motors.generator_W / 1000 +
      ' kW',
  )
  const measures = [
    ['等效推进剂', (p) => (p.impulse / p.src.propellant.effective_m_s).toFixed(3) + ' kg'],
    ['喷口总冲量', (p) => impulse(p.impulse) + ' kN·s'],
    ...(!s.trial ? [['平移请求期间', (p) => impulse(p.translationNs) + ' kN·s']] : []),
    ['质心位移', (p) => p.xyz.length().toFixed(2) + ' m'],
    ['质心速率', (p) => p.velocity.length().toFixed(2) + ' m/s'],
    ['姿态角差', (p) => (p.turnError / rad).toFixed(2) + '°'],
    ['均方根角差', (p) => (p.rms / rad).toFixed(2) + '°'],
    ['机体转速', (p) => (p.w.length() / rad).toFixed(2) + ' °/s'],
    ['全身关节峰值', (p) => (p.power.peak / 1000).toFixed(1) + ' kW'],
    ['单关节峰值', (p) => (p.power.jointPeak / 1000).toFixed(1) + ' kW'],
    ['关节正功', (p) => (p.power.positiveJ / 1000).toFixed(1) + ' kJ'],
    ['遮挡关阀', (p) => p.manifold.occluded + ' 次'],
    ...(!s.trial && !s.reversal ? [['通过航环', (_, i) => s.passage[i] + ' / 5']] : []),
  ]
  if (s.flights.some((p) => p.deviation.read()?.mode !== 'translate' && p.deviation.read())) {
    const extra = (fn) => (p) => (p.deviation.read() ? fn(p.deviation.read()) : '—')
    measures.unshift(
      ['转姿最大附加位移', extra((d) => d.peak_m.toFixed(4) + ' m')],
      ['峰值附加速度', extra((d) => d.peak_m_s.toFixed(4) + ' m/s')],
      ['末端附加速度', extra((d) => d.terminal_m_s.toFixed(4) + ' m/s')],
      ['漂移检查', extra((d) => (d.within_limits ? '容差内' : '超限'))],
    )
  }
  if (s.pure)
    measures.unshift(
      ['本段最大 Δv', (p) => p.noPropellant.dv.toFixed(5) + ' m/s'],
      ['偏离惯性路径', (p) => p.noPropellant.dx.toFixed(5) + ' m'],
      ['本段喷口冲量', (p) => (p.impulse - p.noPropellant.impulse).toFixed(2) + ' N·s'],
    )
  if (s.trial)
    measures.unshift([
      '转姿用时',
      (_, i) =>
        !s.testDone ? '测试中' : s.result(i) === null ? '未达标' : s.result(i).toFixed(3) + ' s',
    ])
  if (s.trial && s.testDone) {
    const result = s.turns.map((m, i) => m.read(s.flights[i]))
    measures.splice(
      1,
      0,
      [
        '角度与角速率达标',
        (_, i) =>
          result[i].angular_entry_s == null ? '—' : result[i].angular_entry_s.toFixed(3) + ' s',
      ],
      ['实测综合损失', (_, i) => result[i].cost?.score.toFixed(3) ?? '—'],
      ['偏离目标转轴', (_, i) => result[i].off_axis_deg.toFixed(2) + '°'],
      ['累计转角', (_, i) => result[i].travel_deg.toFixed(2) + '°'],
      [
        '摆肢同时喷射',
        (_, i) => (result[i].concurrent_s > 0 ? result[i].concurrent_s.toFixed(3) + ' s' : '无'),
      ],
    )
  }
  const tbody = $('comparisonBody')
  tbody.replaceChildren()
  translationTable(s, tbody)
  for (const [name, fn] of measures) {
    const row = tbody.insertRow()
    for (const value of [name, fn(a, 0), fn(b, 1)]) row.insertCell().textContent = value
  }
  const diff = b.impulse - a.impulse
  const amount = (Math.abs(diff) / 1000).toFixed(3)
  const comparable = s.testDone && s.result(0) !== null && s.result(1) !== null
  const relative =
    b.impulse > 1e-6 && Math.abs(diff) > 1 && comparable
      ? '（' + ((Math.abs(diff) * 100) / b.impulse).toFixed(1) + '%）'
      : ''
  text(
    $('difference'),
    (comparable
      ? '两组均达标。' +
        (Math.abs(diff) < 1
          ? '总冲量相差不足 1 N·s。'
          : '协同组喷口总冲量' + (diff > 0 ? '少 ' : '多 ') + amount + ' kN·s' + relative + '。')
      : s.reversal
        ? '换向从后退指令下达时重新计时。表中沿指令增速取速度变化在各段目标方向的分量，图中始终以前方为正。'
        : s.trial
          ? s.testDone
            ? '有机体未达标，不能据此判断节省。'
            : '测试仍在进行。'
          : '自由驾驶中两组路径可能不同，请同时比较位移、角差和完成情况。') +
      (s.pure ? '纯 AMBAC 期间两组都保持原有质心速度，内部运动只能改变机体相对于质心的姿态。' : ''),
  )
}

const phases = {
  braking: '停止上一个动作',
  swing: '配平中',
  planning: '推演点火姿态',
  slew: '喷口偏转中',
  compensating: '推进并抵消自旋',
  burn: '沿目标方向加速',
  closest: '近似方向',
  outside: '近似方向 · 超出漂移容差',
  blocked: '喷流受阻',
  unavailable: '暂未找到可用推力',
}
function status(s, parking) {
  const p = s.pilot
  if (s.preparing) return s.aligning ? '配平准备 · 跟随视线转姿' : '前进预配平 · 调整构型'
  if (s.free) return '独立观察 · 机头偏离 ' + s.aiming.toFixed(1) + '°'
  if (s.released?.[s.selected]?.brake) {
    if (s.pure) return p.returning ? '低速收姿 · 保留惯性' : '纯 AMBAC · 惯性滑行'
    if (p.burn?.selection) return '低速松键 · 推演制动路径'
    if (!p.hold?.settling) return p.burn?.fired ? '低速制动中' : '低速松键 · 调整制动方向'
    if (p.returning) return '低速收姿 · 恢复预备姿态'
    return p.velocity.length() < 0.005 && p.w.length() < 0.5 * rad
      ? '已稳停 · 预备姿态'
      : '已收姿 · 存在残余运动'
  }
  if (s.released && !s.pure) {
    if (p.despin && ['unavailable', 'blocked'].includes(p.pair?.phase)) return '高速滑行 · 消旋受限'
    if (p.despin) return p.manifold.total ? '高速滑行 · 消旋中' : '高速滑行 · 尝试消旋'
    return '高速滑行 · 保持线速度'
  }
  if (p.finishingPulse) return '消除残余角动量 · 已接收新指令'
  const priority = (s.trial ? s.testBoost : p.boost) ? '速度优先' : '综合权衡'
  if (p.pulse?.plan)
    return priority + (p.noPropellant ? ' · 推演肢体动作' : ' · 推演关节与喷口动作')
  if (p.pulse?.current && !p.pulse.current.stopped)
    return priority + ' · ' + (stageNames[p.turnChoice?.task] || '转姿')
  if (p.pair?.phase === 'deploy' && p.pair?.decision?.task === 'pivot')
    return priority + ' · 展臂配平'
  if (p.pair?.decision?.task === 'fixed' && !s.position && !s.temporary)
    return priority + ' · 固定姿势喷射'
  if (s.temporary) {
    if (s.pure) return '收姿 · 保留惯性'
    if (p.hold?.settling) {
      return p.returning
        ? '制动结束 · 收姿中'
        : p.velocity.length() <= 0.005 && p.w.length() <= 0.5 * rad
          ? '已稳停'
          : '已收姿 · 存在残余运动'
    }
    return p.burn?.fired ? '制动中' : '调整制动方向'
  }
  if (s.position) return parking
  if (s.pressed.has('rollLeft') || s.pressed.has('rollRight')) {
    const angle = rollLead(p.R, s.camera)
    return angle === null
      ? '滚转 · 等待机头转回'
      : '相对滚转 ' + Math.abs(angle / rad).toFixed(1) + '° / 45°'
  }
  if (p.motion) {
    if (p.noPropellant) return '纯 AMBAC · 无法改变质心速度'
    const part = p.response.segment
    const fallback = p.burn?.phase === 'outside'
    const along = part?.acceleration || 0
    const input = p.motion.input
    const direction =
      input.lengthSq() > 1
        ? '合成'
        : input.x > 0
          ? '前进'
          : input.x < 0
            ? '后退'
            : input.y > 0
              ? '左移'
              : input.y < 0
                ? '右移'
                : input.z > 0
                  ? '上升'
                  : '下降'
    const name = p.steering
      ? '转向中'
      : along > 0.005 && p.burn?.phase === 'swing'
        ? '配平中点火'
        : phases[p.burn?.phase] || (p.articulated ? '等待姿势就绪' : '喷口分配')
    if (Math.abs(along) < 0.005)
      return direction + ' · ' + name + '  ' + elapsed(p.time - p.motion.start) + ' s'
    const a = along.toFixed(along < 0.1 ? 3 : 2) + ' m/s²'
    return fallback
      ? '超出漂移容差 · 偏 ' + part.deviation.toFixed(1) + '° · ' + a
      : direction +
          ' · ' +
          (p.burn?.phase === 'burn' ? '' : name + '  ') +
          a +
          (part.deviation > 1 ? '  偏 ' + part.deviation.toFixed(1) + '°' : '')
  }
  return p.returning ? '关节复位中' : p.passive ? '惯性滑行' : '跟随视线'
}

function timeline(s) {
  const chart = $('responseChart')
  chart.hidden = !s.reversal
  if (!s.reversal) return
  const svg = chart.querySelector('svg')
  svg.replaceChildren()
  const mark = (type, attrs, content = '') => {
    const el = document.createElementNS('http://www.w3.org/2000/svg', type)
    for (const [key, v] of Object.entries(attrs)) el.setAttribute(key, v)
    el.textContent = content
    svg.appendChild(el)
  }
  const samples = s.trace.map((row) => [
    row[0],
    row[4].acceleration_m_s2[0],
    row[5].acceleration_m_s2[0],
  ])
  const range = Math.max(0.01, ...samples.map(([, u, v]) => Math.max(Math.abs(u), Math.abs(v))))
  const font = { 'font-size': '12', 'font-family': 'monospace', fill: '#a7c3d8' }
  const x = (t) => 58 + (t * 478) / 18,
    y = (a) => 58 - (a * 43) / range
  for (const n of [-1, 0, 1]) {
    mark('path', { d: 'M58 ' + y(n * range) + 'H536', stroke: n ? '#2a4358' : '#657f92' })
    mark(
      'text',
      { ...font, x: 49, y: y(n * range) + 4, 'text-anchor': 'end' },
      n ? (n * range).toFixed(2) : '0',
    )
  }
  for (const t of [0, 3, 6, 9, 12, 15, 18])
    mark(
      'text',
      { ...font, x: x(t), y: 123, 'text-anchor': 'middle' },
      t === 6 ? '6 s 换向' : t + ' s',
    )
  mark('path', { d: 'M' + x(6) + ' 6V105', stroke: '#a7c3d8', 'stroke-dasharray': '3 4' })
  for (const k of [2, 1]) {
    const data = samples
      .map((p, j) => (j ? 'H' : 'M') + x(p[0]).toFixed(2) + (j ? 'V' : ' ') + y(p[k]).toFixed(2))
      .join('')
    mark('path', { d: data, stroke: k === 1 ? aqua : amber, 'stroke-width': 1.9, fill: 'none' })
  }
}
function translationTable(s, body) {
  const history = s.flights.map((p) => p.response.all())
  const count = s.reversal ? Math.min(2, history[0].length) : history[0].length ? 1 : 0
  const time = (v) => (v > 0 ? v.toFixed(3) + ' s' : '—')
  const disp = (v, u) => (Number.isFinite(v) ? v.toFixed(3) + ' ' + u : '—')
  for (let i = 0; i < count; i++) {
    const items = history.map((rows) => (s.reversal ? rows[i] : rows.at(-1)))
    const row = body.insertRow()
    row.className = 'split'
    const head = row.insertCell()
    head.colSpan = 3
    head.textContent =
      (s.reversal ? (i ? '后退指令' : '前进指令') : '最近一次平移') +
      '  /  ' +
      (items[0].boost ? '加速 · 漂移容差 ' + Math.round(items[0].tolerance * 100) + '%' : '普通') +
      '  /  ' +
      items[0].duration_s.toFixed(2) +
      ' s'
    for (const [label, format] of [
      ...(items.some((r) => r?.preparation)
        ? [
            ['提前配平', (r) => time(r.preparation?.duration_s)],
            [
              '准备冲量',
              (r) => (r.preparation ? disp(r.preparation.impulse_Ns / 1000, 'kN·s') : '—'),
            ],
            ['准备正功', (r) => (r.preparation ? disp(r.preparation.work_J / 1000, 'kJ') : '—')],
            ['准备附加位移', (r) => disp(r.preparation?.offset_m, 'm')],
            ['从准备到起效', (r) => time(r.from_preparation_s)],
          ]
        : []),
      ['推力起效', (r) => time(r.onset_s)],
      ['调整构型中推进', (r) => time(r.early_thrust_s)],
      ['90% 响应', (r) => time(r.t90_s)],
      ['增加 1 m/s', (r) => time(r.add_1m_s_s)],
      ...(items.some(
        (r) => r && r.direction.reduce((t, v, j) => t + v * r.initial_velocity_m_s[j], 0) < -1e-6,
      )
        ? [['速度反向', (r) => time(r.velocity_reversal_s)]]
        : []),
      ['稳定加速度', (r) => disp(r.final_axial_m_s2, 'm/s²')],
      ['沿指令增速', (r) => disp(r.gain_m_s, 'm/s')],
      ['新增横速', (r) => disp(r.added_lateral_m_s, 'm/s')],
      [
        '漂移比例',
        (r) =>
          r.drift_ratio === null
            ? '—'
            : (100 * r.drift_ratio).toFixed(1) + '%' + (r.boost_unavailable ? ' · 超限' : ''),
      ],
      ['关节正功', (r) => disp(r.work_J / 1000, 'kJ')],
      ['等效推进剂', (r) => disp(r.equivalent_kg, 'kg')],
      [
        '候选排序',
        (r) =>
          !r.decision
            ? '—'
            : r.decision.objective !== 'balanced'
              ? '仅速度'
              : '综合损失 ' + r.decision.score.toFixed(3),
      ],
      ['最大角差', (r) => r.max_attitude_deg.toFixed(1) + '°'],
    ]) {
      const line = body.insertRow()
      line.insertCell().textContent = label
      for (const entry of items) line.insertCell().textContent = entry ? format(entry) : '—'
    }
  }
}

function outcomes(s) {
  const trials = s.comparison()
  $('outcomes').hidden = !trials
  if (!trials) return
  const body = $('alternatives')
  body.replaceChildren()
  for (const t of trials) {
    const row = body.insertRow()
    const group = { mixed: '混合', pure: '纯肢体', fixed: '仅喷口', locked: '关节锁定' }[t.mode]
    const tag =
      group + (t.mode === 'fixed' || t.mode === 'locked' ? '' : t.fast ? ' · 快速' : ' · 综合')
    for (const value of [
      tag,
      t.settled_s?.toFixed(3) ?? '未达标',
      t.off_axis_deg.toFixed(1),
      (t.positive_J / 1000).toFixed(1),
      t.equivalent_kg.toFixed(3),
      t.cost?.toFixed(3) ?? '—',
    ]) {
      row.insertCell().textContent = value
    }
  }
  const a = trials[0]
  const use =
    a.concurrent_s > 0
      ? '摆肢与喷射重叠 ' + a.concurrent_s.toFixed(3) + ' 秒'
      : a.equivalent_kg > 0
        ? a.positive_J > 1e-7
          ? '摆肢与喷射分段执行'
          : '仅用喷口'
        : '全程未喷射'
  const wait =
    a.settled_s !== null && a.angular_entry_s < a.settled_s
      ? '角度与角速率达标后，附加速度再用 ' +
        (a.settled_s - a.angular_entry_s).toFixed(3) +
        ' 秒进入容差。'
      : ''
  text($('outcomeNote'), '首行为本次试飞，' + use + '。' + wait + '各组用相同权重评分。')
}

const costKeys = [
  ['time', '用时'],
  ['attitude', '姿态偏离'],
  ['work', '关节正功'],
  ['fuel', '推进剂'],
]
const stageNames = {
  pulse: '摆肢与脉冲喷射',
  curve: '连续摆肢',
  pivot: '摆臂与喷口',
  fixed: '固定姿势喷射',
  stroke: '分段摆动',
  swing: '单次摆动',
  limbs: '纯肢体',
  translate: '平移',
  barrel: '前进与滚转',
  arrest: '制动',
  brake: '低速制动',
  despin: '滑行消旋',
  roll: '持续滚转 45°',
}
const sourceNames = {
  practiced: '复用已验证动作',
  projected: '复用近似方向',
  catalogue: '库内选解',
  retimed: '在线调速',
  refit: '在线修正',
  generated: '在线生成',
  forecast: '在线估算',
  revalidated: '配平复核',
}
function livePlan(p, s) {
  const el = $('livePlan')
  const record = p.selections.at(-1)
  const pick = p.burn ? p.burn.decision : p.pair?.decision || (!p.motion && p.turnChoice)
  el.hidden = !!(
    record?.choice !== pick ||
    s.free ||
    s.temporary ||
    s.position ||
    p.passive ||
    p.standard ||
    p.pulse?.plan ||
    p.sweep?.plan ||
    !pick?.eligible ||
    p.chain.change ||
    p.chain.throw ||
    (!p.motion && p.turnError < 0.5 * rad && p.w.length() < 0.5 * rad)
  )
  if (el.hidden) return
  const number =
    pick.objective === 'balanced'
      ? '预计损失 ' + pick.score.toFixed(3)
      : pick.objective === 'gain' && pick.gain_m_s > 0
        ? '6 秒预计增速 ' + pick.gain_m_s.toFixed(2) + ' m/s'
        : '预计用时 ' + pick.duration_s.toFixed(3) + ' s'
  const source = pick.valvesOnly
    ? '在线分配喷口'
    : pick.task === 'brake' && pick.seed
      ? '在线重算制动路径'
      : p.sweep?.update
        ? '在线推演后半程'
        : pick.continuation
          ? '在线修正后半程'
          : sourceNames[record.motion_source]
  text(el, source + ' · ' + number + ' · ' + pick.eligible + ' 个候选')
}
function strategy(s) {
  // Prices are forecasts of the same stage. Never compare the price of
  // a single late correction with the cost of the completed manoeuvre.
  const box = $('strategy'),
    p = s.flights[0]
  const record = p.selections.at(-1)
  const price = record?.choice
  box.hidden = !price?.components || !Number.isFinite(price.score)
  if (box.hidden) return
  const mode = price.objective
  const balanced = mode === 'balanced'
  const gain = mode === 'gain' && price.gain_m_s > 0
  const title = balanced
    ? '综合损失 · 越低越好'
    : gain
      ? '6 秒预计增速 · 越高越好'
      : '预计用时 · 越短越好'
  const options = record.candidates
    .filter((x) => x.objective === mode && Number.isFinite(x.score))
    .sort((a, b) => a.score - b.score)
  const label = stageNames[price.task] || '转姿'
  text($('strategyName'), label + '  /  ' + title)
  text($('strategyCount'), (price.eligible ?? options.length) + ' 个候选')
  const second = options.find(
    (x) => x.score > price.score + 1e-7 && x.score.toFixed(3) !== price.score.toFixed(3),
  )
  const shown = [price]
  if (second) shown.push(second)
  const value = (x) => (gain ? x.gain_m_s : balanced ? x.score : x.duration_s)
  const limit = Math.max(...shown.map(value), 1e-7)
  const make = (tag, name, t = '') => {
    const e = document.createElement(tag)
    e.className = name
    e.textContent = t
    return e
  }
  const fill = (name, amount) => {
    const el = make('span', name)
    el.style.width = (100 * Math.max(0, amount)) / limit + '%'
    return el
  }
  const graph = $('planRows'),
    legend = $('costLegend')
  graph.replaceChildren()
  for (const [j, x] of shown.entries()) {
    const row = make('div', 'costRow')
    const bars = make('div', 'costBars')
    if (balanced) {
      for (const [key] of costKeys) bars.append(fill(key, x.components[key]))
    } else bars.append(fill('time', value(x)))
    const tags = make('span', '', j ? '备选' : '选用')
    const stamp = make('b', '', value(x).toFixed(3) + (balanced ? '' : gain ? ' m/s' : ' s'))
    row.append(tags, bars, stamp)
    graph.append(row)
  }
  legend.replaceChildren()
  if (balanced)
    for (const [k, name] of costKeys) {
      const tag = make('span', k, name + ' ' + price.components[k].toFixed(3))
      legend.append(tag)
    }
  const timing = record.time_s > 0 ? '第 ' + record.time_s.toFixed(2) + ' 秒' : '起步时'
  const comments = balanced
    ? ''
    : price.fallback
      ? '未找到容差内的方案，采用近似方向。'
      : '只按速度排序。'
  const source = price.valvesOnly
    ? '沿已有路径，在当前喷口朝向和供给限制下重新分配推力。'
    : price.task === 'brake' && price.seed
      ? '按松键时的速度和姿势重算摆臂、喷射和收姿。'
      : price.trial_s
        ? '以一次摆肢试飞为初值重新优化。'
        : {
            practiced: '两种初态均通过试飞，按当前状态复核出力。',
            projected: '该方向横漂超限，复用已验证的近似加速方向。',
            catalogue: '从已有动作中选择，执行时逐步校核。',
            retimed: '沿已知关节路径，按当前惯量和功率限制逐段计算速度。',
            refit: '从已有动作起步，按当前状态重算参数。',
            generated: '按当前状态生成关节路径并推演。',
            forecast: '按当前状态估算已有方案的耗时和代价。',
            revalidated: '复核已配平的姿势、装备与可用喷口。',
          }[record.motion_source]
  text($('planBasis'), comments + source + timing + '的阶段预测，完整表现见实测表。')
  text($('rankMeasure'), balanced ? '损失' : gain ? '增速 m/s' : '用时排名')
  const tbody = $('ranked')
  tbody.replaceChildren()
  for (const [i, x] of options.entries()) {
    const row = tbody.insertRow()
    const name = stageNames[x.task || price.task] || '转姿'
    const note = x.tuned
      ? ' · 修正'
      : x.pace != null && x.pace < 1
        ? ' · ' + Math.round(100 * x.pace) + '%'
        : ''
    const metric = balanced ? x.score.toFixed(4) : gain ? x.gain_m_s.toFixed(3) : String(i + 1)
    for (const v of [
      name + (x.trial_s ? ' · 练习' : '') + note,
      metric,
      x.duration_s.toFixed(3),
      x.angle_deg.toFixed(2),
      (x.positive_J / 1000).toFixed(1),
      x.equivalent_kg.toFixed(3),
    ])
      row.insertCell().textContent = v
  }
  text(
    $('rankingHint'),
    '首行为选用方案。同名动作可有不同关节路径、开阀时序或节奏。' +
      (options.some((x) => x.trial_s)
        ? '「练习」表示复用摆肢经验，「修正」表示本次针对新目标重新求解。'
        : '') +
      (gain
        ? '增速取 6 秒内沿指令方向的速度变化。用时取增速 1 m/s 的时间，滚转组合还计入 45° 滚转。'
        : '同分时保留候选顺序。仅比较当前阶段的可用方案。'),
  )
}
