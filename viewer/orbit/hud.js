import { Vector3 } from 'three'
import { clamp, rad } from './mechanics.js'
import { actions, label } from './mission.js'
import { labelItem } from './equipment.js'
const $ = (id) => document.getElementById(id)
const aqua = '#71f6ea',
  amber = '#ffc371',
  white = '#f2faff'
const two = (n) => String(n).padStart(2, '0')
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
    dir: Math.atan2(v.y * h, v.x * w),
  }
}
function arrow(g, p, tone) {
  g.save()
  g.translate(p.x, p.y)
  g.rotate(p.dir)
  line(g, -5, -8, 5, 0, tone, 2.7)
  line(g, 5, 0, -5, 8, tone, 2.7)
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
  if (l > 82) {
    const ax = (p.x - x) / l,
      ay = (p.y - y) / l
    g.setLineDash([3, 7])
    line(g, x + ax * 27, y + ay * 27, p.x - ax * 39, p.y - ay * 39, '#9dfcf5ac', 1)
    g.setLineDash([])
  }
  if (p.edge) arrow(g, p, aqua)
  else {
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
    g.fillText('机头  ' + s.aiming.toFixed(1) + '°', p.x, p.y + 38)
  }
  if (meta.gate && !s.trial) {
    const a = point(meta.gate, w, h, 0.89)
    if (a.edge) {
      arrow(g, a, amber)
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
  text($('speed'), v.toFixed(s.position && v < 0.1 ? 3 : 1))
  const c = p.chain,
    ports = p.manifold.ports
  text($('impulse'), impulse(p.impulse, 1))
  text($('installed'), String(ports.length))
  text($('ignition'), String(ports.filter((x) => x.force > 0).length))
  text($('rate'), (p.w.length() / rad).toFixed(1))
  text($('wheel'), Math.round(100 * (1 - clamp(p.wheelUse, 0, 1))).toString())
  text($('error'), (p.turnError / rad).toFixed(1))
  text(
    $('distance'),
    s.position
      ? '偏离标记点 ' + s.position.distanceTo(p.xyz).toFixed(2) + ' m'
      : '距起点 ' + p.xyz.length().toFixed(1) + ' m',
  )
  text($('task'), s.trial ? '定向测试' : s.gate === 5 ? '全程完成' : '穿越航环')
  text($('number'), s.trial ? '30°' : two(Math.min(5, s.gate + 1)) + ' / 05')
  if (!$('route').children.length)
    for (let i = 0; i < 5; i++) $('route').append(document.createElement('span'))
  ;[...$('route').children].forEach((c, i) => {
    const idx = s.trial ? Math.min(5, Math.floor((5 * s.seconds) / 18)) : s.gate
    const next = i < idx ? 'past' : i === idx ? 'now' : ''
    if (c.className !== next) c.className = next
  })
  text(
    $('goal'),
    s.trial
      ? s.seconds.toFixed(1) + ' / 18.0 s'
      : s.gate === 5
        ? '自由飞行'
        : s.missed[s.selected]
          ? '返回入环侧'
          : two(s.gate + 1) + ' 号环  ·  ' + Math.round(meta.distance) + ' m',
  )
  text($('pilotName'), s.selected ? '常规姿控' : 'AMBAC 协同')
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
  text(
    $('modeLine'),
    s.free
      ? '独立观察 · 机头偏离 ' + s.aiming.toFixed(1) + '°'
      : s.position
        ? parking
        : p.motion
          ? '调整喷口朝向'
          : p.returning
            ? '关节复位中'
            : '跟随视线',
  )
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
    node.hidden = node.dataset.gear === 'weapon' ? !c.kit : !c.items.has('shield')
    if (node.dataset.step === 'shield') node.disabled = !c.shield
  }
  $('lock').classList.toggle('lit', p.returning || p.standard)
  $('watch').classList.toggle('lit', s.free)
  $('pin').classList.toggle('lit', !!s.position)
  text($('clock'), m.scale + '×')
  for (const b of document.querySelectorAll('[data-step],[data-key]')) {
    const k = b.dataset.step || b.dataset.key
    b.classList.toggle(
      'lit',
      s.pressed.has(k) ||
        (k === 'park' && !!s.position) ||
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
}
export function summary(s) {
  outlets(s.pilot)
  const [a, b] = s.flights
  text($('comparisonTitle'), s.trial ? '30° 定向测试' : '同输入对照')
  text(
    $('summaryLine'),
    s.src.label +
      '  /  已仿真 ' +
      s.seconds.toFixed(2) +
      ' 秒  /  当前跟踪' +
      (s.selected ? '常规姿控' : '协同机体'),
  )
  const measures = [
    ['喷口总冲量', (p) => impulse(p.impulse) + ' kN·s'],
    ...(!s.trial ? [['平移请求期间', (p) => impulse(p.translationNs) + ' kN·s']] : []),
    ['质心位移', (p) => p.xyz.length().toFixed(2) + ' m'],
    ['质心速率', (p) => p.velocity.length().toFixed(2) + ' m/s'],
    ['姿态角差', (p) => (p.turnError / rad).toFixed(2) + '°'],
    ['均方根角差', (p) => (p.rms / rad).toFixed(2) + '°'],
    ['机体转速', (p) => (p.w.length() / rad).toFixed(2) + ' °/s'],
    ['轮系余量', (p) => (100 * (1 - clamp(p.wheelUse, 0, 1))).toFixed(1) + ' %'],
    ['遮挡关阀', (p) => p.manifold.occluded + ' 次'],
    ...(!s.trial ? [['通过航环', (_, i) => s.passage[i] + ' / 5']] : []),
  ]
  if (s.trial)
    measures.unshift([
      '转姿用时',
      (_, i) =>
        !s.testDone ? '测试中' : s.result(i) === null ? '未达标' : s.result(i).toFixed(3) + ' s',
    ])
  const tbody = $('comparisonBody')
  tbody.replaceChildren()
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
      : s.trial
        ? s.testDone
          ? '有机体未达标，不能据此判断节省。'
          : '测试仍在进行。'
        : '自由驾驶中两组路径可能不同，请同时比较位移、角差和完成情况。') +
      (Math.max(a.peakWheel, b.peakWheel) > 0.999 ? '至少一根轮轴曾满载，卸载成本未计入。' : ''),
  )
}
