// The 20 Hz log is a visualization only. The 120 Hz measures determine
// completion, maximum displacement and the terminal velocity check.
const $ = (id) => document.getElementById(id)
export function turnPlot(s) {
  const box = $('turnPlot')
  box.hidden = !s.trial || !s.testDone
  if (box.hidden) return
  const svg = box.querySelector('svg')
  svg.replaceChildren()
  const node = (tag, attrs, label = '') => {
    const n = document.createElementNS('http://www.w3.org/2000/svg', tag)
    for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, String(v))
    n.textContent = label
    svg.append(n)
    return n
  }
  const font = { 'font-size': 13, fill: '#bdcfe0' }
  const values = s.trace.map(([t, , , , p]) => [
    t,
    p.error_deg,
    p.power_W / 1000,
    p.valve_N.reduce((x, y) => x + y, 0) / 1000,
    Math.hypot(...(p.deviation?.extra_m || [])),
    p.deviation?.terminal_m_s ?? 0,
  ])
  const dt = s.result(0),
    d = s.flights[0].deviation.read()
  const x = (t) => 84 + (t * 374) / s.duration
  const rows = [
    ['角差', '°', '#70f2df', 2],
    ['关节正功率', 'kW', '#b3afff', 1],
    ['喷口总推力', 'kN', '#ffc371', 1],
    ['附加位移', 'm', '#8acaff', 4],
    ['附加速率', 'm/s', '#fd989c', 4],
  ]
  const outputs = []
  for (let tick = 0; tick <= s.duration; tick += s.duration / 6) {
    node('path', { d: 'M' + x(tick) + ' 7V205', stroke: '#243d51' })
    node('text', { ...font, x: x(tick), y: 222, 'text-anchor': 'middle' }, tick + ' s')
  }
  for (const [i, [label, , color]] of rows.entries()) {
    const floor = 39 + 41 * i
    const span = Math.max(1e-6, ...values.map((p) => p[i + 1]))
    const y = (v) => floor - (28 * v) / span
    node('text', { ...font, x: 0, y: floor - 6, fill: color }, label)
    node('path', { d: 'M84 ' + floor + 'H458', stroke: '#345167' })
    const line = values
      .map((p, j) => (j ? 'L' : 'M') + x(p[0]).toFixed(2) + ' ' + y(p[i + 1]).toFixed(2))
      .join('')
    node('path', { d: line + ' L458 ' + floor + ' H84 Z', fill: color, opacity: 0.09 })
    node('path', { d: line, stroke: color, 'stroke-width': 1.7, fill: 'none' })
    outputs.push(node('text', { ...font, x: 552, y: floor - 6, 'text-anchor': 'end', fill: color }))
  }
  if (dt)
    node('line', {
      x1: x(dt),
      x2: x(dt),
      y1: 6,
      y2: 205,
      stroke: '#9dbaed',
      'stroke-dasharray': '4 4',
    })
  const marker = node('line', { y1: 5, y2: 206, stroke: '#f7f9fc', 'stroke-width': 1.3 })
  const slider = $('inspectTime')
  slider.max = values.length - 1
  const show = (index) => {
    const row = values[index]
    slider.value = index
    marker.setAttribute('x1', x(row[0]))
    marker.setAttribute('x2', x(row[0]))
    $('atTime').textContent = row[0].toFixed(2) + ' s'
    for (const [i, [, unit, , digits]] of rows.entries())
      outputs[i].textContent = row[i + 1].toFixed(digits) + ' ' + unit
  }
  slider.oninput = () => show(Number(slider.value))
  const inspect = (e) => {
    const pt = new DOMPoint(e.clientX, e.clientY).matrixTransform(svg.getScreenCTM().inverse())
    const ratio = Math.min(1, Math.max(0, (pt.x - 84) / 374))
    show(Math.round(ratio * (values.length - 1)))
  }
  svg.onpointerdown = inspect
  svg.onpointermove = (e) => {
    if (e.pointerType === 'mouse' || e.buttons) inspect(e)
  }
  const high = values.reduce((k, row, i) => (row[5] > values[k][5] ? i : k), 0)
  show(
    values[high][5] > 1e-7
      ? high
      : values.reduce((k, row, i) => (row[2] > values[k][2] ? i : k), 0),
  )
  box.querySelector('figcaption').textContent = (s.pure ? '纯肢体' : '混合控制') + ' · 动作过程'
  $('trackNote').textContent =
    (dt ? '虚线标记停稳时刻。' : '') +
    '各行按本次峰值缩放，拖动查看 20 Hz 采样。120 Hz 复核中，最大附加位移 ' +
    d.peak_m.toFixed(3) +
    ' m，附加速率峰值 ' +
    d.peak_m_s.toFixed(4) +
    ' m/s，末值 ' +
    d.terminal_m_s.toFixed(4) +
    ' m/s。'
}
