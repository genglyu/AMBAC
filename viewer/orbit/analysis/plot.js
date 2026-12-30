const $ = (id) => document.getElementById(id)
const data = JSON.parse($('dataset').textContent)
const models = { rx78: '高达', zaku: '扎古', ball: '铁球', zeong: '吉翁号', oggo: '食人魔' }
const labels = {
  'mixed-normal': '混合综合',
  'mixed-fast': '混合 Shift',
  'pure-normal': '纯肢体综合',
  'pure-fast': '纯肢体快速',
  'fixed-normal': '仅喷口综合',
  'fixed-fast': '仅喷口快速',
  time: '只计用时',
  work: '只计正功',
  fuel: '只计推进剂',
  attitude: '只计偏离',
}
const measures = {
  settled_s: ['停稳耗时', 's', 3],
  loss: ['综合损失', '', 3],
  onset_s: ['首个转动响应', 's', 3],
  deviation_deg: ['姿态偏离', '°', 2],
  work_kJ: ['关节正功', 'kJ', 1],
  propellant_kg: ['推进剂', 'kg', 3],
  peak_m: ['附加位移峰值', 'm', 4],
  final_m_s: ['末速变化', 'm/s', 4],
}
const controls = data.controls.vehicles
const base = 'mixed-normal'
const normal = [base, 'mixed-fast', 'pure-normal', 'pure-fast', 'fixed-normal', 'fixed-fast']
const singles = [base, 'time', 'work', 'fuel', 'attitude']
const tests = [
  ['mixed-fast', base],
  [base, 'pure-normal'],
  ['mixed-fast', 'pure-fast'],
  [base, 'fixed-normal'],
  ['mixed-fast', 'fixed-fast'],
]
const colors = ['#72e6d5', '#79b8f8', '#afa6ff', '#ffbd70']
const fmt = (x, d = 2) => (x == null ? '—' : x.toFixed(d))
const average = (a) => (a.length ? a.reduce((s, x) => s + x, 0) / a.length : null)
const node = (tag, value, kind) => {
  const el = document.createElement(tag)
  if (value != null) el.textContent = value
  if (kind) el.className = kind
  return el
}
function fill(name, values) {
  $(name).replaceChildren(...values.map(([k, t]) => new Option(t, k)))
}
function table(id, headers, rows) {
  const obj = $(id)
  obj.replaceChildren()
  const header = obj.createTHead().insertRow()
  for (const t of headers) header.append(node('th', t))
  const body = obj.createTBody()
  for (const { fields, style } of rows) {
    const line = body.insertRow()
    if (style) line.className = style
    for (const field of fields) {
      const cell = line.insertCell()
      cell.textContent = field
      if (field === '超限' || field === '未停稳') cell.className = 'warn'
    }
  }
}
function stats(values) {
  $('stats').replaceChildren(
    ...values.map(([title, note, explanation]) => {
      const item = node('div', null, 'stat')
      item.append(node('small', title), node('b', note), node('span', explanation))
      return item
    }),
  )
}
let view = 'turn',
  craft = 'zaku',
  index = 21,
  csv = []
let records, pair, axes, policies, group
function setCraft(key) {
  craft = key
  $('craft').value = $('moveCraft').value = craft
  if (view === 'move') move()
  else inspect()
}
function setView(name) {
  view = name
  for (const b of document.querySelectorAll('[data-view]'))
    b.setAttribute('aria-pressed', String(b.dataset.view === name))
  const w = view === 'weights'
  $('attitude').hidden = name === 'move'
  $('motion').hidden = name !== 'move'
  $('sample').hidden = w
  $('compareTitle').textContent = w ? '单项权重与默认综合策略' : '逐轴对照'
  policies = w ? singles : normal
  const options = w ? singles.slice(1).map((k) => [k, base]) : tests
  fill(
    'compare',
    options.map(([a, b]) => [a + ',' + b, labels[a] + '  /  ' + labels[b]]),
  )
  if (w) $('metric').value = 'settled_s'
  refresh()
}
function refresh() {
  if (view === 'move') {
    move()
    return
  }
  const w = view === 'weights'
  group = w ? 'grid' : $('sample').value
  axes = data.turns[group].axes
  if (index >= axes.length) index = 0
  records = {}
  for (const k of data.fleet)
    records[k] = { ...data.turns[group].runs[k], ...(w ? data.turns.weights.runs[k] : {}) }
  pair = $('compare').value.split(',')
  const [left, right] = pair,
    met = $('metric').value
  const [label, unit, digits] = measures[met]
  const valid = (r) => r.settled_s !== null
  const statsFor = (a, b) =>
    a.flatMap((r, j) => (valid(r) && valid(b[j]) ? [[r[met], b[j][met]]] : []))
  let size = 0,
    diffs = []
  const pairs = []
  csv = []
  for (const k of data.fleet) {
    const entries = records[k],
      a = entries[left],
      b = entries[right]
    const z = statsFor(a, b)
    size += a.length
    diffs.push(...z.map(([u, v]) => u - v))
    pairs.push({ k, a, b, z })
    for (const policy of policies)
      for (const [j, t] of entries[policy].entries()) {
        csv.push({
          group,
          vehicle: k,
          axis_id: j,
          x: axes[j][0],
          y: axes[j][1],
          z: axes[j][2],
          policy,
          ...t,
        })
      }
  }
  const lower = diffs.filter((x) => x < -1e-8).length
  const greater = diffs.filter((x) => x > 1e-8).length
  const value = average(diffs)
  const best = labels[value <= 0 ? left : right]
  const display = value === null ? '—' : fmt(Math.abs(value), digits) + (unit ? ' ' + unit : '')
  const totals = (k) => data.fleet.flatMap((key) => records[key][k]).filter(valid)
  const a = totals(left),
    b = totals(right)
  stats([
    ['平均差值 · ' + label, display, Math.abs(value) < 1e-8 ? '两组相同' : best + '更低'],
    [
      labels[left] + '停稳',
      a.length + ' / ' + size,
      '摆肢与喷射重叠 ' + a.filter((r) => r.overlap_s > 0).length + ' 项',
    ],
    [
      labels[right] + '停稳',
      b.length + ' / ' + size,
      '摆肢与喷射重叠 ' + b.filter((r) => r.overlap_s > 0).length + ' 项',
    ],
    ['两组均停稳', diffs.length + ' 项', '未能配对 ' + (size - diffs.length) + ' 项'],
  ])
  const title = (k, j) => {
    const x = records[k][left][j],
      y = records[k][right][j]
    const describe = (r) => (valid(r) ? fmt(r[met], digits) + unit : '未停稳')
    return (
      models[k] +
      ' · ' +
      axisLabel(j) +
      '　' +
      labels[left] +
      ' ' +
      describe(x) +
      ' / ' +
      labels[right] +
      ' ' +
      describe(y)
    )
  }
  $('legend').textContent =
    '列号对应转轴。点选格子查看原始读数。颜色越深，差值越小。右列是各机共同达标项的均值，单位为' +
    (unit || '无量纲损失') +
    '。'
  if (!unit)
    $('legend').textContent =
      '列号对应转轴。点选格子查看原始读数。颜色越深，差值越小。右列是共同达标项的平均损失。'
  const scale = Math.max(...diffs.map(Math.abs), 1e-8),
    grid = $('matrix')
  grid.style.gridTemplateColumns = '64px repeat(' + axes.length + ',minmax(17px,1fr)) 157px'
  grid.replaceChildren(node('span', '转轴', 'head'))
  for (let i = 0; i < axes.length; i++) grid.append(node('span', String(i).padStart(2, '0'), 'no'))
  grid.append(node('span', labels[left] + ' / ' + labels[right], 'compare'))
  for (const { k, a, b, z } of pairs) {
    const key = node('button', models[k], 'vehicle')
    key.dataset.key = k
    key.onclick = () => setCraft(k)
    grid.append(key)
    for (let j = 0; j < axes.length; j++) {
      const d = a[j][met] - b[j][met]
      const validPair = valid(a[j]) && valid(b[j])
      const state = !validPair ? 'fail' : Math.abs(d) <= 1e-8 ? 'same' : d < 0 ? 'good' : 'bad'
      const cell = node('button', null, 'cell ' + state)
      if (state === 'good' || state === 'bad') {
        const power = Math.round(45 + 55 * Math.sqrt(Math.abs(d) / scale))
        cell.style.backgroundColor =
          'color-mix(in srgb,' + (d < 0 ? '#38baa6' : '#ec9c54') + ' ' + power + '%,#1f3242)'
      }
      cell.title = title(k, j)
      cell.setAttribute('aria-label', cell.title)
      cell.dataset.key = k
      cell.dataset.i = j
      cell.onclick = () => {
        index = j
        setCraft(k)
      }
      grid.append(cell)
    }
    const label = z.length
      ? fmt(average(z.map((x) => x[0])), digits) + ' / ' + fmt(average(z.map((x) => x[1])), digits)
      : '无共同达标项'
    grid.append(node('span', label, 'compare'))
  }
  $('finding').textContent =
    '在 ' +
    diffs.length +
    ' 个配对动作中，' +
    labels[left] +
    '的' +
    label +
    '更低 ' +
    lower +
    ' 项，' +
    labels[right] +
    '更低 ' +
    greater +
    ' 项，相同 ' +
    (diffs.length - lower - greater) +
    ' 项。' +
    (w
      ? '每次只给一项 100% 权重并重新飞行。图中的综合损失统一按默认权重复算。'
      : '只统计双方均停稳的动作，未达标项保留在分母。')
  fill(
    'axis',
    axes.map((_, j) => [j, axisLabel(j)]),
  )
  inspect()
}
function axisLabel(j) {
  const raw = axes[j],
    n = Math.hypot(...raw)
  const dir = group === 'grid' ? raw : raw.map((x) => fmt(x / n, 3))
  return String(j).padStart(2, '0') + '   (' + dir.join(', ') + ')'
}
function breakdown() {
  const svg = $('diagram')
  svg.replaceChildren()
  function shape(tag, attrs, label) {
    const e = document.createElementNS('http://www.w3.org/2000/svg', tag)
    for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v)
    if (label != null) e.textContent = label
    svg.append(e)
  }
  const t = (x, y, msg, color = '#c9deea', other = {}) =>
    shape('text', { x, y, fill: color, ...other }, msg)
  t(1, 16, '实测综合损失分解', '#c2d1df')
  const series = policies.map((p) => records[craft][p][index])
  const scale = 196 / Math.max(0.05, ...series.map((r) => r.loss || 0))
  for (const [j, r] of series.entries()) {
    const y = 43 + j * 31
    t(1, y + 4, labels[policies[j]])
    if (r.loss == null) {
      t(91, y + 4, '未停稳', '#8fa4b1')
      continue
    }
    const pw = data.models[craft].power.combined_W
    const values = [
      r.settled_s / 6,
      r.deviation_deg / 150,
      (0.15 * r.work_kJ * 1000) / pw,
      (0.15 * r.propellant_kg * data.models[craft].propellant.effective_m_s) / r.mass_kg,
    ]
    if (Math.abs(values.reduce((s, v) => s + v, 0) - r.loss) > 1e-8)
      throw Error('分项合计与记录不一致')
    let x = 90
    for (const [i, v] of values.entries()) {
      if (v > 0) shape('rect', { x, y: y - 6, width: v * scale, height: 12, fill: colors[i] })
      x += v * scale
    }
    t(350, y + 4, fmt(r.loss, 3), '#dceef9', { 'text-anchor': 'end' })
  }
  $('terms').replaceChildren(
    ...['停稳时间 50%', '姿态偏离 20%', '关节正功 15%', '等效推进剂 15%'].map((m, i) => {
      const s = node('span', m),
        key = node('i')
      key.style.background = colors[i]
      s.prepend(key)
      return s
    }),
  )
}
function inspect() {
  $('axis').value = index
  document
    .querySelectorAll('#matrix button')
    .forEach((c) =>
      c.setAttribute(
        'aria-pressed',
        String(c.dataset.key === craft && (c.dataset.i == null || Number(c.dataset.i) === index)),
      ),
    )
  $('axisTitle').textContent = models[craft] + '　/　转轴 ' + String(index).padStart(2, '0')
  breakdown()
  const rows = policies.map((p) => {
    const r = records[craft][p][index]
    return {
      style: p === pair[0] ? 'primary' : p === pair[1] ? 'secondary' : '',
      fields: [
        labels[p],
        r.settled_s == null ? '未停稳' : fmt(r.settled_s, 3),
        fmt(r.deviation_deg, 1),
        fmt(r.work_kJ, 1),
        fmt(r.propellant_kg, 3),
        fmt(r.overlap_s, 3),
        fmt(r.peak_m, 3),
        fmt(r.final_m_s, 4),
      ],
    }
  })
  table(
    'one',
    ['控制方案', '停稳 s', '偏离 °', '正功 kJ', '推进剂 kg', '重叠 s', '偏移 m', '末速 m/s'],
    rows,
  )
  const info = (p) => {
    const r = records[craft][p][index]
    if (r.settled_s === null) return labels[p] + '未停稳'
    const motion =
      r.overlap_s > 0
        ? '摆肢并喷射'
        : r.propellant_kg === 0
          ? '只用肢体'
          : r.work_kJ === 0
            ? '只用喷口'
            : '分段执行'
    return labels[p] + motion + '，' + fmt(r.onset_s, 3) + ' 秒起转'
  }
  $('why').textContent =
    pair.map(info).join('。') +
    '。起转取首个角速率达到 0.5°/s 的时刻。重叠指摆肢同时喷射。偏移和末速是相对惯性轨迹的附加量。'
  $('note').textContent =
    group === 'held'
      ? '新转轴没有预存答案。表中的时间包含在线试算占用的仿真步。'
      : 'X 向前、Y 向左、Z 向上。打开试飞场后按 Y 复测，Shift + Y 测快速转姿。'
  $('simulate').hidden = group === 'held'
  $('simulate').href = 'orbit.html#vehicle=' + craft + '&axis=' + axes[index].join(',')
}

function move() {
  const cap = Number($('cone').value)
  const select = (a) => !a.boost || a.tolerance === cap
  const all = data.fleet.flatMap((k) =>
    controls[k].axes.filter(select).map((t) => ({ vehicle: k, ...t })),
  )
  const fast = all.filter((a) => a.boost)
  const normal = all.filter((a) => !a.boost)
  const legal = fast.filter((a) => !a.boost_unavailable)
  const faster = fast.filter(
    (x, i) => x.gain_m_s > normal[i].gain_m_s + 1e-6 && !x.boost_unavailable,
  )
  const success = data.fleet
    .flatMap((k) => controls[k].reversal)
    .filter((t) => t.velocity_reversal_s != null)
  stats([
    [
      'Shift 容差内',
      legal.length + ' / ' + fast.length,
      '五机 × 6 方向，容差 ' + Math.round(100 * cap) + '%',
    ],
    ['需采用近似方向', fast.length - legal.length + ' 项', '超限项单列'],
    ['容差内加速有收益', faster.length + ' / ' + legal.length, '相对普通模式的轴向增速'],
    ['12 秒内完成倒飞', success.length + ' / 10', '五机 × 两种模式，容差 20%'],
  ])
  const directions = {
    W: 'W  前进',
    S: 'S  后退',
    A: 'A  左移',
    D: 'D  右移',
    U: '空格  上升',
    N: 'Ctrl  下降',
  }
  const selected = all.filter((a) => a.vehicle === craft)
  const rows = selected.map((t) => ({
    fields: [
      directions[t.code],
      t.boost ? 'Shift' : '普通',
      fmt(t.onset_s, 3),
      fmt(t.t90_s, 3),
      fmt(t.add_1m_s_s, 3),
      fmt(t.gain_m_s, 3),
      fmt(t.added_lateral_m_s, 3),
      t.drift_ratio == null ? '—' : fmt(100 * t.drift_ratio, 1) + '%',
      fmt(t.max_attitude_deg, 1),
      fmt(t.equivalent_kg, 3),
      t.boost ? (t.boost_unavailable ? '超限' : '通过') : '—',
    ],
    style: t.boost && !t.boost_unavailable ? 'primary' : '',
  }))
  table(
    'axesMove',
    [
      '指令',
      '模式',
      '起效 s',
      '90% s',
      '+1 m/s 用时',
      '沿轴 m/s',
      '横向 m/s',
      '侧偏比',
      '角差 °',
      '推进剂 kg',
      '容差',
    ],
    rows,
  )
  const missed = selected.filter((x) => x.boost_unavailable).map((x) => directions[x.code])
  $('moveNote').textContent =
    '从静止出发。' +
    models[craft] +
    (missed.length
      ? '在 ' +
        missed.join('、') +
        ' 方向未找到容差内的加速方案，表中保留接近目标的可行推力实测结果。'
      : '六个方向都找到容差内的方案。') +
    '未达到或数据不足的计时显示为横线。'
  const rev = data.fleet.flatMap((k) => controls[k].reversal.map((r) => ({ vehicle: k, ...r })))
  table(
    'reverse',
    [
      '机体',
      '模式',
      '切换前进速 m/s',
      '反向起效 s',
      '90% 响应 s',
      '12 秒内过零 s',
      '延长观察过零 s',
    ],
    rev.map((r) => ({
      style: r.vehicle === craft ? 'primary' : '',
      fields: [
        models[r.vehicle],
        r.fast ? 'Shift' : '普通',
        fmt(r.before_m_s[0], 3),
        fmt(r.onset_s, 3),
        fmt(r.t90_s, 3),
        fmt(r.velocity_reversal_s, 3),
        r.velocity_reversal_s == null ? fmt(r.extended_reversal_s, 3) : '已过零',
      ],
    })),
  )
  csv = [
    ...all.map((r) => ({ group: 'axes', ...r })),
    ...rev.map((r) => ({ group: 'reversal', ...r, before_m_s: r.before_m_s.join(' ') })),
  ]
}
function download() {
  const keys = [...new Set(csv.flatMap((r) => Object.keys(r)))]
  const escape = (x) => (x == null ? '' : '"' + String(x).replaceAll('"', '""') + '"')
  const text = [
    keys.join(','),
    ...csv.map((row) => keys.map((k) => escape(row[k])).join(',')),
  ].join('\r\n')
  const a = node('a')
  a.href = URL.createObjectURL(new Blob(['\ufeff' + text], { type: 'text/csv;charset=utf-8' }))
  a.download = 'AMBAC-' + (view === 'turn' ? group : view) + '.csv'
  a.click()
  setTimeout(() => URL.revokeObjectURL(a.href), 1000)
}
fill(
  'metric',
  Object.entries(measures).map(([k, [m, u]]) => [k, m + (u ? ' / ' + u : '')]),
)
for (const name of ['craft', 'moveCraft']) {
  fill(
    name,
    data.fleet.map((k) => [k, models[k]]),
  )
  $(name).value = craft
  $(name).onchange = () => setCraft($(name).value)
}
for (const name of ['sample', 'compare', 'metric', 'cone']) $(name).onchange = refresh
for (const b of document.querySelectorAll('[data-view]')) b.onclick = () => setView(b.dataset.view)
$('axis').onchange = () => {
  index = Number($('axis').value)
  inspect()
}
$('save').onclick = download
$('digest').textContent = '离线试飞场 SHA-256  ' + data.signature.slice(0, 16)
setView('turn')
