const $ = (id) => document.getElementById(id)
const data = JSON.parse($('dataset').textContent)
const models = { rx78: '高达', zaku: '扎古', ball: '铁球', zeong: '吉翁号', oggo: '食人魔' }
const labels = {
  'mixed-normal': '协同 · 综合',
  'mixed-fast': '协同 · Shift',
  'pure-normal': '纯肢体综合',
  'pure-fast': '纯肢体快速',
  'fixed-normal': '仅喷口综合',
  'fixed-fast': '仅喷口快速',
  'prior-normal': '练习前综合',
  'prior-fast': '练习前快速',
  thrift: '耗剂 60%',
  equal: '四项等权',
  rapid: '用时 80%',
  time: '只计用时',
  work: '只计正功',
  fuel: '只计推进剂',
  attitude: '只计偏离',
}
const measures = {
  settled_s: ['停稳耗时', 's', 3],
  loss: ['综合损失', '', 3],
  onset_s: ['首个转动响应', 's', 3],
  angular_entry_s: ['角度与角速率达标', 's', 3],
  braking_delay_s: ['等待附加速度达标', 's', 3],
  deviation_deg: ['姿态偏离', '°', 2],
  work_kJ: ['关节正功', 'kJ', 1],
  overlap_s: ['摆肢喷射重叠', 's', 3],
  propellant_kg: ['推进剂', 'kg', 3],
  peak_m: ['附加位移峰值', 'm', 4],
  final_m_s: ['末速变化', 'm/s', 4],
}
const controls = data.controls.vehicles
const base = 'mixed-normal'
const normal = [base, 'mixed-fast', 'pure-normal', 'pure-fast', 'fixed-normal', 'fixed-fast']
const variants = [base, ...Object.keys(data.turns.weights.preferences)]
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
const solverNames = {
  catalogue: '沿用候选',
  retimed: '在线调速',
  refit: '修正轨迹',
  generated: '现场生成',
  forecast: '在线估算',
  unrecorded: '未记选解',
  below_onset: '未达起转',
}

function showSolvers(size) {
  $('solverCount').textContent = '　每组 ' + size + ' 次请求'
  const rows = policies.map((p) => {
    const trials = data.fleet.flatMap((k) => records[k][p])
    return {
      style: p === pair[0] ? 'primary' : p === pair[1] ? 'secondary' : '',
      fields: [
        labels[p],
        ...Object.keys(solverNames).map(
          (key) => trials.filter((r) => r.first_solver === key).length,
        ),
      ],
    }
  })
  table('solvers', ['首次决策', ...Object.values(solverNames)], rows)
}
const names = ['停稳时间', '姿态偏离', '关节正功', '推进剂']
const defaults = [50, 20, 15, 15]
const trials = { [base]: defaults, ...data.turns.weights.preferences }
const presets = { restore: base, fastest: 'time', thrift: 'thrift', equal: 'equal', rapid: 'rapid' }
let bias = defaults.slice()
const shares = () => {
  const v = view === 'weights' ? bias : defaults
  const n = v.reduce((s, x) => s + x, 0)
  return v.map((x) => x / n)
}
function components(k, r) {
  const w = shares()
  const { power, propellant } = data.models[k]
  return [
    (w[0] * r.settled_s) / 3,
    (w[1] * r.deviation_deg) / 30,
    (w[2] * r.work_kJ * 1000) / power.combined_W,
    (w[3] * r.propellant_kg * propellant.effective_m_s) / r.mass_kg,
  ]
}
const percent = (n) => (n * 100).toFixed(1).replace(/\.0$/, '') + '%'
function assess() {
  const w = shares()
  const matched = variants.find((p) => trials[p].every((v, i) => Math.abs(v / 100 - w[i]) < 1e-10))
  for (const [id, p] of Object.entries(presets))
    $(id).setAttribute('aria-pressed', String(p === matched))
  const s = data.turns.weights.resolved[matched]
  $('resolved').textContent = s
    ? '按这组权重重新求解的 ' +
      s.attempts +
      ' 项中，与默认及四个单项策略重评后的最低损失相比，' +
      s.lower +
      ' 项更低，' +
      s.equal +
      ' 项持平，' +
      s.higher +
      ' 项更高。'
    : matched
      ? '表中「' + labels[matched] + '」已按当前权重试飞。其他行保留原轨迹，按当前权重重新计分。'
      : '当前配比没有预先试飞的记录。下方比较八条既有轨迹，重新求解可能找到更好的解。'
  const items = document.querySelectorAll('#sliders label')
  items.forEach((el, i) => {
    el.querySelector('input').value = String(bias[i])
    el.querySelector('input').setAttribute('aria-valuetext', bias[i] + '，占 ' + percent(w[i]))
    el.querySelector('output').textContent = percent(w[i])
  })
  for (const k of data.fleet)
    for (const p of policies) {
      records[k][p] = records[k][p].map((r) => ({
        ...r,
        default_loss: r.loss,
        loss: r.loss == null ? null : components(k, r).reduce((a, b) => a + b, 0),
      }))
    }
}
function rankObserved() {
  const ranked = policies
    .map((p) => [p, records[craft][p][index].loss])
    .filter(([, score]) => score !== null)
    .sort((a, b) => a[1] - b[1])
  if (!ranked.length) {
    $('change').textContent = '当前方向没有通过约束检查的轨迹。'
    return
  }
  const best = ranked[0][1]
  const msg = ranked
    .filter(([, score]) => score <= best + 1e-8)
    .map(([p]) => labels[p])
    .join('、')
  $('change').textContent =
    models[craft] +
    ' · 转轴 ' +
    String(index).padStart(2, '0') +
    ' 当前最低损失为 ' +
    fmt(best, 3) +
    '，来自' +
    msg +
    (best === 0 ? '。零分只说明加权项为零，停稳耗时另列。' : '。')
}
function setWeights(next) {
  bias = next.slice()
  $('metric').value = 'loss'
  refresh()
}
for (const [i, label] of names.entries()) {
  const item = node('label'),
    slider = node('input'),
    output = node('output')
  item.style.setProperty('--term', colors[i])
  Object.assign(slider, {
    type: 'range',
    id: 'share' + i,
    min: 0,
    max: 100,
    step: 1,
    value: bias[i],
  })
  slider.setAttribute('aria-label', label + '相对权重')
  slider.setAttribute('aria-describedby', 'rescoreNote')
  output.setAttribute('for', slider.id)
  item.append(node('span', label), output, slider)
  slider.oninput = () => {
    const raw = bias.slice()
    raw[i] = Number(slider.value)
    if (raw.every((x) => x === 0)) raw[i] = 1
    setWeights(raw)
  }
  $('sliders').append(item)
}
for (const [id, p] of Object.entries(presets)) {
  $(id).onclick = () => {
    if (p !== base) $('compare').value = p + ',' + base
    setWeights(trials[p])
  }
}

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
  $('rescore').hidden = !w
  $('compareTitle').textContent = w ? '各组权重与默认策略' : '逐轴对照'
  const extra = !w && data.turns[$('sample').value].window === 60
  policies = w ? variants : extra ? [...normal, 'prior-normal', 'prior-fast'] : normal
  const options = w
    ? variants.slice(1).map((k) => [k, base])
    : extra
      ? [...tests, [base, 'prior-normal'], ['mixed-fast', 'prior-fast']]
      : tests
  const keep = $('compare').value
  fill(
    'compare',
    options.map(([a, b]) => [a + ',' + b, labels[a] + '  /  ' + labels[b]]),
  )
  if ([...$('compare').options].some((o) => o.value === keep)) $('compare').value = keep
  if (w) $('metric').value = 'loss'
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
  if (w) assess()
  pair = $('compare').value.split(',')
  const [left, right] = pair,
    met = $('metric').value
  const [label, unit, digits] = measures[met]
  const valid = (r) => r.settled_s !== null
  const statsFor = (a, b) =>
    a.flatMap((r, j) => (valid(r) && valid(b[j]) ? [[r[met], b[j][met]]] : []))
  let size = 0,
    closed = 0,
    diffs = []
  const joint = []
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
    for (const [j, r] of a.entries()) {
      if (!valid(r) || !valid(b[j])) continue
      if (r.overlap_s > 0) joint.push([r[met], b[j][met]])
      else if (r.propellant_kg === 0) closed++
    }
    for (const policy of policies)
      for (const [j, raw] of entries[policy].entries()) {
        const { default_loss, ...t } = raw
        csv.push({
          group: w ? 'weights' : group,
          vehicle: k,
          angle_deg: data.turns[group].angle,
          window_s: data.turns[group].window,
          axis_id: j,
          x: axes[j][0],
          y: axes[j][1],
          z: axes[j][2],
          policy,
          ...t,
          ...(w
            ? {
                loss: default_loss,
                review_loss: t.loss,
                trial_weight_time: trials[policy][0] / 100,
                trial_weight_attitude: trials[policy][1] / 100,
                trial_weight_work: trials[policy][2] / 100,
                trial_weight_propellant: trials[policy][3] / 100,
                weight_time: shares()[0],
                weight_attitude: shares()[1],
                weight_work: shares()[2],
                weight_propellant: shares()[3],
              }
            : {}),
        })
      }
  }
  const lower = diffs.filter((x) => x < -1e-8).length
  showSolvers(size)
  const greater = diffs.filter((x) => x > 1e-8).length
  const value = average(diffs)
  const best = labels[value <= 0 ? left : right]
  const display = value === null ? '—' : fmt(Math.abs(value), digits) + (unit ? ' ' + unit : '')
  const totals = (k) => data.fleet.flatMap((key) => records[key][k]).filter(valid)
  const a = totals(left),
    b = totals(right)
  stats([
    [
      '平均差值 · ' + label,
      display,
      value === null ? '无共同达标项' : Math.abs(value) < 1e-8 ? '两组相同' : best + '更低',
    ],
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
    '列号对应转轴。点选格子查看原始读数。颜色越亮，差值越大。右列是各机共同达标项的均值，单位为' +
    (unit || '无量纲损失') +
    '。'
  if (!unit)
    $('legend').textContent =
      '列号对应转轴。点选格子查看原始读数。颜色越亮，差值越大。右列是共同达标项的平均损失。'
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
      const joined = valid(a[j]) && a[j].overlap_s > 0
      if (joined) cell.classList.add('overlap')
      cell.title =
        title(k, j) +
        (joined ? '，' + labels[left] + '摆肢与喷射重叠 ' + fmt(a[j].overlap_s, 3) + ' 秒' : '')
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
  $('nextJoint').disabled = !grid.querySelector('.overlap')
  $('nextJoint').title = '依次查看「' + labels[left] + '」中摆肢和喷射同时进行且停稳的转轴'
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
      ? '四个单项组和三个混合权重组均单独试飞。图中的损失按上方滑块重算。'
      : '只统计双方均停稳的动作，未达标项保留在分母。')
  const other = diffs.length - joint.length - closed
  let note =
    '在这 ' +
    diffs.length +
    ' 对中，左侧方案有 ' +
    joint.length +
    ' 项同时摆肢和喷射，' +
    closed +
    ' 项全程关阀' +
    (other ? '，其余 ' + other + ' 项喷射时没有同时摆肢。' : '。')
  if (joint.length) {
    const summary = (side) =>
      fmt(average(joint.map((values) => values[side])), digits) + (unit ? ' ' + unit : '')
    const lower = joint.filter(([x, y]) => x < y - 1e-8).length
    const higher = joint.filter(([x, y]) => x > y + 1e-8).length
    note +=
      '只看这 ' +
      joint.length +
      ' 项联合动作，两侧平均' +
      label +
      '分别为 ' +
      summary(0) +
      ' 和 ' +
      summary(1) +
      '。左侧更低 ' +
      lower +
      ' 项，相同 ' +
      (joint.length - lower - higher) +
      ' 项，更高 ' +
      higher +
      ' 项。'
  }
  $('observed').textContent = diffs.length ? note : '没有可比较的共同停稳记录。'
  fill(
    'axis',
    axes.map((_, j) => [j, axisLabel(j)]),
  )
  inspect()
}
function axisLabel(j) {
  const raw = axes[j],
    n = Math.hypot(...raw)
  const dir = ['grid', 'middle', 'long'].includes(group) ? raw : raw.map((x) => fmt(x / n, 3))
  return String(j).padStart(2, '0') + '   (' + dir.join(', ') + ')'
}
function breakdown() {
  const svg = $('diagram')
  svg.replaceChildren()
  svg.setAttribute('viewBox', '0 0 356 ' + (50 + 31 * policies.length))
  function shape(tag, attrs, label) {
    const e = document.createElementNS('http://www.w3.org/2000/svg', tag)
    for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v)
    if (label != null) e.textContent = label
    svg.append(e)
  }
  const t = (x, y, msg, color = '#c9deea', other = {}) =>
    shape('text', { x, y, fill: color, ...other }, msg)
  t(1, 16, '仿真综合损失分解', '#c2d1df')
  const series = policies.map((p) => records[craft][p][index])
  const scale = 196 / Math.max(0.05, ...series.map((r) => r.loss || 0))
  for (const [j, r] of series.entries()) {
    const y = 43 + j * 31
    t(1, y + 4, labels[policies[j]])
    if (r.loss == null) {
      t(91, y + 4, '未停稳', '#8fa4b1')
      continue
    }
    const values = components(craft, r)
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
    ...names
      .map((label, i) => label + ' ' + percent(shares()[i]))
      .map((m, i) => {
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
  // A custom deep link or a keyboard selection can be well beyond
  // the first ten columns on a phone. Keep the current cell in view.
  const highlight = $('matrix').querySelector('.cell[aria-pressed="true"]')
  const scroller = $('matrix').parentElement
  if (highlight && scroller.scrollWidth > scroller.clientWidth) {
    const x = highlight.getBoundingClientRect().left - scroller.getBoundingClientRect().left
    if (x < 68 || x + highlight.clientWidth > scroller.clientWidth - 4)
      scroller.scrollLeft += x - (scroller.clientWidth + 64 - highlight.clientWidth) / 2
  }
  $('axisTitle').textContent = models[craft] + '　/　转轴 ' + String(index).padStart(2, '0')
  breakdown()
  if (view === 'weights') rankObserved()
  const rows = policies.map((p) => {
    const r = records[craft][p][index]
    return {
      style: p === pair[0] ? 'primary' : p === pair[1] ? 'secondary' : '',
      fields: [
        labels[p],
        solverNames[r.first_solver],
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
    [
      '控制方案',
      '首次决策',
      '停稳 s',
      '偏离 °',
      '正功 kJ',
      '推进剂 kg',
      '重叠 s',
      '偏移 m',
      '末速 m/s',
    ],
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
    return (
      labels[p] +
      motion +
      '，' +
      fmt(r.onset_s, 3) +
      ' 秒起转' +
      (r.braking_delay_s > 0
        ? '，' +
          fmt(r.angular_entry_s, 3) +
          ' 秒角度与角速率达标，再等 ' +
          fmt(r.braking_delay_s, 3) +
          ' 秒末速达标'
        : '') +
      (r.prior_trial_s ? '，取材于 ' + fmt(r.prior_trial_s, 3) + ' 秒的摆肢试飞' : '')
    )
  }
  $('why').textContent =
    pair.map(info).join('。') +
    '。起转取首个角速率达到 0.5°/s 的时刻。重叠指摆肢同时喷射。偏移和末速是相对惯性轨迹的附加量。'
  $('note').textContent = ['held', 'practice', 'novel'].includes(group)
    ? '自定义转轴包含在线试算时间。打开试飞场后按 Y 复测，Shift + Y 测快速转姿。'
    : view === 'weights'
      ? '试飞沿用当前权重和标准容差。按 Y 测综合，Shift + Y 只按速度选择。'
      : 'X 向前、Y 向左、Z 向上。打开试飞场后按 Y 复测，Shift + Y 测快速转姿。'
  $('simulate').textContent = view === 'weights' ? '按此权重试飞 ↗' : '试飞此转轴 ↗'
  $('simulate').href =
    'orbit.html#vehicle=' +
    craft +
    '&axis=' +
    axes[index].map((x) => encodeURIComponent(x)).join(',') +
    (data.turns[group].window === 60 ? '&angle=' + data.turns[group].angle + '&window=60' : '') +
    '&weights=' +
    (view === 'weights' ? bias : defaults).join(',') +
    '&limits=0.5,0.05'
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
        ' 方向未找到容差内的加速方案，表中保留接近目标的可行推力仿真结果。'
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
$('sample').onchange = () => setView('turn')
for (const name of ['compare', 'metric', 'cone']) $(name).onchange = refresh
for (const b of document.querySelectorAll('[data-view]')) b.onclick = () => setView(b.dataset.view)
$('axis').onchange = () => {
  index = Number($('axis').value)
  inspect()
}
$('nextJoint').onclick = () => {
  const cells = [...$('matrix').querySelectorAll('.cell')]
  const start = cells.findIndex((b) => b.getAttribute('aria-pressed') === 'true')
  for (let offset = 1; offset <= cells.length; offset++) {
    const b = cells[(start + offset) % cells.length]
    if (b.classList.contains('overlap')) {
      b.click()
      return
    }
  }
}
$('save').onclick = download
$('digest').textContent = '离线试飞场 SHA-256  ' + data.signature.slice(0, 16)
function route() {
  const args = new URLSearchParams(location.hash.slice(1))
  const select = (id, value) => {
    if ([...$(id).options].some((o) => o.value === value)) $(id).value = value
  }
  const vehicle = args.get('vehicle')
  if (data.fleet.includes(vehicle)) craft = vehicle
  $('craft').value = $('moveCraft').value = craft
  const which = args.get('view')
  select('sample', args.get('group'))
  const sample = data.turns[which === 'weights' ? 'grid' : $('sample').value]
  const n = Number(args.get('axis'))
  if (args.has('axis') && Number.isInteger(n) && n >= 0 && n < sample.axes.length) index = n
  const preset = (args.get('weights') || '').split(',').map(Number)
  if (
    preset.length === 4 &&
    preset.some((x) => x > 0) &&
    preset.every((x) => Number.isInteger(x) && x >= 0 && x <= 100)
  )
    bias = preset
  else bias = defaults.slice()
  setView(['weights', 'move'].includes(which) ? which : 'turn')
  select('compare', args.get('compare'))
  select('metric', args.get('metric'))
  refresh()
  if (args.get('solver') === '1' && which !== 'move') {
    const section = $('solverBreakdown')
    section.open = true
    section.scrollIntoView({ block: 'start' })
  }
}
window.addEventListener('hashchange', route)
route()
