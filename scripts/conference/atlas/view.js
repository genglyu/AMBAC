'use strict'
;(() => {
  const $ = (name) => document.getElementById(name)
  const original = JSON.parse($('records').textContent)
  const revised = JSON.parse($('selection').textContent)
  const downloads = JSON.parse($('downloads').textContent)
  const convert = { limbs: 'limbs', both: 'hybrid', jets: 'jets' }
  const active = { ...revised, vehicles: {} }
  for (const [k, items] of Object.entries(revised.vehicles)) {
    active.vehicles[k] = items.map(({ axis, choices, gain_ticks, code }) => {
      const row = { axis, code, gain_ticks, winner: convert[choices.allow.mode] }
      for (const [tag, column] of Object.entries(convert)) row[column] = { quick: choices[tag] }
      if (!row.winner || choices.allow.source !== row[row.winner].quick.source)
        throw Error('Missing controller for ' + code)
      return row
    })
  }
  let db = active,
    pool = 'selection'
  const images = JSON.parse($('portraits').textContent)
  const names = { rx78: '高达', zaku: '扎古', ball: '铁球', zeong: '吉翁号', oggo: '食人魔机动舱' }
  const code = { rx78: 'RX-78-2', zaku: 'MS-06', ball: 'RB-79', zeong: 'MSN-02', oggo: 'MP-02A' }
  const labels = { limbs: '纯肢体', jets: '仅喷口', hybrid: '协同', best: '逐项择快', tie: '并列' }
  const order = Object.keys(names)
  const modes = ['limbs', 'hybrid', 'jets']
  const half = [21, 15, 13, 24, 18, 22, 20, 16, 14, 25, 23, 19, 8]
  const axes = half.concat(half.map((i) => 25 - i))
  const rows = {}
  function seconds(n) {
    if (!Number.isSafeInteger(n) || n < 1 || db.hz !== 25)
      throw Error('Expected a positive 25 Hz command length')
    return (n / db.hz).toFixed(2)
  }
  const time = (n) => (n === Infinity ? '无通过解' : seconds(n) + ' s')
  const signs = (i) => '(' + db.axes[i].map((x) => ['−1', ' 0', '+1'][x + 1]).join(', ') + ')'
  const signLabel = (i) => String(i).padStart(2, '0') + '   ' + signs(i)
  const shown = (v) => (v > 0 && v < 0.001 ? '<0.001' : Number(v.toFixed(3)).toString())
  const amount = (v) =>
    v < 1e-10
      ? '0'
      : v < 0.01
        ? '<0.01'
        : v.toLocaleString('en-US', {
            maximumFractionDigits: 2,
            minimumFractionDigits: v >= 1000 ? 0 : 2,
          })
  let axis = 8,
    selected = 'ball',
    mode = 'best',
    clock = 'quick',
    limit = 100

  function best(r, pick = mode) {
    const options = pick === 'best' ? (r.winner ? [r.winner] : modes) : [pick]
    const t = Math.min(...options.map((m) => r[m].quick?.ticks ?? Infinity))
    const wins = options.filter((m) => r[m].quick?.ticks === t)
    return { t, wins, cls: wins.length > 1 ? 'tie' : wins[0] }
  }
  function explainCell(k, i, b) {
    const state = !b.wins.length ? '未找到解' : time(b.t) + (b.t <= limit ? '，按时' : '，超时')
    return [names[k], signs(i), b.wins.map((m) => labels[m]).join('与'), state].filter(Boolean).join('　')
  }
  function create() {
    db.axes.forEach((a, i) => $('axis').add(new Option(signLabel(i), String(i))))
    for (const k of order) {
      const row = document.createElement('div')
      row.className = 'machine'
      row.innerHTML =
        '<button type="button" class="rig"><img alt=""><span><strong></strong><small></small></span></button><div class="cells" role="group"></div><div class="count"></div>'
      rows[k] = row
      row.querySelector('img').src = images[k]
      row.querySelector('strong').textContent = names[k]
      row.querySelector('.rig').onclick = () => choose(k, axis)
      const cells = row.querySelector('.cells')
      cells.setAttribute('aria-label', names[k] + '的方向')
      for (const i of axes) {
        const e = document.createElement('button')
        e.type = 'button'
        e.append(document.createElement('i'))
        e.onclick = () => choose(k, i)
        e.onkeydown = (event) => {
          const d = { ArrowLeft: -1, ArrowRight: 1, ArrowUp: -13, ArrowDown: 13 }[event.key]
          if (!d) return
          event.preventDefault()
          const j = (axes.indexOf(i) + d + 26) % 26
          choose(k, axes[j])
          cells.children[j].focus()
        }
        cells.append(e)
      }
      $('fleet').append(row)
    }
    $('presets').onclick = (e) => {
      if (e.target.dataset.tick) {
        $('due').value = e.target.dataset.tick
        updateLimit()
      }
    }
    $('modes').onclick = (e) => {
      if (e.target.dataset.mode) {
        mode = e.target.dataset.mode
        render()
      }
    }
    $('cohorts').onclick = (e) => {
      if (!e.target.dataset.pool) return
      pool = e.target.dataset.pool
      db = pool === 'selection' ? active : original
      clock = 'quick'
      render()
    }
    $('clock-mode').onclick = (e) => {
      if (e.target.dataset.view) {
        clock = e.target.dataset.view
        render()
      }
    }
    $('due').addEventListener('input', updateLimit)
    $('axis').onchange = () => choose(selected, Number($('axis').value))
    $('opposite').onclick = () => choose(selected, 25 - axis)
    $('download').onclick = download
    $('explain').onclick = () => $('notes').showModal()
    $('due').value = String(limit)
  }
  function updateLimit() {
    limit = $('due').valueAsNumber
    render()
  }
  function choose(k, i) {
    selected = k
    axis = i
    render()
  }
  function buttons(id, field, value) {
    for (const b of $(id).children)
      b.setAttribute('aria-pressed', String(b.dataset[field] === String(value)))
  }
  function vector(i) {
    const project = ([x, y, z]) => [0.65 * x - 0.76 * y, 0.29 * x + 0.25 * y - 0.92 * z]
    const unit = db.axes[i].map((n) => n / Math.hypot(...db.axes[i]))
    const svg = $('vector').querySelector('svg')
    svg.replaceChildren()
    function shape(name, attrs) {
      const s = document.createElementNS('http://www.w3.org/2000/svg', name)
      for (const [k, v] of Object.entries(attrs)) s.setAttribute(k, v)
      svg.appendChild(s)
      return s
    }
    shape('circle', { cx: 0, cy: 0, r: 41, fill: 'none', stroke: '#375268', 'stroke-dasharray': '2 4' })
    for (let j = 0; j < 3; j++) {
      const [x, y] = project([+(j === 0), +(j === 1), +(j === 2)])
      shape('line', {
        x1: -x * 25,
        y1: -y * 25,
        x2: x * 36,
        y2: y * 36,
        stroke: '#7390a5',
        'stroke-width': 1.4,
      })
      shape('text', {
        x: x * 51,
        y: y * 51 + 4,
        'font-size': 14,
        'text-anchor': 'middle',
        fill: '#c2d1df',
      }).textContent = 'xyz'[j]
    }
    const [a, b] = project(unit)
    const t = (Math.atan2(b, a) * 180) / Math.PI
    const r = 43 * Math.hypot(a, b)
    shape('path', {
      d: 'M0 0 H' + r + ' m-8 -4 l8 4 -8 4',
      stroke: '#59ead6',
      transform: 'rotate(' + t + ')',
      fill: 'none',
      'stroke-width': 3,
    })
    shape('circle', { cx: 0, cy: 0, r: 3, fill: '#59ead6' })
    $('vector').querySelector('span').textContent = db.axes[i].map((n) => ['−', '0', '+'][n + 1]).join(' ')
  }
  function render() {
    const joint = db === active
    labels.hybrid = joint ? '同时使用' : '固定增益'
    labels.best = joint ? '允许联合' : '逐项择快'
    for (const b of $('modes').children) b.textContent = labels[b.dataset.mode]
    $('active-name').textContent = labels.hybrid
    $('scenario').textContent = joint
      ? '允许联合时保留单用方案。同拍先省推进剂，再比较关节正功。'
      : '原协同方案预设摆幅和机身曲线。右表可比较同在 18 秒关断的代价。'
    $('alltime').dataset.tick = joint ? '108' : '145'
    $('alltime').textContent = joint ? '4.32 s' : '5.8 s'
    $('ties').hidden = joint
    $('clock-mode').hidden = joint
    $('pick').hidden = !joint
    $('evidence').hidden = !joint
    buttons('cohorts', 'pool', pool)
    buttons('presets', 'tick', limit)
    buttons('modes', 'mode', mode)
    buttons('clock-mode', 'view', clock)
    $('seconds').textContent = time(limit)
    $('due').setAttribute('aria-valuetext', time(limit))
    let total = 0,
      absent = 0,
      next = Infinity,
      latest = 0
    for (const k of order) {
      const row = rows[k]
      const tasks = db.vehicles[k]
      const active = k === selected
      row.classList.toggle('active', active)
      row.querySelector('.rig').setAttribute('aria-pressed', String(active))
      const sample = best(tasks[axis])
      row.querySelector('.rig small').textContent = time(sample.t)
      const cells = row.querySelector('.cells')
      let n = 0
      axes.forEach((i, j) => {
        const b = best(tasks[i])
        const e = cells.children[j]
        const available = Number.isFinite(b.t)
        if (b.t <= limit) n++
        else if (available) next = Math.min(next, b.t)
        else absent++
        if (available) latest = Math.max(latest, b.t)
        e.firstChild.className = !available ? 'none' : b.t > limit ? 'late' : b.cls
        e.title = explainCell(k, i, b)
        e.setAttribute('aria-label', e.title)
        e.setAttribute('aria-pressed', String(active && axis === i))
        e.tabIndex = axis === i ? 0 : -1
        e.classList.toggle('linked', axis === i)
      })
      row.querySelector('.count').innerHTML = n + '<small> /26</small>'
      total += n
    }
    $('total').textContent = total
    const summary = []
    if (absent) summary.push(absent + ' 项没有通过验证的候选')
    if (130 - total - absent) summary.push(130 - total - absent + ' 项超时')
    if (Number.isFinite(next)) summary.push('下一项需 ' + time(next))
    else if (!absent) summary.push('本批候选全部按时需要 ' + time(latest))
    else summary.push('已覆盖全部可用候选')
    $('overview').textContent = summary.join('，') + '。菱形标出同一旋转轴。'
    $('vehicle').textContent = names[selected]
    $('code').textContent = code[selected]
    if ($('portrait').dataset.rig !== selected) {
      $('portrait').src = images[selected]
      $('portrait').dataset.rig = selected
      $('portrait').alt = names[selected] + '主任务的姿态示意'
    }
    $('axis').value = String(axis)
    vector(axis)
    const item = db.vehicles[selected][axis]
    if (joint) {
      $('pick').textContent = '选择' + (item.winner === 'hybrid' ? '肢体与喷口' : labels[item.winner])
      $('trial').textContent = item.gain_ticks ? '比单用快 ' + time(item.gain_ticks) : '与单用最快持平'
    } else $('trial').textContent = '协同增益 ' + db.gains[selected].toFixed(2)
    const target = best(item)
    const ok = target.t <= limit
    $('lead').textContent = target.wins.length
      ? target.wins.map((m) => labels[m]).join('、') + (ok ? ' · 按时' : ' · 超时')
      : labels[mode]
    $('quicktime').textContent = time(target.t)
    $('quicktime').style.color = ok ? 'var(--sea)' : 'var(--gold)'
    $('trials').replaceChildren()
    $('sensors').replaceChildren()
    for (const m of modes) {
      const act = item[m][clock]
      const tr = document.createElement('tr')
      const label = document.createElement('th')
      label.scope = 'row'
      const mark = document.createElement('i')
      mark.className = m
      label.append(mark, labels[m])
      tr.append(label)
      if (!act) {
        const v = tr.insertCell()
        v.colSpan = 4
        v.className = 'unavailable'
        v.textContent = joint
          ? '无合格的同时使用记录'
          : m === 'limbs'
            ? '原动作超过 18 s'
            : item[m].reason.includes('Collision')
              ? '碰撞检查未通过'
              : '推力分配未通过'
      } else {
        const numbers = [
          seconds(act.ticks),
          shown(act.kg),
          amount(act.work_kJ),
          act.load < 0.0005 ? '<0.05' : (100 * act.load).toFixed(1),
        ]
        numbers.forEach((n, i) => {
          const td = tr.insertCell()
          td.textContent = n
          if (i === 0 && clock === 'quick' && target.wins.includes(m) && ok) td.className = 'win'
        })
        if (joint) {
          const block = document.createElement('p')
          const caption = document.createElement('strong')
          caption.textContent = labels[m] + '　' + seconds(act.ticks) + ' s · ' + act.ticks + ' 拍'
          block.append(caption)
          const residual = (x) => (x === 0 ? '0' : x < 1e-6 ? x.toExponential(2) : x.toPrecision(3))
          const values = [
            '关节正功率峰值 ' + amount(act.peak_kW) + ' kW　标量冲量 ' + amount(act.impulse_Ns) + ' N·s',
            '角差 ' + residual(act.error_deg) + '°　角速率 ' + residual(act.spin_deg_s) + '°/s',
            '最小行程余量 ' + (100 * act.margin).toFixed(2) + '%　' + act.source,
          ]
          for (const text of values) block.append(document.createElement('br'), text)
          $('sensors').append(block)
        }
      }
      $('trials').append(tr)
    }
    const diff = target.t - limit
    const msg = !target.wins.length
      ? '这个方向缺少合格的' + labels[mode] + '动作。'
      : diff === 0
        ? '刚好用满时限。'
        : diff < 0
          ? '比时限早 ' + time(-diff) + ' 关断。'
          : '超出时限 ' + time(diff) + '。'
    const jetref = '耗剂按比冲 2,000 s 折算。'
    $('note').textContent = (clock === 'fixed' ? '同在 18 s 关断，图中按时数维持原时限。' : msg) + jetref
  }
  function download() {
    const data = atob(downloads[pool])
    const blob = new Blob([Uint8Array.from(data, (c) => c.charCodeAt(0))], {
      type: 'text/csv;charset=utf-8;',
    })
    const url = URL.createObjectURL(blob)
    const a = document.createElement('a')
    a.href = url
    a.download = 'AMBAC-' + pool + '.csv'
    a.click()
    setTimeout(() => URL.revokeObjectURL(url), 1000)
  }
  create()
  render()
})()
