// Optional experiment within the flight range. Its camera and trial are isolated
// from the paused flight. Truth is shown only by the renderer and end-of-trial audit.
import * as T from 'three'
import { missingArm } from '../twin/ms/absence.js'
import { dt, rad, clamp } from './mechanics.js'
import { Pilot } from './pilot.js'
import { describe, choices, generator, surveyTicks, pulseTicks, impactRadius } from './survey.js'
import { names, trials, studyTicks } from './response.js'
import { Probe } from './probe.js'

const $ = (id) => document.getElementById(id)
const text = (id, s) => {
  if ($(id).textContent !== s) $(id).textContent = s
}
const axisLabels = ['左臂', '右臂', '双臂外摆', '交叉复核']
const weight = (m) => Math.round(m).toLocaleString('zh-CN') + ' kg'
const mass = (x) =>
  Math.abs(x) < 0.005
    ? x === 0
      ? '0 kg'
      : '< 0.005 kg'
    : (x > 0 ? '+' : '') + x.toFixed(2) + ' kg'
const secs = (t) => (t == null ? '—' : t.toFixed(2))
const onPhone = () => matchMedia('(max-width:740px) and (orientation:portrait)').matches
const newSeed = () => {
  $('randomSeed').value = Math.floor(Math.random() * 4294967296)
}
const box = (name) => {
  const item = document.createElement('span')
  item.textContent = name
  return item
}
function reportMessage(c, branch) {
  if (c.estimate?.reason) return '读数与可解释的模型不符，保留未知。没有转姿指令。'
  if (!c.selection) return '辨识后的锁定与协同候选都未通过时限检查。没有推荐动作。'
  if (!branch) return ''
  const m = branch.outcome().measured
  if (!m) return '该组的三种节奏均未通过推演。没有转姿指令。'
  const rating = m.on_time ? '按时达标' : m.within ? '达标但超时' : '未保持达标'
  return (
    names[branch.key] +
    ' · ' +
    rating +
    '。' +
    (m.ramp ? m.ramp + ' 秒平滑过渡' : '直接跟随') +
    '，预测损失 ' +
    (branch.key === 'nominal' && c.recheck?.check
      ? (c.recheck.check.cost?.score.toFixed(3) ?? '未达标')
      : branch.plan.selected.cost.score.toFixed(3)) +
    '，关节峰值功率 ' +
    (m.peak_W / 1000).toFixed(1) +
    ' kW。角差 ' +
    m.angle.toFixed(3) +
    '°，转速 ' +
    m.spin.toFixed(3) +
    '°/s。关节不要求复位。'
  )
}
const V = (...x) => new T.Vector3(...x)

export function monitor(view, redraw) {
  const page = $('monitor'),
    sheet = $('benchSheet'),
    canvas = $('scene')
  let src,
    scan = null,
    branch = null,
    stationary = null,
    drag = null
  let zoom,
    camZoom = 1,
    yaw = -2.63,
    pitch = 0.1,
    scale = 2,
    paused = false
  let prev = 0,
    credit = 0,
    needs = true
  const cargo = new T.Group()
  const sphere = new T.SphereGeometry(impactRadius, 36, 22)
  const orange = new T.MeshStandardMaterial({ color: 0xffaa41, metalness: 0.42, roughness: 0.33 })
  const band = new T.MeshStandardMaterial({ color: 0x10283a, metalness: 0.28, roughness: 0.6 })
  const hoop = new T.TorusGeometry(impactRadius, 0.038, 10, 44)
  const keys = []
  $('direction').append(new Option('新方向 · 按种子生成', 'novel'))
  for (const x of [-1, 0, 1])
    for (const y of [-1, 0, 1])
      for (const z of [-1, 0, 1]) {
        if (x === 0 && y === 0 && z === 0) continue
        const id = [x, y, z].join(',')
        const label =
          { '1,0,0': '滚转', '0,1,0': '俯仰', '0,0,1': '偏航', '-1,1,1': '复合' }[id] || '轴'
        $('direction').append(new Option(label + '  ( ' + id.replaceAll(',', ', ') + ' )', id))
      }
  $('direction').value = '-1,1,1'
  $('angle').oninput = () => text('arc', $('angle').value + '°')
  const seeds = JSON.parse($('pairedSeeds').textContent)
  function updatePair() {
    const index = $('direction').selectedIndex - 1
    const valid = index >= 0
    $('paired').disabled = !valid
    const match =
      valid &&
      src &&
      $('change').value === 'light' &&
      +$('angle').value === 30 &&
      +$('allowance').value === 18 &&
      +$('randomSeed').value === seeds[src.name][index]
    text(
      'pairedContext',
      valid
        ? '方向 ' + String(index).padStart(2, '0') + (match ? '  ·  已载入' : '')
        : '请选择一个固定轴',
    )
    $('pairedContext').classList.toggle('matched', Boolean(match))
  }
  function pairing(index) {
    if (!Number.isInteger(index) || index < 0 || index >= 26) return
    $('direction').selectedIndex = index + 1
    $('randomSeed').value = seeds[src.name][index]
    $('angle').value = '30'
    text('arc', '30°')
    $('allowance').value = '18'
    $('change').value = 'light'
    updatePair()
  }
  $('paired').onclick = () => pairing($('direction').selectedIndex - 1)
  $('nextSeed').onclick = () => {
    newSeed()
    updatePair()
  }
  $('experiment').addEventListener('input', updatePair)
  $('benchPause').onclick = () => {
    paused = !paused
    text('benchPause', paused ? '继续' : '暂停')
    prev = 0
  }
  $('benchSpeed').onclick = () => {
    scale = scale === 4 ? 1 : scale * 2
    text('benchSpeed', scale + '×')
  }
  function install(model) {
    missingArm(view.skin.group, src.visual, model.removed || null)
    cargo.clear()
    view.skin.group.parent.add(cargo)
    for (const load of model.loads || []) {
      const unit = new T.Mesh(sphere, orange)
      const ring = new T.Mesh(hoop, band)
      const other = ring.clone()
      other.rotation.x = Math.PI / 2
      unit.add(ring, other)
      unit.castShadow = true
      unit.receiveShadow = true
      unit.userData = load
      cargo.add(unit)
    }
    stationary = new Pilot(model, false, { armed: false })
  }
  function reset() {
    scan = branch = null
    $('experiment').hidden = false
    $('findings').hidden = true
    $('benchPause').hidden = true
    install(src)
    sheet.scrollTop = 0
    needs = true
    $('probe').focus({ preventScroll: true })
  }
  function exit() {
    if (page.hidden) return
    page.hidden = true
    drag = scan = branch = null
    document.body.classList.remove('testing')
    missingArm(view.skin.group, src.visual)
    cargo.removeFromParent()
    view.zoom = zoom
    view.camera.clearViewOffset()
    redraw()
    $('bench').focus({ preventScroll: true })
  }
  function open(model, direction = null) {
    if (!page.hidden) return
    src = model
    zoom = view.zoom
    yaw = src.name === 'ball' ? -2.95 : -2.63
    pitch = 0.1
    camZoom = 1
    text('benchShip', src.visual.model + '  ' + src.label)
    $('change').replaceChildren(new Option('随机变化', 'random'))
    for (const k of [...choices({ moving: false }), 'twin']) {
      $('change').append(new Option(describe(k) + (k === 'twin' ? ' · 范围外' : ''), k))
    }
    newSeed()
    pairing(direction)
    updatePair()
    page.hidden = false
    document.body.classList.add('testing')
    reset()
  }
  $('leaveBench').onclick = exit
  $('reconfigure').onclick = reset
  $('experiment').onsubmit = (e) => {
    e.preventDefault()
    const angle = Number($('angle').value)
    const seed = Number($('randomSeed').value),
      kind = $('change').value,
      deadline = Number($('allowance').value)
    let axis = $('direction').value.split(',').map(Number)
    if ($('direction').value === 'novel') {
      const draw = generator((seed ^ 0x32234ec2) >>> 0)
      draw()
      draw()
      const z = 2 * draw() - 1,
        r = Math.sqrt(1 - z * z),
        az = draw() * 2 * Math.PI
      axis = [r * Math.cos(az), r * Math.sin(az), z]
    }
    scan = new Probe(src, { axis, angle, deadline, seed, kind })
    paused = false
    prev = credit = 0
    $('experiment').hidden = true
    $('findings').hidden = false
    $('benchPause').hidden = false
    $('saveBench').disabled = true
    $('paths').replaceChildren()
    sheet.querySelector('details').open = false
    sheet.scrollTop = 0
    text('benchPause', '暂停')
    text(
      'commandLine',
      angle +
        '°  /  时限 ' +
        deadline +
        ' s  /  轴 (' +
        axis.map((v) => (Number.isInteger(v) ? v : v.toFixed(2))).join(', ') +
        ')',
    )
    $('benchResults').hidden = true
    text('interpretation', '先用三组响应拟合，最后一组只用来复核。')
    branch = null
    keys.length = 0
    install(scan.plant)
    needs = true
    readings([
      ['机型', src.label],
      ['标称质量', weight(src.mass)],
    ])
  }
  function readings(rows) {
    $('readings').replaceChildren(
      ...rows.map(([label, value, bad]) => {
        const row = document.createElement('p')
        const valueNode = document.createElement('b')
        valueNode.textContent = value
        if (bad) row.className = 'invalid'
        row.append(box(label), valueNode)
        return row
      }),
    )
  }
  $('saveBench').onclick = () => {
    if (!scan?.done) return
    const file = URL.createObjectURL(
      new Blob([JSON.stringify(scan.report())], { type: 'application/json' }),
    )
    const a = document.createElement('a')
    a.href = file
    a.download = 'AMBAC-survey-' + src.name + '-' + scan.request.seed + '.json'
    a.click()
    setTimeout(() => URL.revokeObjectURL(file), 2500)
  }
  function indicators(c) {
    const sample = c.sweep,
      result = c.estimate
    const inMotion = c.branches.length === trials.length
    text('elapsed', secs((inMotion ? c.tick : sample.n) * dt) + ' s')
    $('benchProgress').style.width =
      100 * (inMotion ? c.tick / studyTicks : sample.n / surveyTicks) + '%'
    if (!result) {
      const i = Math.min(3, Math.floor(sample.n / pulseTicks))
      text('activity', '试探 ' + (i + 1) + ' / 4  ·  ' + axisLabels[i])
      if (sample.n) {
        const a = sample.samples.at(-1)
        const current = new T.Quaternion().angleTo(sample.R) / rad
        readings([
          ['标称总质量', weight(src.mass)],
          ['加速度计读数', (1000 * Math.hypot(...a)).toFixed(3) + ' mm/s²'],
          ['当前微转角', current.toFixed(5) + '°'],
          ['试探喷口冲量', '0 N·s'],
        ])
      }
      return
    }
    if (!c.done && !inMotion) {
      text('activity', c.proposals === 9 ? '复核原方案' : '检验与推演  ·  ' + c.proposals + ' / 9')
      $('benchProgress').style.width = (100 * c.proposals) / 9 + '%'
      text(
        'interpretation',
        '为每组推演三个节奏。在按时停稳、漂移与功率合格的动作中，比较姿态偏离、关节正功、推进剂和用时。',
      )
    } else if (!c.done) {
      text('activity', '转姿中  ·  ' + (branch ? names[branch.key] : '未选中'))
      text('interpretation', '当前显示角差和累计冲量。选一行切换追踪。星号为执行前的推荐。')
    } else {
      text(
        'activity',
        result.reason ? '证据不足，保持静止' : c.selection ? '试飞结束' : '没有可推荐的动作',
      )
      text('interpretation', reportMessage(c, branch))
      $('benchPause').hidden = true
      $('saveBench').disabled = false
    }
    const z = result.choice
    const norm = z ? V(...z.com).distanceTo(V(...src.referenceCOM)) : 0
    const lines = [['辨识结果', z ? describe(z.kind) : '未知', !z]]
    if (z) lines.push(['估计总质量', weight(z.mass)], ['重心偏移估计', norm.toFixed(3) + ' m'])
    if (c.done) {
      lines.push(['模拟设定', describe(c.truth.kind) + ' · ' + weight(c.plant.mass)])
      if (z) lines.push(['总质量估计误差', mass(z.mass - c.plant.mass)])
    }
    if (c.recheck) {
      const info = c.recheck
      const action = info.ask
        ? c.selection === 'nominal'
          ? '复核后采用原方案'
          : !info.check.within || info.check.settled_s > c.request.deadline
            ? '原方案复核未通过'
            : '复核后保留辨识方案'
        : info.why === 'unchanged'
          ? '无变化，无需复核'
          : '无可用原方案'
      lines.push(['策略选择', action])
    }
    readings(lines)
    if (!inMotion) return
    $('benchResults').hidden = false
    $('benchResults').querySelector('.captions span:nth-child(2)').textContent = c.done
      ? '达标 / s'
      : '角差 / °'
    for (const [i, b] of c.branches.entries()) {
      if (!keys[i]) {
        const button = document.createElement('button')
        button.className = 'decisionRow'
        button.dataset.method = b.key
        const entry = [box((c.selection === b.key ? '★ ' : '') + names[b.key]), box('—'), box('—')]
        button.append(...entry)
        $('paths').append(button)
        button.disabled = !b.plan.selected
        button.onclick = () => {
          branch = b
          needs = true
        }
        keys.push({ entry, button })
      }
      const { entry, button } = keys[i]
      button.setAttribute('aria-pressed', String(branch === b))
      if (!b.plan.selected) {
        entry[1].textContent = '未执行'
        continue
      }
      const p = b.plant
      if (c.done) {
        const score = b.outcome().measured
        entry[1].textContent = score.within ? secs(score.settled_s) : '未达标'
        entry[1].classList.toggle('invalid', !score.on_time)
      } else entry[1].textContent = (p.turnError / rad).toFixed(2)
      entry[2].textContent = (p.attitudeNs / 1000).toFixed(2)
    }
  }
  function advance(now) {
    if (!scan || scan.done || paused || document.hidden) return false
    const elapsed = prev ? Math.min(0.15, (now - prev) / 1000) : 0
    prev = now
    credit += elapsed * scale
    if (scan.sweep.n >= surveyTicks && scan.branches.length < trials.length) {
      const until = performance.now() + 12
      do scan.advance()
      while (!scan.done && !scan.branches.length && performance.now() < until)
      credit = prev = 0
      if (scan.branches.length === trials.length) {
        branch =
          scan.branches.find((b) => b.key === scan.selection) ||
          scan.branches.find((b) => b.plan.selected)
      }
    } else {
      let steps = 0
      while (!scan.done && credit >= dt && steps++ < 72) {
        scan.advance()
        credit -= dt
        if (scan.sweep.n === surveyTicks && scan.branches.length === 0) break
      }
    }
    return true
  }
  function draw(now) {
    if (!advance(now) && !needs) return
    needs = false
    if (scan) indicators(scan)
    const p = branch?.plant || stationary
    if (scan && !branch) {
      const sweep = scan.sweep
      p.R.copy(sweep.R)
      p.q = sweep.q.slice()
      p.dq = sweep.dq.slice()
      p.chain.pose(p.q, p.dq)
      p.manifold.geometry(p.chain)
    }
    for (const mesh of cargo.children) {
      const { index, x } = mesh.userData
      const part = p.chain.parts[index]
      mesh.position.fromArray(x).applyQuaternion(part.R).add(part.p)
      mesh.quaternion.copy(part.R)
    }
    const width = innerWidth,
      height = innerHeight
    const portrait = onPhone()
    const side =
      width / height < 0.85 ? (width / height) * 0.137 : clamp((width / height) * 0.223, 0.14, 0.42)
    const d = 2 * Math.tan((view.camera.fov * rad) / 2)
    const x = width * 0.5 - (height * side) / d
    const y = height * (0.5 + (width / height < 0.85 ? 0.143 : 0.068) / d)
    view.camera.setViewOffset(
      width,
      height,
      x -
        (portrait ? width : sheet.getBoundingClientRect().left) *
          (src.name === 'ball' ? 0.555 : 0.5),
      y - height * (portrait ? 0.236 : 0.501),
      width,
      height,
    )
    view.zoom =
      camZoom * (portrait ? 1.31 : width < 930 ? 1.13 : 0.93) * (src.name === 'ball' ? 1.3 : 1)
    const q = new T.Quaternion()
      .setFromAxisAngle(V(0, 0, 1), yaw)
      .multiply(new T.Quaternion().setFromAxisAngle(V(0, 1, 0), pitch))
    view.draw({ pilot: p, src, camera: q, gate: 0 })
  }
  canvas.addEventListener('pointerdown', (e) => {
    if (page.hidden) return
    canvas.setPointerCapture(e.pointerId)
    drag = { x: e.clientX, y: e.clientY, id: e.pointerId }
  })
  canvas.addEventListener('pointermove', (e) => {
    if (page.hidden || drag?.id !== e.pointerId) return
    yaw -= (e.clientX - drag.x) * 0.008
    pitch = clamp(pitch + (e.clientY - drag.y) * 0.008, -1.26, 1.26)
    drag.x = e.clientX
    drag.y = e.clientY
    needs = true
  })
  for (const n of ['pointerup', 'lostpointercapture', 'pointercancel'])
    canvas.addEventListener(n, (e) => {
      if (e.pointerId === drag?.id) drag = null
    })
  canvas.addEventListener(
    'wheel',
    (e) => {
      if (page.hidden) return
      e.preventDefault()
      camZoom = clamp(camZoom * Math.exp(e.deltaY * 0.0011), 0.65, 2.2)
      needs = true
    },
    { passive: false },
  )
  window.addEventListener('resize', () => {
    needs = true
  })
  return {
    open,
    exit,
    draw,
    suspend() {
      drag = null
      prev = credit = 0
      if (scan && !scan.done) {
        paused = true
        text('benchPause', '继续')
      }
    },
    redraw() {
      needs = true
    },
    get active() {
      return !page.hidden
    },
  }
}
