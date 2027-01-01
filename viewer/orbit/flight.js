import { PMREMGenerator } from 'three'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { View } from './hangar.js'
import { Display } from './display.js'
import { longPress } from './equipment.js'
import { motionInput } from './motion.js'
import { monitor } from './monitor.js'
import { hud, refreshKeys, summary } from './hud.js'
import { defaultBias, normalizeBias, validBias, weightKeys } from './loss.js'
import { defaultPosition, defaultVelocity, positionLimits, velocityLimits } from './deviation.js'
import {
  Sortie,
  releaseSpeeds,
  defaultReleaseSpeed,
  turnAxes,
  validAxis,
  validArc,
  defaultAxis,
  tolerances,
  defaults,
  actions,
  normalize,
  keymap,
  label,
  assign,
  validKey,
} from './mission.js'
import { dt, clamp, rad } from './mechanics.js'
import { demonstrate, trainingTicks, cue } from './tutorial.js'

const $ = (id) => document.getElementById(id)
const display = new Display()
const root = document.body
const panel = $('console'),
  canvas = $('scene')
const stored = 'ambac.orbit.settings.1'
const data = JSON.parse($('models').textContent).vehicles
const launch = new URLSearchParams(location.hash.slice(1))
const preset = launch.get('vehicle')
const requestedVehicle = Object.hasOwn(data, preset) ? preset : null
// Links only carry trial inputs. No recorded answer is loaded.
const source = /^#probe=([a-z0-9]+)-([0-9]{1,2})$/.exec(location.hash)
const pair =
  source && Object.hasOwn(data, source[1]) && +source[2] < 26
    ? { key: source[1], direction: +source[2] }
    : null
let old = {}
try {
  old = JSON.parse(localStorage.getItem(stored)) || {}
} catch {}
const settings = {
  keys: keymap(old.keys),
  bias: validBias(old.bias) ? old.bias.slice() : defaultBias.slice(),
  positionLimit: positionLimits.includes(old.positionLimit) ? old.positionLimit : defaultPosition,
  velocityLimit: velocityLimits.includes(old.velocityLimit) ? old.velocityLimit : defaultVelocity,
  tolerance: tolerances.includes(old.tolerance) ? old.tolerance : 0.2,
  burst: old.burst !== false,
  releaseSpeed: releaseSpeeds.includes(old.releaseSpeed) ? old.releaseSpeed : defaultReleaseSpeed,
  motionMode: old.motionMode === 'tilt' ? 'tilt' : 'follow',
  motionGain: clamp(Number(old.motionGain) || 1, 0.5, 3),
  scale: [0.5, 1, 2, 3].includes(old.scale) ? old.scale : 1,
  sense: clamp(Number(old.sense) || 1, 0.25, 2.75),
  invert: old.invert === true,
  zoom: clamp(Number(old.zoom) || 1, 0.45, 2.4),
  detail: old.detail !== false,
}
// A comparison link is a temporary trial, with independent user defaults.
const preview = new Set(requestedVehicle ? ['vehicle'] : [])
function previewSetting(key, value) {
  preview.add(key)
  settings[key] = value
}
const numbers = (name) =>
  launch
    .get(name)
    ?.split(',')
    .map((s) => (s.trim() ? Number(s) : NaN))
const linkWeights = numbers('weights')
if (['0', '1'].includes(launch.get('burst'))) previewSetting('burst', launch.get('burst') === '1')
if (validBias(linkWeights)) previewSetting('bias', linkWeights)
const limits = numbers('limits')
if (
  limits?.length === 2 &&
  positionLimits.includes(limits[0]) &&
  velocityLimits.includes(limits[1])
) {
  previewSetting('positionLimit', limits[0])
  previewSetting('velocityLimit', limits[1])
}
function describePreview() {
  const temporary = ['bias', 'positionLimit', 'velocityLimit', 'burst'].some((key) =>
    preview.has(key),
  )
  $('presetHint').hidden = !temporary
  return temporary
}
let vehicle = Object.hasOwn(data, old.vehicle) ? old.vehicle : 'rx78'
let restoring = false
let bindAction = null,
  lab,
  view,
  s,
  loading = true,
  running = false,
  guiding = false,
  pointer = false,
  passiveMouse = false
let timer,
  dirty = true,
  previousTime = 0,
  remainder = 0,
  dropMouse = false,
  drag = null,
  pending = null,
  ready = false
const held = new Map()
const touch = new Map()
let shieldTime = 0
function checkCharge() {
  if (s?.charging?.wall && performance.now() - shieldTime >= 1000 * longPress) s.charge()
}

function fail(e) {
  console.error(e)
  root.classList.add('loading')
  $('loadText').textContent =
    '试飞场未能启动。请检查模型文件并使用支持 WebGL 2 的浏览器。' + (e?.message || e)
}
function save() {
  try {
    const next = { ...settings, vehicle }
    if (preview.size) {
      const saved = JSON.parse(localStorage.getItem(stored)) || {}
      for (const k of preview) next[k] = saved[k]
    }
    localStorage.setItem(stored, JSON.stringify(next))
    return true
  } catch {
    return false
  }
}
function notify(text) {
  clearTimeout(timer)
  $('notice').textContent = text
  $('notice').classList.add('show')
  timer = setTimeout(() => $('notice').classList.remove('show'), 2300)
}
function clear() {
  motion.reset()
  guiding = false
  $('takeoff').hidden = true
  s?.clearKeys()
  held.clear()
  touch.clear()
  drag = null
}
function stop() {
  clear()
  running = false
  motion.read(false)
  previousTime = 0
  remainder = 0
  display.pilot = null
  passiveMouse = false
  root.classList.remove('play')
  if (document.pointerLockElement) document.exitPointerLock()
  $('resumeLabel').textContent = s?.frames
    ? '已暂停 · ' + s.seconds.toFixed(1) + ' 秒'
    : describePreview()
      ? '已载入试飞参数 · 点击转姿测试或按 ' + label(settings.keys.trial)
      : '穿过五个航环，观察机体跟随视线转向'
  $('startName').textContent = s?.frames ? '继续飞行' : '进入飞行'
  dirty = true
}
function fallback() {
  if (!running || pointer) return
  passiveMouse = true
  notify('浏览器未锁定指针，可在场景内移动鼠标转动视线')
}
function play(lock = true) {
  if (restoring || loading || running) return
  if (panel.open) panel.close()
  bindAction = null
  root.classList.remove('busy')
  if (s.testDone) s.reset()
  running = true
  previousTime = 0
  root.classList.add('play')
  dirty = true
  if (lock) lockMouse()
}
function lockMouse() {
  if (!matchMedia('(pointer: coarse)').matches) {
    try {
      if (!canvas.requestPointerLock) return fallback()
      const p = canvas.requestPointerLock()
      if (p) p.catch(fallback)
    } catch {
      fallback()
    }
  }
}
function setPane(id) {
  bindAction = null
  const panes = ['controls', 'bindings', 'telemetry']
  for (const k of panes) $(k).hidden = k !== id
  for (const btn of document.querySelectorAll('[data-pane]'))
    btn.classList.toggle('active', btn.dataset.pane === id)
  if (id === 'telemetry') summary(s)
  $('saved').textContent = ''
  redrawBindings()
  panel.querySelector('.body').scrollTop = 0
}
function openPanel(id) {
  if (loading) return
  stop()
  root.classList.add('busy')
  setPane(id)
  if (!panel.open) panel.showModal()
  panel.querySelector('[data-pane="' + id + '"]').focus({ preventScroll: true })
}
function redrawBindings() {
  for (const button of $('keyList').children) {
    const k = button.dataset.action
    button.classList.toggle('capture', k === bindAction)
    button.lastElementChild.textContent = k === bindAction ? '请按键' : label(settings.keys[k])
  }
  refreshKeys(settings.keys)
}
function remap(code) {
  if (!bindAction) return
  if (code === 'Escape') {
    bindAction = null
    $('saved').textContent = '已取消'
  } else if (validKey(code)) {
    const result = assign(settings.keys, bindAction, code)
    settings.keys = result.bindings
    bindAction = null
    const persisted = save()
    $('saved').textContent =
      (result.other ? '已与「' + actions[result.other][0] + '」交换' : '已更新') +
      (persisted ? ' · 已保存' : ' · 仅当前页面')
  } else $('saved').textContent = '这个键不可用，请另选'
  redrawBindings()
}
for (const [key, [name]] of Object.entries(actions)) {
  const btn = document.createElement('button')
  btn.dataset.action = key
  btn.append(document.createTextNode(name), document.createElement('kbd'))
  btn.onclick = () => {
    bindAction = key
    $('saved').textContent = '按 Esc 取消'
    redrawBindings()
  }
  $('keyList').append(btn)
}
function compactName(src) {
  return src.visual.model + '  ' + src.label
}
for (const v of Object.values(data)) {
  for (const id of ['vehicle', 'roster']) $(id).append(new Option(compactName(v), v.name))
}
async function load(key, remember = true) {
  if (!data[key]) return
  stop()
  clearTimeout(timer)
  $('notice').classList.remove('show')
  loading = true
  root.classList.add('loading')
  const job = (pending = {})
  try {
    await view.load(data[key])
    if (pending !== job) return
    vehicle = key
    s = new Sortie(
      data[key],
      s?.pure ?? launch.get('mode') === 'pure',
      settings.tolerance,
      settings.positionLimit,
      settings.velocityLimit,
      settings.bias,
      settings.burst,
      settings.releaseSpeed,
    )
    loading = false
    root.classList.remove('loading')
    $('vehicle').value = $('roster').value = key
    if (panel.open) setPane('controls')
    stop()
    if (remember) {
      preview.delete('vehicle')
      save()
    }
    dirty = true
  } catch (e) {
    if (pending === job) fail(e)
  }
}

function trial(fast = false) {
  if (loading) return
  const axis = requestedAxis()
  if (!validAxis(axis)) {
    if (!panel.open) openPanel('telemetry')
    trialLabel()
    $('trialX').focus()
    return
  }
  const boost = [...held].filter(([, k]) => k === 'boost')
  clear()
  for (const [token, k] of boost) held.set(token, k)
  s.reset(
    true,
    fast || boost.length > 0,
    axis,
    Number($('trialArc').value),
    Number($('trialWindow').value),
  )
  notify(
    s.degrees +
      (s.testBoost ? '° 速度优先 · 只按完成时间选解' : '° 综合测试 · 移动鼠标或输入推力可接管'),
  )
  // Leave normal pointer travel to the menu, so test runs are not
  // accidentally interrupted by a mouse recenter event.
  if (!running) play(false)
  passiveMouse = !pointer
}
function demonstration() {
  if (loading || running) return
  clear()
  s.selected = 0
  s.reset()
  play(false)
  guiding = true
  $('takeoff').hidden = false
  clearTimeout(timer)
  $('notice').classList.remove('show')
  tutorial()
}
function tutorial() {
  const key = (action) => label(settings.keys[action])
  const prompt = cue(s, key)
  if ($('tutorial').textContent !== prompt) $('tutorial').textContent = prompt
  $('takeoff').style.setProperty('--time', s.frames / trainingTicks(s))
}
function takeOver(lock = true) {
  if (!guiding) return
  // Only the scripted buttons are released. Keep momentum and any active
  // attitude or position setpoint for a continuous hand-off.
  guiding = false
  $('takeoff').hidden = true
  s.clearKeys()
  if (lock) lockMouse()
  notify('已接管飞行')
}
function restart() {
  clear()
  s.reset()
  dirty = true
  notify('已回到起点')
}
function down(k) {
  if (k === 'pause') {
    if (running) stop()
    else play()
    return
  }
  if (k === 'setup') {
    openPanel('bindings')
    return
  }
  if (k === 'trial') {
    trial()
    return
  }
  if (k === 'restart') {
    restart()
    return
  }
  takeOver()
  if (k === 'pure') {
    s.press(k)
    s.release(k)
    dirty = true
    return
  }
  if (k === 'switch') {
    s.press(k)
    dirty = true
    notify(
      s.selected
        ? s.pure
          ? '对照组 · 不主动摆肢，喷口关闭'
          : '对照组 · 仅喷口转姿'
        : '已跟踪 AMBAC 组',
    )
    return
  }
  if (!running) play()
  if (k === 'shield') shieldTime = performance.now()
  s.press(k, k === 'shield')
}
function press(code, token) {
  const k = Object.keys(settings.keys).find((a) => settings.keys[a] === code)
  if (!k || held.has(token)) return false
  const already = [...held.values()].includes(k)
  if (!already) down(k)
  if (running) held.set(token, k)
  return true
}
function up(token) {
  checkCharge()
  const k = held.get(token)
  if (!k) return
  held.delete(token)
  if (![...held.values()].includes(k)) s.release(k)
}
document.addEventListener('keydown', (e) => {
  if (restoring || loading || e.metaKey) return
  if (lab.active) {
    if (e.code === 'Escape') lab.exit()
    return
  }
  if (bindAction) {
    e.preventDefault()
    if (!e.repeat) remap(normalize(e.code))
    return
  }
  if (panel.open) return
  if (!running && e.target.tagName === 'SELECT' && e.code !== 'Escape') return
  if (e.code === 'Escape') {
    if (running) stop()
    return
  }
  if (e.code === 'Enter' && !running && e.target.tagName !== 'BUTTON') {
    e.preventDefault()
    if (!e.repeat) play()
    return
  }
  const code = normalize(e.code)
  if (Object.values(settings.keys).includes(code)) {
    e.preventDefault()
    if (!e.repeat) press(code, e.code)
  }
})
document.addEventListener('keyup', (e) => up(e.code))
document.addEventListener('contextmenu', (e) => e.preventDefault())
document.addEventListener('pointerlockchange', () => {
  const before = pointer
  pointer = document.pointerLockElement === canvas
  if (pointer) {
    passiveMouse = false
    dropMouse = false
  } else if (before && running) stop()
})
document.addEventListener('pointerlockerror', fallback)
document.addEventListener(
  'mousedown',
  (e) => {
    if (loading || lab.active) return
    const code = 'Mouse' + e.button
    if (bindAction) {
      e.preventDefault()
      e.stopImmediatePropagation()
      dropMouse = true
      remap(code)
      return
    }
    if (panel.open || (!pointer && e.target !== canvas)) return
    e.preventDefault()
    if (!running) {
      if (e.button === 0) play()
      return
    }
    takeOver()
    press(code, code)
  },
  true,
)
document.addEventListener(
  'click',
  (e) => {
    if (dropMouse) {
      dropMouse = false
      e.preventDefault()
      e.stopImmediatePropagation()
    }
  },
  true,
)
document.addEventListener('mouseup', (e) => {
  up('Mouse' + e.button)
  if (dropMouse)
    setTimeout(() => {
      dropMouse = false
    }, 0)
})
function gaze(dx, dy, factor = 1) {
  const scale = 0.105 * rad * settings.sense * factor
  s.lookInput(dx * scale, dy * scale * (settings.invert ? -1 : 1))
}
const motion = motionInput(settings, (status, message) => {
  const enabled = status !== 'off'
  const live = status === 'live'
  $('motionSwitch').textContent = enabled ? '关闭体感' : '启用体感'
  $('motionToggle').textContent = enabled && !live ? '等待' : '体感'
  $('motionToggle').setAttribute('aria-label', enabled ? '关闭体感瞄准' : '启用体感瞄准')
  for (const id of ['motionToggle', 'motionSwitch']) {
    $(id).setAttribute('aria-pressed', String(enabled))
    $(id).classList.toggle('lit', live)
  }
  $('motionStatus').textContent = message
  $('motionZero').hidden = !live
  if (message && running && status !== 'permission') notify(message)
})
if (matchMedia('(any-pointer: coarse)').matches || navigator.maxTouchPoints > 0) {
  $('motionToggle').onclick = $('motionSwitch').onclick = () => motion.toggle()
  $('motionZero').onclick = () => {
    motion.center()
    notify('已用当前握姿校准，视线保持不变')
  }
  const describe = () => {
    $('motionHelp').textContent =
      settings.motionMode === 'tilt'
        ? '左右侧倾或抬低屏幕持续转向，回到校准握姿停止转向。'
        : '转动手机改变视线，机体跟随。按住观察可单独看向四周。'
  }
  $('motionMode').value = settings.motionMode
  $('motionMode').onchange = () => {
    settings.motionMode = $('motionMode').value
    motion.reset()
    describe()
    save()
  }
  describe()
} else $('motionSettings').hidden = true
window.addEventListener('pagehide', () => motion.stop())
window.screen.orientation?.addEventListener?.('change', motion.reset)
window.addEventListener('orientationchange', motion.reset)
document.addEventListener('mousemove', (e) => {
  if (!running || drag) return
  if (
    pointer ||
    (passiveMouse &&
      e.target === canvas &&
      ((!s.trial && !s.reversal && !guiding) || e.buttons & 2))
  )
    gaze(e.movementX, e.movementY)
})
canvas.addEventListener(
  'wheel',
  (e) => {
    if (loading || panel.open || lab.active) return
    e.preventDefault()
    settings.zoom = clamp(settings.zoom * Math.exp(e.deltaY * 0.0011), 0.45, 2.4)
    view.zoom = settings.zoom
    $('zoom').value = settings.zoom
    save()
    dirty = true
  },
  { passive: false },
)
for (const el of document.querySelectorAll('[data-step]')) {
  el.addEventListener('pointerdown', (e) => {
    if (!running) return
    e.preventDefault()
    e.stopPropagation()
    el.setPointerCapture(e.pointerId)
    const action = el.dataset.step
    touch.set(e.pointerId, action)
    down(action)
  })
}
canvas.addEventListener('pointerdown', (e) => {
  if (e.pointerType === 'mouse' || !running || drag) return
  takeOver(false)
  canvas.setPointerCapture(e.pointerId)
  drag = { x: e.clientX, y: e.clientY, id: e.pointerId }
})
canvas.addEventListener('pointermove', (e) => {
  if (running && drag?.id === e.pointerId) {
    gaze(e.clientX - drag.x, e.clientY - drag.y, 1.9)
    drag.x = e.clientX
    drag.y = e.clientY
  }
})
function released(e) {
  if (e.pointerId === drag?.id) drag = null
  const k = touch.get(e.pointerId)
  if (k) {
    if (e.type === 'pointerup') checkCharge()
    s.release(k, e.type !== 'pointerup')
    touch.delete(e.pointerId)
  }
}
for (const event of ['pointerup', 'pointercancel', 'lostpointercapture'])
  document.addEventListener(event, released)
document.addEventListener('visibilitychange', () => {
  if (document.hidden && running) stop()
})
window.addEventListener('blur', () => {
  if (running) stop()
})
window.addEventListener('resize', () => {
  view?.resize()
  dirty = true
})
canvas.addEventListener('webglcontextlost', (e) => {
  e.preventDefault()
  restoring = true
  stop()
  lab?.suspend()
  if (panel.open) panel.close()
  root.classList.add('recovering')
  $('loadText').textContent = '飞行已暂停，正在等待图形设备恢复。'
})
canvas.addEventListener('webglcontextrestored', () => {
  // Three rebuilds its context during this event. Regenerate the lighting map
  // on the following frame without touching the solver state or pilot's log.
  requestAnimationFrame(() => {
    if (!view || view.gl.getContext().isContextLost()) return
    try {
      const room = new RoomEnvironment()
      const env = new PMREMGenerator(view.gl)
      try {
        view.scene.environment?.dispose()
        view.scene.environment = env.fromScene(room, 0.1, 0.1, 100, { size: 128 }).texture
      } finally {
        env.dispose()
        room.dispose()
      }
      view.sun.shadow.map?.dispose()
      view.sun.shadow.map = null
      view.resize()
      lab?.redraw()
      dirty = true
      restoring = false
      root.classList.remove('recovering')
      $('loadText').textContent = '正在装配试飞机体…'
    } catch (e) {
      fail(e)
    }
  })
})

$('play').onclick = () => play()
for (const mode of ['combined', 'pure'])
  $(mode).onclick = () => {
    $(mode).blur()
    if (!loading && s.pure !== (mode === 'pure')) down('pure')
  }
$('bench').onclick = () => {
  if (loading || panel.open) return
  stop()
  lab.open(data[vehicle])
}
$('demo').onclick = demonstration
$('takeoff').onclick = () => takeOver()
$('pause').onclick = stop
$('settings').onclick = () => openPanel('controls')
$('compare').onclick = () => openPanel('telemetry')
$('binding').onclick = () => openPanel('bindings')
$('switch').onclick = () => {
  if (!loading) down('switch')
}
$('trial').onclick = $('repeatTest').onclick = () => trial()
const axisNames = [
  ['左滚', '右滚'],
  ['抬头', '低头'],
  ['右转', '左转'],
]
const axisOrder = [
  defaultAxis,
  ...turnAxes
    .map((_, i) => i)
    .filter((i) => i !== defaultAxis)
    .sort((a, b) => turnAxes[a].filter(Boolean).length - turnAxes[b].filter(Boolean).length),
]
for (const i of axisOrder) {
  const a = turnAxes[i]
  const label = a
    .map((v, j) => (v ? axisNames[j][Number(v > 0)] : ''))
    .filter(Boolean)
    .join(' · ')
  $('turnAxis').add(new Option(label + '  (' + a.join(', ') + ')', i))
}
$('turnAxis').add(new Option('自定义转轴 · XYZ 向量', 'custom'))
const coordinates = ['trialX', 'trialY', 'trialZ'].map($)
function requestedAxis() {
  return $('turnAxis').value === 'custom'
    ? coordinates.map((field) => field.valueAsNumber)
    : turnAxes[Number($('turnAxis').value)]
}
function trialLabel() {
  $('trialCoordinates').hidden = $('turnAxis').value !== 'custom'
  const invalid = !validAxis(requestedAxis())
  $('badAxis').hidden = !invalid
  $('speedTrial').disabled = $('repeatTest').disabled = invalid
  const text = $('trialArc').value + '°'
  $('trialArcValue').textContent = text
  $('trial').textContent = text + ' 转姿测试'
}
function setTurn(axis, angle, seconds) {
  const index = turnAxes.findIndex((a) => a.every((x, j) => x === axis[j]))
  $('turnAxis').value = index < 0 ? 'custom' : String(index)
  coordinates.forEach((field, j) => {
    field.value = String(axis[j])
  })
  $('trialArc').value = String(angle)
  $('trialWindow').value = String(seconds)
  trialLabel()
}
const linkedAxis = launch
  .get('axis')
  ?.split(',')
  .map((s) => (s.trim() ? Number(s) : NaN))
const linkedArc = Number(launch.get('angle') ?? 30)
const linkedWindow = Number(launch.get('window') ?? 18)
const validLink = validArc(linkedArc, linkedWindow)
setTurn(
  validAxis(linkedAxis) ? linkedAxis : turnAxes[defaultAxis],
  validLink ? linkedArc : 30,
  validLink ? linkedWindow : 18,
)
for (const field of [$('turnAxis'), $('trialArc'), ...coordinates]) field.oninput = trialLabel
$('speedTrial').onclick = () => trial(true)
$('example').onclick = () => {
  if (loading || s.pure) return
  const example = { rx78: 21, zaku: 4, ball: 11, zeong: 21, oggo: 5 }
  setTurn(turnAxes[example[vehicle]], 30, 18)
  s.selected = 0
  trial(vehicle === 'rx78' || vehicle === 'oggo')
}
for (const [id, boost] of [
  ['reverseNormal', false],
  ['reverseBoost', true],
])
  $(id).onclick = () => {
    if (loading || s.pure) return
    clear()
    s.reverseTest(boost)
    notify('换向测试 · 前进 6 秒，后退 12 秒，按移动键接管')
    if (!running) play(false)
    passiveMouse = !pointer
  }
$('continue').onclick = () => play()
$('home').onclick = () => {
  if (!loading) {
    restart()
    play()
  }
}
$('close').onclick = () => panel.close()
$('restore').onclick = () => {
  bindAction = null
  settings.keys = { ...defaults }
  $('saved').textContent = save() ? '已恢复默认键位' : '当前页面已恢复默认'
  redrawBindings()
}
$('save').onclick = () => {
  const b = new Blob([JSON.stringify(s.report())], { type: 'application/json' })
  const a = document.createElement('a')
  a.href = URL.createObjectURL(b)
  a.download = 'AMBAC-' + vehicle + '-' + s.frames + '.json'
  a.click()
  if (s.truncated) notify('记录只含前 12 分钟或前 18 万条输入，末态单独保留')
  setTimeout(() => URL.revokeObjectURL(a.href), 5000)
}
panel.addEventListener('close', () => {
  bindAction = null
  root.classList.remove('busy')
  if (s?.testDone && !running) {
    $('resumeLabel').textContent =
      (s.reversal ? '换向' : '转姿') + '测试已结束 · 可查看对照或重新飞行'
    $('startName').textContent = '自由飞行'
  }
})
for (const btn of document.querySelectorAll('[data-pane]'))
  btn.onclick = () => setPane(btn.dataset.pane)
for (const id of ['vehicle', 'roster'])
  $(id).onchange = () => {
    $(id).blur()
    load($(id).value)
  }
$('fullscreen').onclick = async () => {
  try {
    if (document.fullscreenElement) await document.exitFullscreen()
    else await document.documentElement.requestFullscreen()
  } catch {
    notify('当前浏览器不支持全屏')
  }
}
const descriptions = ['响应与完成用时', '姿态偏离', '关节正功', '等效推进剂']
function drawWeights() {
  const weights = normalizeBias(settings.bias)
  const pct = weightKeys.map((k) => (weights[k] * 100).toFixed(1).replace(/\.0$/, '') + '%')
  $('biasBadge').textContent =
    '用时 ' + pct[0] + ' · 姿态 ' + pct[1] + ' · 关节 ' + pct[2] + ' · 推进剂 ' + pct[3]
  for (const [i, key] of weightKeys.entries()) {
    $('weight-' + key).value = settings.bias[i]
    $('portion-' + key).textContent = pct[i]
    $('weight-' + key).setAttribute('aria-valuetext', pct[i])
  }
}
function adjustBias(values) {
  if (validBias(values)) {
    preview.delete('bias')
    describePreview()
    settings.bias = values
    s?.setBias(values)
    save()
  }
  drawWeights()
}
for (const [i, key] of weightKeys.entries()) {
  const row = document.createElement('div'),
    name = document.createElement('label')
  const input = document.createElement('input'),
    output = document.createElement('output')
  row.className = 'row'
  input.type = 'range'
  input.id = name.htmlFor = 'weight-' + key
  name.textContent = descriptions[i]
  input.min = 0
  input.max = 100
  input.step = 1
  input.oninput = () => adjustBias(settings.bias.map((v, j) => (i === j ? Number(input.value) : v)))
  output.id = 'portion-' + key
  output.setAttribute('for', input.id)
  row.append(name, input, output)
  $('biasRows').append(row)
}
$('resetBias').onclick = () => adjustBias(defaultBias.slice())
drawWeights()
for (const x of positionLimits) $('positionLimit').add(new Option(x + ' m', x))
for (const x of velocityLimits) $('velocityLimit').add(new Option(x + ' m/s', x))
for (const x of tolerances) $('tolerance').add(new Option(Math.round(100 * x) + '%', x))
for (const x of releaseSpeeds) $('releaseSpeed').add(new Option(x ? x + ' m/s' : '关闭辅助', x))
for (const k of [
  'scale',
  'burst',
  'releaseSpeed',
  'motionGain',
  'sense',
  'invert',
  'zoom',
  'detail',
  'tolerance',
  'positionLimit',
  'velocityLimit',
]) {
  const el = $(k),
    field = el.type === 'checkbox' ? 'checked' : 'value'
  el[field] = settings[k]
  el.oninput = () => {
    preview.delete(k)
    describePreview()
    settings[k] = field === 'checked' ? el.checked : Number(el.value)
    view.zoom = settings.zoom
    view.sharp = settings.detail
    if (k === 'detail') view.resize()
    if (k === 'burst') load(vehicle, false)
    if (k === 'releaseSpeed') s?.setRelease(settings.releaseSpeed)
    if (k === 'tolerance') s?.setTolerance(settings.tolerance)
    if (k === 'positionLimit' || k === 'velocityLimit')
      s?.setTurnLimits(settings.positionLimit, settings.velocityLimit)
    $('gain').textContent = settings.sense.toFixed(2)
    $('motionValue').textContent = settings.motionGain.toFixed(1) + '×'
    save()
    dirty = true
  }
}
$('gain').textContent = settings.sense.toFixed(2)
$('motionValue').textContent = settings.motionGain.toFixed(1) + '×'
function frame(now) {
  if (restoring) {
    requestAnimationFrame(frame)
    return
  }
  if (!loading && lab.active) {
    lab.draw(now)
    requestAnimationFrame(frame)
    return
  }
  if (!loading && (running || dirty)) {
    if (running) {
      checkCharge()
      const elapsed = previousTime ? Math.min(0.15, (now - previousTime) / 1000) : 0
      previousTime = now
      const axes = motion.read(
        !guiding && !s.trial && !s.reversal && !s.temporary && !drag,
        now,
        elapsed,
      )
      if (axes && (axes[0] || axes[1])) s.lookInput(...axes)
      remainder += elapsed * (guiding ? 1 : settings.scale)
      let steps = 0
      const deadline = performance.now() + 9
      while (remainder >= dt && steps < 54) {
        // Give input, pausing and the renderer a turn while fitting
        // trajectories. Never skip a tick or rush a long backlog.
        if (performance.now() >= deadline || !s.prepare(deadline)) {
          remainder = Math.min(remainder, 2 * dt)
          break
        }
        display.capture(s.pilot)
        if (guiding) demonstrate(s)
        else s.tick()
        steps++
        remainder -= dt
        if (s.testDone || (guiding && s.frames === trainingTicks(s))) {
          remainder = 0
          break
        }
      }
    }
    const m = view.draw(
      s,
      running && !s.testDone ? display.sample(s.pilot, remainder / dt) : s.pilot,
    )
    hud(s, guiding ? { ...settings, scale: 1 } : settings, m)
    if (guiding) {
      tutorial()
      if (s.frames === trainingTicks(s)) {
        stop()
        $('resumeLabel').textContent = s.pure
          ? '示范结束 · 已保留纯 AMBAC 模式'
          : '示范结束 · 定位仍在运行，按平移键可接管'
        $('startName').textContent = '接手飞行'
      }
    }
    dirty = false
    if (s.notice) {
      notify(s.notice)
      s.notice = null
    }
    if (running && s.testDone) openPanel('telemetry')
    if (!ready) {
      ready = true
      root.dataset.ready = 'yes'
      if (pair) lab.open(data[vehicle], pair.direction)
    }
  }
  requestAnimationFrame(frame)
}

async function init() {
  refreshKeys(settings.keys)
  view = new View(canvas)
  lab = monitor(view, () => {
    dirty = true
  })
  view.zoom = settings.zoom
  view.sharp = settings.detail
  view.resize()
  await load(pair?.key ?? requestedVehicle ?? vehicle, !pair && !requestedVehicle)
  if (__ORBIT_TEST__) {
    window.flightTest = {
      get s() {
        return s
      },
      get view() {
        return view
      },
      get ready() {
        return ready
      },
      get run() {
        return running
      },
      get lock() {
        return pointer
      },
      get settings() {
        return settings
      },
      step(n) {
        for (let i = 0; i < n; i++) s.tick()
        dirty = true
      },
      stop,
      load,
    }
  }
  requestAnimationFrame(frame)
}
init().catch(fail)
