import { Matrix4, Quaternion, Vector3 } from 'three'
import { aim, dt, Flight, logarithm, rad } from './mechanics.js'

export const actions = {
  forward: ['前进', 'KeyW'],
  left: ['左移', 'KeyA'],
  back: ['后退', 'KeyS'],
  right: ['右移', 'KeyD'],
  boost: ['加速', 'Shift'],
  up: ['上升', 'Space'],
  down: ['下降', 'Control'],
  rollLeft: ['向左滚转', 'KeyQ'],
  rollRight: ['向右滚转', 'KeyE'],
  look: ['自由观察 · 按住', 'Mouse2'],
  hold: ['稳定姿态', 'KeyF'],
  park: ['稳定位置', 'KeyC'],
  switch: ['切换追踪机体', 'KeyV'],
  trial: ['30° 转姿测试', 'KeyT'],
  restart: ['重新出发', 'KeyR'],
  pause: ['暂停 / 继续', 'KeyP'],
  setup: ['设置与改键', 'KeyH'],
}
export const defaults = Object.fromEntries(Object.entries(actions).map(([a, b]) => [a, b[1]]))
export const normalize = (code) => code.replace(/^(Shift|Control|Alt)(Left|Right)$/, '$1')
export const validKey = (code) =>
  /^(Key[A-Z]|Digit[0-9]|Numpad[0-9]|Shift|Control|Alt|Space|Arrow(Up|Down|Left|Right)|Mouse[0-2]|Backquote|Comma|Period|Slash|Minus|Equal|BracketLeft|BracketRight|Backslash|Quote|Semicolon)$/.test(
    code,
  )
export const label = (code) =>
  ({
    Mouse0: '左键',
    Mouse1: '中键',
    Mouse2: '右键',
    Control: 'Ctrl',
    Space: 'Space',
    Shift: 'Shift',
    ArrowUp: '↑',
    ArrowDown: '↓',
    ArrowLeft: '←',
    ArrowRight: '→',
    Backquote: '`',
    Comma: ',',
    Period: '.',
    Slash: '/',
    Minus: '−',
    Equal: '=',
    BracketLeft: '[',
    BracketRight: ']',
    Backslash: '\\',
    Quote: "'",
    Semicolon: '；',
  })[code] || code.replace(/^Key|^Digit/, '').replace('Numpad', 'Num ')
export function keymap(stored) {
  if (
    !stored ||
    !Object.keys(defaults).every((k) => validKey(stored[k])) ||
    new Set(Object.keys(defaults).map((k) => stored[k])).size !== Object.keys(defaults).length
  )
    return { ...defaults }
  return Object.fromEntries(Object.keys(defaults).map((k) => [k, stored[k]]))
}
export function assign(bindings, action, code) {
  if (!(action in defaults) || !validKey(code))
    throw Error('请选择字母、数字、方向键、常用修饰键或鼠标键')
  const other = Object.keys(bindings).find((k) => bindings[k] === code)
  const next = { ...bindings }
  if (other) next[other] = bindings[action]
  next[action] = code
  return { bindings: next, other: other === action ? null : other }
}

const coords = [
  [136, -11, 0],
  [350, -111, -34],
  [494, 54, 65],
  [656, 83, -21],
  [832, -12, -18],
]
const point = (p) => new Vector3(...p)
export const gates = coords.map((p, i) => {
  const center = point(p),
    radius = 30
  const normal = center
    .clone()
    .sub(point(coords[i - 1] || [0, 0, 0]))
    .normalize()
  return { center, normal, radius }
})

export function crossing(gate, previous, now) {
  const a = previous.clone().sub(gate.center).dot(gate.normal)
  const b = now.clone().sub(gate.center).dot(gate.normal)
  if (!(a < 0 && b >= 0)) return null
  const r = previous
    .clone()
    .lerp(now, -a / (b - a))
    .distanceTo(gate.center)
  return { offset: r, pass: r < gate.radius }
}

export function capture(p) {
  return {
    xyz_m: p.xyz.toArray(),
    v_m_s: p.velocity.toArray(),
    xyzw: p.R.toArray(),
    w_rad_s: p.w.toArray(),
    q_rad: p.q.slice(),
    dq_rad_s: p.dq.slice(),
    H_world_Nms: p.H.toArray(),
    wheel_Nms: p.wheel.toArray(),
    error_deg: p.turnError / rad,
    attitude_Ns: p.attitudeNs,
    translation_Ns: p.translationNs,
    valve_N: p.manifold.ports.map((x) => x.force),
    rejected: p.manifold.misses,
    peak_net_force_N: p.manifold.peakError,
    peak_fraction: p.manifold.peakFraction,
    gate: p.events.filter((x) => x.pass).length,
  }
}

export class Sortie {
  constructor(src) {
    this.src = src
    this.selected = 0
    this.reset()
  }
  reset(trial = false) {
    this.flights = [new Flight(this.src, true), new Flight(this.src, false)]
    this.pressed = new Set()
    this.truncated = false
    this.initialView = this.selected
    this.startedAsTrial = trial
    this.demonstrated = 0
    this.camera = new Quaternion()
    this.target = new Quaternion()
    this.locked = false
    this.position = null
    this.frames = 0
    this.trial = trial
    this.settled = [null, null]
    this.testDone = false
    this.trace = []
    this.changes = []
    this.notice = null
    this.start = new Vector3()
    this.passage = [0, 0]
    this.missed = [false, false]
    if (trial) {
      this.camera.setFromAxisAngle(new Vector3(-1, 1, 1).normalize(), 30 * rad)
      this.target.copy(this.camera)
    }
    this.sample()
  }
  get pilot() {
    return this.flights[this.selected]
  }
  get gate() {
    return this.passage[this.selected]
  }
  get free() {
    return this.pressed.has('look')
  }
  get seconds() {
    return this.frames * dt
  }
  get aiming() {
    return logarithm(this.pilot.R, this.camera).length() / rad
  }
  record(type, ...value) {
    if (this.changes.length < 180000) this.changes.push([this.frames, type, ...value])
    else this.truncated = true
  }
  onInput() {
    if (this.trial) {
      this.trial = false
      this.testDone = false
      this.notice = '已接管飞行'
    }
  }
  press(action) {
    if (this.pressed.has(action)) return
    if (action === 'switch') {
      this.selected = 1 - this.selected
      this.record('view', this.selected)
      return
    }
    if (action === 'trial' || action === 'restart') {
      this.reset(action === 'trial')
      return
    }
    if (action !== 'look' && action !== 'boost') this.onInput()
    if (action === 'hold') {
      this.locked = !this.locked
      if (this.locked) this.target.copy(this.pilot.R)
      else if (!this.free) this.target.copy(this.camera)
      this.notice = this.locked ? '已锁定此刻姿态，视野可自由转动' : '解除姿态锁定'
    } else if (action === 'park') {
      this.position = this.position ? null : this.pilot.xyz.clone()
      this.notice = this.position ? '正在刹停并返回锁定点' : '解除位置保持'
    } else if (
      this.position &&
      ['forward', 'left', 'right', 'back', 'up', 'down'].includes(action)
    ) {
      this.position = null
      this.notice = '平移输入已解除位置保持'
    }
    this.pressed.add(action)
    this.record('down', action)
  }
  release(action) {
    if (this.pressed.delete(action)) {
      if (action === 'look' && !this.locked) this.target.copy(this.camera)
      this.record('up', action)
    }
  }
  clearKeys() {
    for (const action of Array.from(this.pressed)) this.release(action)
  }
  gaze(dx, dy) {
    if (!Number.isFinite(dx) || !Number.isFinite(dy) || (!dx && !dy)) return
    if (!this.free && !this.locked) this.onInput()
    aim(this.camera, dx, dy)
    if (!this.locked && !this.free) this.target.copy(this.camera)
    this.record('look', dx, dy)
  }
  tick() {
    if (this.testDone) return
    const on = (k) => Number(this.pressed.has(k))
    const roll = (on('rollRight') - on('rollLeft')) * dt * rad * 42
    if (roll) aim(this.camera, 0, 0, roll)
    if (!this.locked && !this.free) this.target.copy(this.camera)
    const local = new Vector3(
      on('forward') - on('back'),
      on('left') - on('right'),
      on('up') - on('down'),
    )
    const command = { target: this.target, local, position: this.position, boost: !!on('boost') }
    this.frames++
    for (let i = 0; i < this.flights.length; i++) {
      const p = this.flights[i],
        prev = p.xyz.clone()
      p.step(command)
      const k = this.passage[i],
        gate = gates[k]
      if (gate) {
        const cross = crossing(gate, prev, p.xyz)
        if (cross) {
          p.events.push({ ...cross, gate: k + 1, time_s: this.seconds })
          this.missed[i] = !cross.pass
          if (cross.pass) this.passage[i]++
          if (i === this.selected)
            this.notice = cross.pass
              ? k === gates.length - 1
                ? '穿环完成 · 继续自由飞行'
                : '通过 ' +
                  String(k + 1).padStart(2, '0') +
                  ' 号环 · 离心 ' +
                  cross.offset.toFixed(1) +
                  ' m'
              : '错过航环，退到入环侧后再向前穿越'
        }
        if (this.missed[i] && p.xyz.clone().sub(gate.center).dot(gate.normal) < 0)
          this.missed[i] = false
      }
      if (this.trial) {
        if (Math.max(p.turnError, p.w.length()) > 0.5 * rad) this.settled[i] = null
        else if (this.settled[i] === null) this.settled[i] = this.seconds
      }
    }
    if (this.frames % 6 === 0) this.sample()
    if (this.trial && this.frames >= 18 / dt) this.testDone = true
  }
  sample() {
    if (this.trace.length >= 14401) {
      this.truncated = true
      return
    }
    this.trace.push([
      this.seconds,
      this.camera.toArray(),
      this.target.toArray(),
      this.position?.toArray() || null,
      ...this.flights.map(capture),
    ])
  }
  result(i) {
    const start = this.settled[i]
    return start !== null && this.seconds - start >= 0.5 ? start : null
  }
  report() {
    return {
      version: 'ambac.orbit.1',
      vehicle: this.src.name,
      dt_s: dt,
      ticks: this.frames,
      truncated: !!this.truncated,
      mode: this.startedAsTrial ? '30deg' : 'manual',
      ...(this.demonstrated ? { demo_ticks: this.demonstrated } : {}),
      initialView: this.initialView,
      criterion:
        'First entry into final uninterrupted error and spin <= 0.5 deg, 0.5 deg/s, dwell >= 0.5 s within 18 s',
      completion_s: this.testDone ? [this.result(0), this.result(1)] : null,
      columns: [
        't_s',
        'view_xyzw',
        'command_xyzw',
        'held_position_m',
        'coordinated',
        'conventional',
      ],
      basis:
        'body forward X, left Y, up Z. Both controllers see the same command. Torque from current nozzle geometry. Ideal translation through COM.',
      valve_names: this.src.ports.map((p) => p.name),
      events: this.changes,
      trace_20Hz: this.trace,
      finish: this.flights.map(capture),
      gates: this.flights.map((p) => p.events),
    }
  }
}

// Offline validation uses exactly the logged intent events, including holds
// and pilot changes. No sampled body state is fed back into the integrator.
export function replay(src, report) {
  if (
    report.truncated ||
    report.version !== 'ambac.orbit.1' ||
    report.vehicle !== src.name ||
    report.dt_s !== dt ||
    !Number.isInteger(report.ticks) ||
    report.ticks < 0 ||
    report.ticks > 86405
  )
    throw Error('记录不完整或机体不匹配')
  const run = new Sortie(src)
  run.selected = report.initialView
  run.reset(report.mode === '30deg')
  if (report.demo_ticks !== undefined) {
    if (
      run.trial ||
      !Number.isInteger(report.demo_ticks) ||
      report.demo_ticks <= 0 ||
      report.demo_ticks > report.ticks
    )
      throw Error('示范时间与操作记录不符')
    run.demonstrated = report.demo_ticks
  }
  let index = 0
  for (let t = 0; t <= report.ticks; t++) {
    while (report.events[index]?.[0] === t) {
      const [, action, a, b] = report.events[index++]
      if (action === 'down') run.press(a)
      else if (action === 'up') run.release(a)
      else if (action === 'look') run.gaze(a, b)
      else if (action === 'view') run.selected = a
      else throw Error('未识别的输入事件')
    }
    if (t < report.ticks) run.tick()
  }
  if (index !== report.events.length || run.frames !== report.ticks) throw Error('操作时钟不匹配')
  return run
}
