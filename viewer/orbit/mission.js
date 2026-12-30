// Installed flight controls. The original Sortie and Flight remain available
// only for reproducing the previously published footage and old records.
import { Vector3 } from 'three'
import { dt, rad } from './mechanics.js'
import { Attitude as Quaternion, aim, logarithm } from './rotation.js'
import { actions as previous, crossing, gates, validKey } from './sortie.js'
import { Pilot } from './pilot.js'
import { longPress, labelItem } from './equipment.js'
export { normalize, label, validKey } from './sortie.js'

export const actions = {
  ...previous,
  hold: ['恢复标准姿势', 'KeyF'],
  park: ['制动并返回标记点', 'KeyC'],
  weapon: ['切换右手武器', 'KeyT'],
  shield: ['松盾 / 长按后抛', 'KeyG'],
  trial: ['30° 转姿测试', 'KeyY'],
}
export const defaults = Object.fromEntries(
  Object.entries(actions).map(([key, entry]) => [key, entry[1]]),
)

export function keymap(stored) {
  const out = { ...defaults }
  if (!stored || typeof stored !== 'object') return out
  const taken = new Set()
  const legacy = !('weapon' in stored) && !('shield' in stored)
  for (const action of Object.keys(out)) {
    const code = stored[action]
    if (legacy && ((action === 'trial' && code === 'KeyT') || !(action in previous))) continue
    if (!validKey(code) || taken.has(code)) return { ...defaults }
    out[action] = code
    taken.add(code)
  }
  if (legacy)
    for (const action of ['trial', 'weapon', 'shield']) {
      if (action === 'trial' && stored.trial !== 'KeyT') continue
      const code = [
        defaults[action],
        'KeyY',
        'KeyT',
        'KeyG',
        'KeyJ',
        'KeyK',
        'KeyU',
        'KeyI',
        'KeyN',
      ].find((c) => !taken.has(c))
      if (!code) return { ...defaults }
      out[action] = code
      taken.add(code)
    }
  return out
}
export function assign(bindings, action, code) {
  if (!Object.hasOwn(defaults, action) || !validKey(code))
    throw Error('请选择字母、数字、方向键、常用修饰键或鼠标键')
  const other = Object.keys(bindings).find((k) => bindings[k] === code)
  const next = { ...bindings }
  if (other) next[other] = bindings[action]
  next[action] = code
  return { bindings: next, other: other === action ? null : other }
}

function inventory(c) {
  if (!c.kit) return null
  const d = c.loose
  return {
    held: c.current,
    swap_s: c.change?.elapsed ?? null,
    shield: c.shield,
    throw: c.throw?.phase ?? null,
    released: c.released,
    detached: d
      ? {
          xyz_m: d.x.toArray(),
          velocity_m_s: d.v.toArray(),
          xyzw: d.R.toArray(),
          H_Nms: d.H.toArray(),
        }
      : null,
  }
}

export function capture(p) {
  const c = p.chain,
    e = p.manifold
  return {
    xyz_m: p.xyz.toArray(),
    v_m_s: p.velocity.toArray(),
    xyzw: p.R.toArray(),
    w_rad_s: p.w.toArray(),
    q_rad: p.q.slice(),
    dq_rad_s: p.dq.slice(),
    H_world_Nms: p.H.toArray(),
    wheel_Nms: p.wheel.toArray(),
    mass_kg: c.mass,
    com_body_m: c.com.toArray(),
    equipment: inventory(c),
    command_xyzw: p.commanded.toArray(),
    error_deg: p.turnError / rad,
    returning: p.returning,
    standard: p.standard,
    attitude_Ns: p.attitudeNs,
    translation_Ns: p.translationNs,
    total_Ns: p.impulse,
    valve_N: e.ports.map((x) => x.force),
    valve_Ns: Array.from(e.delivered),
    axes: e.ports.map((x) => x.f.toArray()),
    flange_m: e.ports.map((x) => x.at.toArray()),
    blocked: e.ports.map((x) => x.blocked),
    mean_force_body_N: e.net.toArray(),
    mean_moment_body_Nm: e.moment.toArray(),
    blocked_events: e.occluded,
    peak_net_force_N: e.peakForce,
    peak_fraction: e.peakFraction,
    gate: p.events.filter((x) => x.pass).length,
  }
}

export class Sortie {
  constructor(src) {
    this.src = src
    this.selected = 0
    this.reset()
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
    if (!this.trial) return
    this.trial = false
    this.testDone = false
    this.notice = '已接管飞行 · 取消定向计时'
  }
  reset(trial = false) {
    this.flights = [new Pilot(this.src, true), new Pilot(this.src, false)]
    this.pressed = new Set()
    this.truncated = false
    this.initialView = this.selected
    this.startedAsTrial = trial
    this.demonstrated = 0
    this.camera = new Quaternion()
    this.target = new Quaternion()
    this.anchors = null
    this.charging = null
    this.frames = 0
    this.trial = trial
    this.settled = [null, null]
    this.testDone = false
    this.trace = []
    this.changes = []
    this.notice = null
    this.passage = [0, 0]
    this.missed = [false, false]
    if (trial) {
      this.camera.setFromAxisAngle(new Vector3(-1, 1, 1).normalize(), 30 * rad)
      this.target.copy(this.camera)
      for (const p of this.flights) {
        p.commanded.copy(this.target)
        p.turnError = 30 * rad
      }
    }
    this.sample()
  }
  get position() {
    return this.anchors?.[this.selected] || null
  }
  localInput() {
    const on = (k) => Number(this.pressed.has(k))
    return new Vector3(on('forward') - on('back'), on('left') - on('right'), on('up') - on('down'))
  }
  press(action, wall = false) {
    if (this.pressed.has(action)) return
    if (action === 'switch') {
      this.selected = 1 - this.selected
      this.record('view', this.selected)
      return
    }
    if (action === 'trial' || action === 'restart') return this.reset(action === 'trial')
    if (!Object.hasOwn(actions, action)) throw Error('未知操作')
    if (action !== 'look' && action !== 'boost') this.onInput()
    if (action === 'hold') {
      for (const p of this.flights) p.relax(this.target, this.localInput())
      this.notice = '正在恢复标准姿势 · 鼠标仍可引导机身'
    } else if (action === 'park') {
      this.anchors = this.anchors ? null : this.flights.map((p) => p.xyz.clone())
      this.notice = this.anchors ? '已记录位置 · 正在转向制动' : '已解除定位'
    } else if (['forward', 'left', 'right', 'back', 'up', 'down'].includes(action)) {
      if (this.anchors) this.notice = '平移输入已解除定位'
      this.anchors = null
    } else if (action === 'weapon') {
      const c = this.pilot.chain
      if (!c.kit) this.notice = '当前机体没有可切换的手持装备'
      else if (this.flights.some((p) => p.chain.change))
        this.notice = '两组机体正在换装，请等到挂稳后再切换'
      else {
        for (const p of this.flights) p.chain.switchGear()
        this.notice = '切换至' + labelItem[c.change.next]
      }
    } else if (action === 'shield') {
      if (!this.pilot.chain.shield || this.pilot.chain.throw) this.notice = '没有可释放的盾牌'
      else this.charging = { frame: this.frames, wall }
    }
    this.pressed.add(action)
    if (action === 'shield' && wall) this.record('down', action, true)
    else this.record('down', action)
  }
  charge() {
    if (!this.charging) return
    for (const p of this.flights) p.chain.discard(p, true)
    if (this.charging.wall) this.record('throw')
    this.notice = '左臂后摆 · 向身后抛盾'
    this.charging = null
  }
  release(action, cancel = false) {
    if (!this.pressed.delete(action)) return
    if (action === 'shield' && this.charging) {
      if (!cancel) {
        for (const p of this.flights) p.chain.discard(p, false)
        this.notice = '盾牌已解锁 · 保留脱离瞬间的速度'
      }
      this.charging = null
    }
    if (action === 'look') {
      if (this.trial) this.camera.copy(this.target)
      else this.target.copy(this.camera)
    }
    this.record(cancel ? 'cancel' : 'up', action)
  }
  clearKeys() {
    for (const action of Array.from(this.pressed)) this.release(action, action === 'shield')
  }
  gaze(dx, dy) {
    if (!Number.isFinite(dx) || !Number.isFinite(dy) || (!dx && !dy)) return
    if (!this.free) this.onInput()
    aim(this.camera, dx, dy)
    if (!this.free) this.target.copy(this.camera)
    this.record('look', dx, dy)
  }
  tick() {
    if (this.testDone) return
    if (
      this.charging &&
      !this.charging.wall &&
      (this.frames + 1 - this.charging.frame) * dt >= longPress
    )
      this.charge()
    const on = (k) => Number(this.pressed.has(k))
    const roll = on('rollRight') - on('rollLeft')
    if (roll) aim(this.camera, 0, 0, roll * dt * rad * 42)
    if (!this.free) this.target.copy(this.camera)
    const local = this.localInput()
    this.frames++
    for (const [i, p] of this.flights.entries()) {
      const prev = p.xyz.clone()
      const attempting = p.chain.throw
      p.step({
        target: this.target,
        local,
        position: this.anchors?.[i],
        boost: !!on('boost'),
        roll: this.free ? 0 : roll,
      })
      if (i === this.selected && attempting && p.chain.shield && !p.chain.throw)
        this.notice = '未找到向后的脱离时机 · 盾牌仍在左臂'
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
                  ' 号环 · 偏离环心 ' +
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
      this.anchors?.map((p) => p.toArray()) || null,
      ...this.flights.map(capture),
    ])
  }
  result(i) {
    const t = this.settled[i]
    return this.testDone && t !== null && t > 0 && this.seconds - t >= 0.5 - 1e-9 ? t : null
  }
  report() {
    return {
      version: 'ambac.orbit.2',
      installation: this.src.installation,
      urdf: this.src.urdfHash,
      vehicle: this.src.name,
      dt_s: dt,
      ticks: this.frames,
      truncated: this.truncated,
      initialView: this.initialView,
      mode: this.startedAsTrial ? '30deg' : 'manual',
      ...(this.demonstrated ? { demo_ticks: this.demonstrated } : {}),
      criterion:
        'First entry into the final uninterrupted 0.5 deg and 0.5 deg/s band, maintained for at least 0.5 s within 18 s',
      completion_s: this.testDone ? [this.result(0), this.result(1)] : null,
      events: this.changes,
      trace_20Hz: this.trace,
      gates: this.flights.map((p) => p.events),
      valve_names: this.src.ports.map((p) => p.name),
      survey: this.src.survey,
      columns: ['t_s', 'view_xyzw', 'command_xyzw', 'anchors_m', 'coordinated', 'conventional'],
      basis:
        'Body X forward, Y left, Z up. Only mounted valves supply external impulse. SI units. Mean applied wrench at mid step, outlet poses at sample time.',
      finish: this.flights.map(capture),
    }
  }
}

export function replay(src, report) {
  if (
    report.truncated ||
    report.version !== 'ambac.orbit.2' ||
    report.vehicle !== src.name ||
    report.installation !== src.installation ||
    report.urdf !== src.urdfHash ||
    report.survey !== src.survey ||
    report.dt_s !== dt ||
    !Number.isInteger(report.ticks) ||
    report.ticks < 0 ||
    report.ticks > 86405 ||
    ![0, 1].includes(report.initialView) ||
    !['30deg', 'manual'].includes(report.mode)
  )
    throw Error('记录不完整或机体构型不匹配')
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
      const [, type, a, b] = report.events[index++]
      if (type === 'down') run.press(a, b)
      else if (type === 'up' || type === 'cancel') run.release(a, type === 'cancel')
      else if (type === 'throw') run.charge()
      else if (type === 'look') run.gaze(a, b)
      else if (type === 'view') run.press('switch')
      else throw Error('未识别的输入事件')
    }
    if (t < report.ticks) run.tick()
  }
  if (index !== report.events.length || run.frames !== report.ticks) throw Error('操作时钟不匹配')
  return run
}
