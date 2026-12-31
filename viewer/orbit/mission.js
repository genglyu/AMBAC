// The installed flight controls own the input stream and both pilot branches.
import { Vector3 } from 'three'
import { dt, rad } from './mechanics.js'
import { Attitude as Quaternion, aim, logarithm, fastLook, rollRate, fastRoll } from './rotation.js'
import {
  defaultPosition,
  defaultVelocity,
  positionLimits,
  velocityLimits,
  spinRelease,
  spinTracking,
} from './deviation.js'
import { TurnMeasure } from './metrics.js'
import { criteria, defaultBias, validBias, normalizeBias, weightKeys } from './loss.js'
import { actions as previous, crossing, gates, validKey } from './sortie.js'
import { Pilot } from './pilot.js'
import { Framing } from './framing.js'
import { burstSpec } from './propulsion.js'
import { prepareTurn } from './pulse.js'
import { longPress, labelItem } from './equipment.js'
export { normalize, label, validKey } from './sortie.js'

export const releaseSpeeds = Object.freeze([0, 0.25, 0.5, 1, 2, 5, 10])
export const defaultReleaseSpeed = 1
const drives = new Set(['forward', 'back', 'left', 'right', 'up', 'down', 'rollLeft', 'rollRight'])

export const turnAxes = []
for (const x of [-1, 0, 1])
  for (const y of [-1, 0, 1])
    for (const z of [-1, 0, 1]) if (x || y || z) turnAxes.push(Object.freeze([x, y, z]))
export const defaultAxis = turnAxes.findIndex(([x, y, z]) => x === -1 && y === 1 && z === 1)
// The input is an axis, not three Euler angles. Keep its original
// coefficients in the log so a measured off-grid case is reproducible.
export function validAxis(axis) {
  if (!Array.isArray(axis) || axis.length !== 3 || !axis.every(Number.isFinite)) return false
  const n = new Vector3(...axis).length()
  return Number.isFinite(n) && n > 1e-12
}
export function validArc(degrees, window) {
  return Number.isInteger(degrees) && degrees >= 5 && degrees <= 90 && [18, 60].includes(window)
}
export const actions = {
  ...previous,
  hold: ['恢复标准姿势', 'KeyF'],
  park: ['制动并返回标记点', 'KeyC'],
  stabilize: ['稳停并收姿 · 按住', 'Mouse0'],
  pure: ['切换纯 AMBAC', 'KeyB'],
  weapon: ['切换右手武器', 'KeyT'],
  shield: ['松盾 / 长按后抛', 'KeyG'],
  trial: ['转姿测试', 'KeyY'],
  trim: ['前进预配平 / 取消', 'KeyX'],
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
    if (['stabilize', 'pure', 'trim'].includes(action) && !(action in stored)) continue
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
  for (const action of ['pure', 'stabilize', 'trim'])
    if (!(action in stored)) {
      const free = [
        defaults[action],
        'KeyX',
        'KeyZ',
        'KeyJ',
        'KeyU',
        'KeyI',
        'KeyN',
        'KeyK',
        'KeyL',
        'Mouse1',
        ...Array.from('0123456789', (k) => 'Digit' + k),
      ].find((k) => !taken.has(k))
      if (!free) return { ...defaults }
      out[action] = free
      taken.add(free)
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

export const tolerances = [0.05, 0.1, 0.2, 0.35, 0.5, 1, 2, 5]
export const rollLimit = 45 * rad

// The twist factor of body^-1 camera about +X. It is also the angle
// changed by a pure roll of the camera, even with simultaneous pitch
// or yaw. Opposite forward directions have no unique relative twist.
export function rollLead(body, camera) {
  const q = body.clone().invert().multiply(camera)
  if (q.x * q.x + q.w * q.w < 1e-18) return null
  q.set(q.x, 0, 0, q.w).normalize()
  return logarithm(new Quaternion(), q).x
}
function boundRoll(body, camera) {
  const a = rollLead(body, camera)
  if (a !== null && Math.abs(a) > rollLimit) aim(camera, 0, 0, Math.sign(a) * rollLimit - a)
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
    joint_Nm: Array.from(p.power.torque),
    joint_W: Array.from(p.power.watts),
    power_W: p.power.total,
    peak_W: p.power.peak,
    single_peak_W: p.power.jointPeak,
    work_J: p.power.positiveJ,
    limits_exceeded: p.power.violations,
    coast: p.passive,
    stabilize: p.stabilizing,
    automatic: p.automatic ?? false,
    despin: p.despin ?? false,
    preparing: p.preparing ?? false,
    direction_world: p.wanted.toArray(),
    acceleration_m_s2: p.force.toArray(),
    phase: p.finishingPulse
      ? 'brakingPulse'
      : p.pulse?.plan
        ? 'planning'
        : p.pulse?.current && !p.pulse.current.stopped
          ? 'pulse'
          : p.burn?.phase || p.pair?.phase || null,
    candidate: p.burn?.sample ?? p.pair?.decision?.sample ?? p.turnChoice?.sample ?? null,
    boost_fallback: !!p.burn?.fallback,
    ballistic: p.ballistic(),
    deviation: p.deviation.read(),
    equivalent_kg: p.impulse / p.src.propellant.effective_m_s,
    choice: p.burn?.decision || p.pair?.decision || p.turnChoice || null,
    actual_assist: p.assistance || null,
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
    ...(e.burst ? { burst: e.burst.read() } : {}),
    gate: p.events.filter((x) => x.pass).length,
  }
}

export class Sortie {
  constructor(
    src,
    pure = false,
    tolerance = 0.2,
    positionLimit = defaultPosition,
    velocityLimit = defaultVelocity,
    bias = defaultBias,
    burst = true,
    releaseSpeed = defaultReleaseSpeed,
  ) {
    this.releaseSpeed = releaseSpeeds.includes(releaseSpeed) ? releaseSpeed : defaultReleaseSpeed
    this.positionLimit = positionLimits.includes(positionLimit) ? positionLimit : defaultPosition
    this.velocityLimit = velocityLimits.includes(velocityLimit) ? velocityLimit : defaultVelocity
    this.tolerance = tolerances.includes(tolerance) ? tolerance : 0.2
    this.bias = validBias(bias) ? bias.slice() : defaultBias.slice()
    if (typeof burst !== 'boolean') throw Error('只能选择额定出力或自动短时峰值')
    this.src = { ...src, burst }
    this.src.weights = normalizeBias(this.bias)
    this.pure = pure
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
    if (!this.trial && !this.reversal) return
    this.reversal = false
    this.trial = false
    this.testDone = false
    this.notice = '已接管飞行 · 取消定向计时'
  }
  setBias(values) {
    const weights = normalizeBias(values)
    if (values.every((x, j) => this.bias[j] === x)) return
    this.bias = values.slice()
    this.src.weights = weights
    this.record('bias', this.bias)
  }
  setTolerance(x) {
    if (!tolerances.includes(x)) throw Error('无效漂移容差')
    if (x !== this.tolerance) {
      this.tolerance = x
      this.record('tolerance', x)
    }
  }
  setTurnLimits(x, v) {
    if (!positionLimits.includes(x) || !velocityLimits.includes(v)) throw Error('无效转姿容差')
    if (x !== this.positionLimit || v !== this.velocityLimit) {
      this.positionLimit = x
      this.velocityLimit = v
      this.record('limits', x, v)
    }
  }
  setRelease(speed) {
    if (!releaseSpeeds.includes(speed)) throw Error('无效松键阈值')
    if (speed === this.releaseSpeed) return
    this.releaseSpeed = speed
    if (!speed) this.released = null
    this.record('release', speed)
  }
  reverseTest(boost = false) {
    if (this.pure) throw Error('切回允许喷射后才能测试平移')
    this.reset()
    this.reversal = true
    this.initialReversal = !!boost
  }
  reset(trial = false, boost = false, index = defaultAxis, degrees = 30, window = 18) {
    const axis = Number.isInteger(index) ? turnAxes[index] : index
    if (!validAxis(axis)) throw Error('转轴必须是非零三维向量')
    if (!validArc(degrees, window)) throw Error('无效转角或观察窗')
    this.axis = trial ? Object.freeze(axis.slice()) : null
    this.turnIndex = trial ? turnAxes.findIndex((row) => row.every((v, i) => v === axis[i])) : null
    this.degrees = trial ? degrees : null
    this.duration = trial ? window : 18
    this.customTrial = trial && (degrees !== 30 || this.turnIndex < 0 || window !== 18)
    this.testBoost = trial ? boost : null
    this.shadows = []
    this.initialBias = this.bias.slice()
    this.initialTolerance = this.tolerance
    this.initialPosition = this.positionLimit
    this.initialVelocity = this.velocityLimit
    this.initialReleaseSpeed = this.releaseSpeed
    this.released = null
    this.releaseEvents = []
    this.preparations = []
    this.reversal = false
    this.initialReversal = null
    this.flights = [new Pilot(this.src, true), new Pilot(this.src, false)]
    this.framing = this.flights.map(() => new Framing())
    this.initialPure = this.pure
    for (const p of this.flights) p.setPure(this.pure)
    this.pressed = new Set()
    this.truncated = false
    this.initialView = this.selected
    this.startedAsTrial = trial
    this.demonstrated = 0
    this.camera = new Quaternion()
    this.target = new Quaternion()
    this.anchors = null
    this.temporary = null
    this.preparing = false
    this.follow = 0
    this.lastGaze = -Infinity
    this.charging = null
    this.frames = 0
    this.trial = trial
    this.turns = null
    this.testDone = false
    this.trace = []
    this.changes = []
    this.notice = null
    this.passage = [0, 0]
    this.missed = [false, false]
    if (trial) {
      this.camera.setFromAxisAngle(new Vector3(...this.axis).normalize(), degrees * rad)
      this.target.copy(this.camera)
      for (const p of this.flights) {
        p.commanded.copy(this.target)
        p.turnError = degrees * rad
      }
      this.turns = this.flights.map((p) => new TurnMeasure(p, this.target))
      // Only the initial, identical mathematical problem is common.
      // Every branch integrates and scores its own actions independently.
      const trials = new Map()
      this.flights[0].firstTarget = trials
      // Same initial conditions, independent integrators. No comparison
      // trajectory or result is visible to a controller choosing a move.
      for (const [pure, fast] of this.pure
        ? [[true, !boost]]
        : [
            [false, !boost],
            [true, boost],
          ]) {
        const other = new Pilot(this.src)
        other.firstTarget = trials
        other.setPure(pure)
        this.shadows.push({ pure, fast, other, measure: new TurnMeasure(other, this.target) })
      }
    }
    this.sample()
  }
  get position() {
    return (this.temporary || this.anchors)?.[this.selected] || null
  }
  localInput() {
    const on = (k) => Number(this.pressed.has(k))
    return new Vector3(on('forward') - on('back'), on('left') - on('right'), on('up') - on('down'))
  }
  preparation(result) {
    const p = this.flights[0],
      initial = this.prepareEntry
    const duration = (this.frames - initial.frame) * dt
    return {
      start_s: initial.frame * dt,
      duration_s: duration,
      result,
      aligned_s: initial.aligned,
      impulse_Ns: p.impulse - initial.impulse,
      work_J: p.power.positiveJ - initial.work,
      dv_m_s: p.velocity.distanceTo(initial.v),
      offset_m: p.xyz.distanceTo(initial.x.clone().addScaledVector(initial.v, duration)),
      candidate: p.burn?.sample || null,
    }
  }
  finishPreparation(result) {
    if (!this.preparing) return
    const r = this.preparation(result)
    this.preparations.push(r)
    this.preparing = this.aligning = false
    const p = this.flights[0]
    // A later W is a fresh command. Recheck the pose, payload, sight,
    // servo state and valve clearance even with no intervening tick.
    p.motion = null
    if (result === 'primed' && p.readyTrim) p.readyTrim.preparation = r
  }
  press(action, wall = false) {
    if (this.pressed.has(action)) return
    if (action === 'switch') {
      this.selected = 1 - this.selected
      this.record('view', this.selected)
      return
    }
    if (action === 'trial' || action === 'restart')
      return this.reset(action === 'trial', this.pressed.has('boost'))
    if (!Object.hasOwn(actions, action)) throw Error('未知操作')
    if (!['look', 'boost', 'trim'].includes(action)) this.released = null
    if (!['trim', 'boost'].includes(action)) this.finishPreparation('interrupted')
    if (this.reversal || (action !== 'look' && action !== 'boost')) this.onInput()
    if (action === 'trim') {
      if (this.preparing) {
        this.finishPreparation('cancelled')
        this.notice = '已取消前进预配平'
      } else if (
        this.pure ||
        this.position ||
        this.free ||
        this.selected ||
        this.localInput().lengthSq() ||
        this.pressed.has('rollLeft') ||
        this.pressed.has('rollRight') ||
        this.flights.some(
          (p) =>
            p.chain.change ||
            p.chain.throw ||
            p.finishingPulse ||
            (p.articulated && p.freeSpin() > spinRelease),
        )
      )
        this.notice = '请在协同模式下松开操作，待自旋停止后预配平'
      else {
        this.released = null
        this.preparing = true
        const p = this.pilot
        p.resume()
        p.returning = false
        // Reacquire the sight with the ordinary mixed turn solver, using
        // the same inertial reference throughout the subsequent trim.
        const ready = p.readyTrim
        this.aligning =
          p.R.angleTo(this.camera) > 3 * rad &&
          !(
            ready &&
            ready.R.angleTo(p.R) < 1e-5 &&
            ready.direction.dot(new Vector3(1, 0, 0).applyQuaternion(this.camera)) > 1 - 1e-8
          )
        this.prepareEntry = {
          frame: this.frames,
          x: p.xyz.clone(),
          v: p.velocity.clone(),
          impulse: p.impulse,
          work: p.power.positiveJ,
          aligned: null,
        }
        this.follow = 0
        this.notice = '前进预配平 · 允许喷口辅助转姿'
      }
    } else if (action === 'pure') {
      this.pure = !this.pure
      this.charging = null
      this.anchors = null
      for (const p of this.flights) p.setPure(this.pure)
      this.notice = this.pure ? '纯 AMBAC · 喷口全部关闭，保留惯性' : '已允许使用测绘喷口'
      const cut = this.pilot.deviation.history.at(-1)
      if (
        this.pure &&
        cut?.end === 'mode' &&
        Math.abs(cut.start_s + cut.duration_s - this.seconds) < dt / 2 &&
        !cut.within_limits
      )
        this.notice = '已关阀 · 原动作未完成制动，保留现有速度'
    } else if (action === 'stabilize') {
      this.temporary = this.flights.map((p) => p.xyz.clone())
      this.follow = 0
      this.notice = this.pure ? '收姿 · 纯 AMBAC 保留质心速度' : '按住稳停 · 制动、消旋并收姿'
    } else if (action === 'hold') {
      this.follow = 0
      for (const p of this.flights) p.relax(this.target, this.localInput())
      this.notice = '正在恢复标准姿势 · 鼠标仍可引导机身'
    } else if (action === 'park') {
      this.anchors = this.pure || this.anchors ? null : this.flights.map((p) => p.xyz.clone())
      this.notice = this.pure
        ? '纯 AMBAC 无法改变质心速度'
        : this.anchors
          ? '已记录位置 · 正在转向制动'
          : '已解除定位'
    } else if (['forward', 'left', 'right', 'back', 'up', 'down'].includes(action)) {
      if (this.anchors) this.notice = '平移输入已解除定位'
      if (this.pure) this.notice = '纯 AMBAC · 平移不可用，可用鼠标和滚转键转姿'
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
      if (this.pure) this.notice = '纯 AMBAC 保持质量不变，不能抛盾'
      else if (!this.pilot.chain.shield || this.pilot.chain.throw) this.notice = '没有可释放的盾牌'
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
    // Latch at the final flight key-up, never while another axis is
    // held. The two simulated craft use their own measured velocities.
    if (
      drives.has(action) &&
      !this.position &&
      !this.trial &&
      !this.reversal &&
      !Array.from(this.pressed).some((k) => drives.has(k))
    ) {
      this.follow = 0
      this.released = !this.releaseSpeed
        ? null
        : this.flights.map((p) => {
            // The trunk can turn fast just from swinging a leg. Test the
            // inertial spin remaining if the joints stop at this shape.
            const speed = p.velocity.length()
            const spin = p.freeSpin() / rad
            const brake = speed < this.releaseSpeed
            return { speed, spin, brake, frame: this.frames }
          })
      if (this.released)
        this.releaseEvents.push({
          time_s: this.seconds,
          threshold_m_s: this.releaseSpeed,
          branches: this.released.map(({ speed, spin, brake }) => ({
            speed_m_s: speed,
            free_spin_deg_s: spin,
            mode: brake ? 'stop' : 'coast',
          })),
        })
    }
    if (action === 'shield' && this.charging) {
      if (!cancel) {
        for (const p of this.flights) p.chain.discard(p, false)
        this.notice = '盾牌已解锁 · 保留脱离瞬间的速度'
      }
      this.charging = null
    }
    if (action === 'look') {
      if (this.trial) this.camera.copy(this.target)
      else if (!this.temporary) {
        if (this.target.angleTo(this.camera) > 1e-6) {
          this.follow = 60
          this.released = null
        }
        this.lastGaze = this.frames
        this.target.copy(this.camera)
      }
    }
    if (action === 'stabilize') this.temporary = null
    this.record(cancel ? 'cancel' : 'up', action)
  }
  clearKeys() {
    for (const action of Array.from(this.pressed)) this.release(action, action === 'shield')
  }
  // Device deltas are scaled only once. Scripts and replays already
  // supply angular displacements, independent of device sensitivity.
  lookInput(dx, dy) {
    const gain = this.pressed.has('boost') ? fastLook : 1
    this.gaze(dx * gain, dy * gain)
  }
  gaze(dx, dy) {
    if (!Number.isFinite(dx) || !Number.isFinite(dy) || (!dx && !dy)) return
    if (!this.free) this.onInput()
    aim(this.camera, dx, dy)
    if (!this.free && !this.temporary) {
      this.finishPreparation('interrupted')
      this.released = null
      this.target.copy(this.camera)
      this.follow = 60
      this.lastGaze = this.frames
    }
    this.record('look', dx, dy)
  }
  // Stage the expensive retargeting of one tick across browser frames.
  // Each branch owns its search, pilot and evidence. tick() also works
  // without this hook and produces the same deterministic flight log.
  prepare(deadline) {
    if (this.testDone) return true
    for (const p of this.flights) if (!prepareTurn(p.pulse, deadline)) return false
    if (this.trial)
      for (const { other } of this.shadows) if (!prepareTurn(other.pulse, deadline)) return false
    return true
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
    const roll = this.temporary ? 0 : on('rollRight') - on('rollLeft')
    if (roll) {
      // Keep the reticle ahead without lapping a slow body. A wrap at
      // 180 degrees would turn a held right roll into a left command.
      if (this.free || rollLead(this.pilot.R, this.camera) !== null)
        aim(this.camera, 0, 0, roll * (on('boost') ? fastRoll : rollRate) * dt * rad)
      if (!this.free) boundRoll(this.pilot.R, this.camera)
      this.follow = 0
    }
    if (!this.free && !this.temporary) this.target.copy(this.camera)
    const local = this.reversal
      ? new Vector3(this.frames < 6 / dt ? 1 : -1, 0, 0)
      : this.temporary
        ? new Vector3()
        : this.localInput()
    this.frames++
    for (const [i, p] of this.flights.entries()) {
      const prev = p.xyz.clone()
      const attempting = p.chain.throw
      const automatic = !!this.released?.[i]?.brake
      const prepare = this.preparing && !i
      const align = prepare && this.aligning
      p.step({
        target: this.target,
        camera: this.camera,
        track: this.trial || this.follow > 0 || align,
        continuous: this.trial ? this.duration === 60 : !this.reversal,
        mouse:
          !prepare &&
          !this.trial &&
          !this.free &&
          !this.temporary &&
          this.frames - this.lastGaze <= 6,
        steering: !this.free && this.follow > 0,
        fastSight: !this.trial && !this.free && !!(roll || this.follow > 0) && !!on('boost'),
        turning:
          (!!roll && !this.free) ||
          this.trial ||
          this.follow > 0 ||
          (this.frames - this.lastGaze) * dt <= 0.25,
        positionLimit: this.positionLimit,
        velocityLimit: this.velocityLimit,
        stabilize: !!this.temporary || automatic,
        automatic,
        despin: this.released?.[i]?.brake === false,
        local: prepare && !align ? new Vector3(1, 0, 0) : local,
        preparing: prepare,
        position: (this.temporary || this.anchors)?.[i],
        boost: this.reversal ? this.initialReversal : this.trial ? this.testBoost : !!on('boost'),
        tolerance: this.tolerance,
        roll: this.free ? 0 : roll,
      })
      this.framing[i].update(local.y, p.force, this.camera, dt)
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
      if (this.trial) this.turns[i].sample(p)
    }
    if (this.preparing) {
      const p = this.flights[0]
      if (
        this.aligning &&
        p.R.angleTo(this.camera) < 0.5 * rad &&
        p.w.length() < 0.5 * rad &&
        p.freeSpin() < spinTracking &&
        (!p.pulse?.current || p.pulse.current.stopped)
      ) {
        this.aligning = false
        this.prepareEntry.aligned = (this.frames - this.prepareEntry.frame) * dt
      }
      const phase = this.flights[0].burn?.phase
      if (['primed', 'unavailable', 'blocked'].includes(phase)) {
        this.finishPreparation(phase)
        this.notice = phase === 'primed' ? '配平就绪 · 按前进点火' : '未找到可用的前进配平'
      } else if ((this.frames - this.prepareEntry.frame) * dt >= 60) {
        this.finishPreparation('timeout')
        this.notice = '预配平超时 · 仍保留实际运动'
      }
    }
    if (this.trial)
      for (const { other, fast, measure } of this.shadows) {
        other.step({
          target: this.target,
          local,
          track: true,
          turning: true,
          continuous: this.duration === 60,
          boost: fast,
          positionLimit: this.positionLimit,
          velocityLimit: this.velocityLimit,
        })
        measure.sample(other)
      }
    if (!this.free && (on('rollLeft') || on('rollRight'))) {
      boundRoll(this.pilot.R, this.camera)
      this.target.copy(this.camera)
    }
    const current = this.flights[0].pulse?.current || this.flights[0].sweep?.current
    if (
      roll ||
      this.position ||
      ((!current || current.stopped) &&
        this.flights[0].turnError < 0.48 * rad &&
        this.flights[0].w.length() < 0.5 * rad &&
        // A live sight can cross the acceptance band before the hand
        // jets finish braking. Keep that controller until coasting is safe.
        (!this.flights[0].pair || this.flights[0].freeSpin() < 0.001 * rad))
    )
      this.follow = 0
    else this.follow = Math.max(0, this.follow - dt)
    if (this.frames % 6 === 0) this.sample()
    if ((this.trial || this.reversal) && this.frames >= this.duration / dt) this.testDone = true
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
      (this.temporary || this.anchors)?.map((p) => p.toArray()) || null,
      ...this.flights.map(capture),
    ])
  }
  result(i) {
    return this.testDone && this.trial ? this.turns[i].read(this.flights[i]).settled_s : null
  }
  comparison() {
    if (!this.testDone || !this.trial) return null
    const item = (p, m, mode, fast) => {
      const r = m.read(p)
      return {
        mode,
        fast,
        angular_entry_s: r.angular_entry_s,
        settled_s: r.settled_s,
        off_axis_deg: r.off_axis_deg,
        concurrent_s: r.concurrent_s,
        positive_J: p.power.positiveJ,
        equivalent_kg: p.impulse / p.src.propellant.effective_m_s,
        cost: r.cost?.score ?? null,
        overloads: p.power.violations,
        peak_m: r.deviation[0]?.peak_m ?? null,
        peak_m_s: r.deviation[0]?.peak_m_s ?? null,
        dv_m_s: r.deviation[0]?.terminal_m_s ?? null,
      }
    }
    return [
      item(this.flights[0], this.turns[0], this.pure ? 'pure' : 'mixed', this.testBoost),
      ...this.shadows.map(({ pure, other, fast, measure }) =>
        item(other, measure, pure ? 'pure' : 'mixed', fast),
      ),
      item(this.flights[1], this.turns[1], this.pure ? 'locked' : 'fixed', this.testBoost),
    ]
  }
  report() {
    return {
      version: 'ambac.orbit.4',
      thrust_scale: 1,
      ...(this.src.burst ? { burst: burstSpec } : {}),
      installation: this.src.installation,
      urdf: this.src.urdfHash,
      vehicle: this.src.name,
      dt_s: dt,
      ticks: this.frames,
      truncated: this.truncated,
      initialView: this.initialView,
      pure: this.initialPure,
      drift_tolerance: this.initialTolerance,
      turn_limit_m: this.initialPosition,
      turn_limit_m_s: this.initialVelocity,
      release_m_s: this.initialReleaseSpeed,
      release_events: this.releaseEvents,
      preparations: this.preparing
        ? [...this.preparations, this.preparation('pending')]
        : this.preparations,
      deviations: this.flights.map((p) => p.deviation.all()),
      selections: this.flights.map((p) => p.selections),
      propellant: this.src.propellant,
      objectives: { ...criteria, weights: normalizeBias(this.initialBias) },
      weight_order: weightKeys,
      initial_bias: this.initialBias,
      reversal_boost: this.initialReversal,
      turn_axis: this.axis,
      ...(this.customTrial ? { turn_angle_deg: this.degrees, turn_window_s: this.duration } : {}),
      trial_boost: this.testBoost,
      comparison: this.comparison(),
      translation: this.flights.map((p) => p.response.all()),
      motors: this.src.motors,
      mode: this.startedAsTrial
        ? this.customTrial
          ? 'turn'
          : '30deg'
        : this.initialReversal !== null
          ? 'reverse'
          : 'manual',
      ...(this.demonstrated ? { demo_ticks: this.demonstrated } : {}),
      criterion:
        'First entry into the final uninterrupted 0.5 deg, 0.5 deg/s and extra velocity bands, maintained for at least 0.5 s within ' +
        this.duration +
        ' s, within joint, power and trajectory limits',
      turns: this.testDone && this.trial ? this.turns.map((m, i) => m.read(this.flights[i])) : null,
      completion_s: this.testDone && this.trial ? [this.result(0), this.result(1)] : null,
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
    report.version !== 'ambac.orbit.4' ||
    report.thrust_scale !== 1 ||
    (report.burst !== undefined &&
      !Object.entries(burstSpec).every(([k, v]) => report.burst?.[k] === v)) ||
    report.vehicle !== src.name ||
    report.installation !== src.installation ||
    report.urdf !== src.urdfHash ||
    report.survey !== src.survey ||
    typeof report.pure !== 'boolean' ||
    report.dt_s !== dt ||
    !Number.isInteger(report.ticks) ||
    report.ticks < 0 ||
    report.ticks > 86405 ||
    ![0, 1].includes(report.initialView) ||
    !validBias(report.initial_bias) ||
    !tolerances.includes(report.drift_tolerance) ||
    !positionLimits.includes(report.turn_limit_m) ||
    !velocityLimits.includes(report.turn_limit_m_s) ||
    !releaseSpeeds.includes(report.release_m_s) ||
    (report.mode === 'turn'
      ? !validArc(report.turn_angle_deg, report.turn_window_s)
      : report.turn_angle_deg !== undefined || report.turn_window_s !== undefined) ||
    (report.mode === '30deg' || report.mode === 'turn'
      ? typeof report.trial_boost !== 'boolean' || !validAxis(report.turn_axis)
      : report.turn_axis !== null || report.trial_boost !== null) ||
    (report.mode === 'reverse'
      ? report.pure || typeof report.reversal_boost !== 'boolean'
      : report.reversal_boost !== null) ||
    !['30deg', 'turn', 'reverse', 'manual'].includes(report.mode)
  )
    throw Error('记录不完整或机体构型不匹配')
  const run = new Sortie(
    src,
    report.pure,
    report.drift_tolerance,
    report.turn_limit_m,
    report.turn_limit_m_s,
    report.initial_bias,
    !!report.burst,
    report.release_m_s,
  )
  run.selected = report.initialView
  if (report.mode === 'reverse') run.reverseTest(report.reversal_boost)
  else if (report.mode === '30deg' || report.mode === 'turn') {
    run.reset(
      true,
      report.trial_boost,
      report.turn_axis,
      report.turn_angle_deg,
      report.turn_window_s,
    )
    if (run.customTrial !== (report.mode === 'turn')) throw Error('转姿请求与记录不一致')
  } else run.reset()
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
      else if (type === 'bias') run.setBias(a)
      else if (type === 'tolerance') run.setTolerance(a)
      else if (type === 'limits') run.setTurnLimits(a, b)
      else if (type === 'release') run.setRelease(a)
      else if (type === 'view') run.press('switch')
      else throw Error('未识别的输入事件')
    }
    if (t < report.ticks) run.tick()
  }
  if (index !== report.events.length || run.frames !== report.ticks) throw Error('操作时钟不匹配')
  return run
}
