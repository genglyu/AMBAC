// Six-axis free flight. No independent position actuator. The only
// external impulses here are the non-negative, measured outlet loads.
import { Vector3 } from 'three'
import { clamp, dt, rad } from './mechanics.js'
import { Attitude as Quaternion, increment, logarithm } from './rotation.js'
import { Engines } from './engines.js'
import { Arrest, arrest } from './arrest.js'
import { Barrel, barrelChoice } from './barrel.js'
import { Pivot, pivotChoice } from './pivot.js'
import { authority } from './wrench.js'
import { assist } from './assist.js'
import { Deviation, spinRelease } from './deviation.js'
import { Response, motionSource } from './metrics.js'
import { Burn } from './burn.js'
import { pulseStep } from './pulse.js'
import { offerSwing } from './swing.js'
import { Strokes } from './stroke.js'
import { Roll, supportsRoll } from './roll.js'
import { SpinBrake } from './couple.js'
import { axeCarry, enforceStops, guard } from './range_guards.js'
import { Power } from './power.js'
import { Station } from './station.js'
import { Return } from './return.js'
import { Equipped } from './equipment.js'

const V = (...v) => new Vector3(...v),
  Q = () => new Quaternion()
const norm = (a) => Math.max(0, ...a.map(Math.abs))

// With fixed jets the return manoeuvre may need a long unpowered arm
// stroke before ignition. Even a small pointing error then persists for
// the entire coast. Integrate the changing inertia and momentum coupling
// at four midpoints of the same servo interval. No extra valve commands,
// time credit, measurements or angular impulse are introduced.
function coastAttitude(p, end, h) {
  const { chain, q, dq, R, H } = p
  const step = h / 4
  let spin = p.w
  const shape = q.slice(),
    velocity = dq.slice()
  const rate = (t, at) => {
    for (let j = 0; j < q.length; j++) {
      const change = (end[j] - dq[j]) * (t / h)
      velocity[j] = dq[j] + change
      shape[j] = q[j] + t * (dq[j] + 0.5 * change)
    }
    chain.pose(shape, velocity, t)
    return chain.spinFromMomentum(H.clone().applyQuaternion(at.clone().invert()), velocity)
  }
  for (let i = 0; i < 4; i++) {
    const mid = increment(R.clone(), spin, step / 2)
    increment(R, rate((i + 0.5) * step, mid), step)
    if (i < 3) spin = rate((i + 1) * step, R)
  }
}
// Approximate resultant at the ready pose with the net moment constrained
// to zero. These are steering references, never applied body forces.
const driveAxis = {
  rx78: [0.39, 0, 0.92],
  zaku: [0.4, 0, 0.92],
  zeong: [0, 0, 1],
  ball: [-0.229, 0, 0.973],
  oggo: [0.505, 0, -0.863],
}
const rated = { rx78: 5.6, zaku: 3.72, zeong: 6.0, ball: 0.67, oggo: 0.15 }
const slew = { rx78: 0.29, zaku: 0.26, zeong: 0.24, ball: 0.085, oggo: 0.021 }

function braking(key, axis) {
  // Conservative turn rates for one-sided actuators. Braking a positive
  // pitch of Ball or Oggo depends on the small reverse bank.
  if (key === 'ball' && axis.y > 0) return Math.min(slew.ball, 0.022 / axis.y)
  if (key === 'oggo' && axis.y > 0) return Math.min(slew.oggo, 0.009 / axis.y)
  return slew[key]
}

function reference(target, normal, world) {
  const a = world.clone().applyQuaternion(target.clone().invert())
  const q =
    a.dot(normal) < -1 + 1e-8
      ? Q().setFromAxisAngle(V(0, 1, 0), Math.PI)
      : Q().setFromUnitVectors(normal, a)
  return target.clone().multiply(q)
}

// Distance under trapezoidal integration if braking starts now. Reserve
// each joint's stopping distance before sharing any further displacement.
function stoppingDistance(v, accel, h) {
  if (v <= 0) return 0
  const n = Math.floor(v / (accel * h))
  return h * ((n + 0.5) * v - 0.5 * n * (n + 1) * accel * h)
}

function bounds(src, q, dq, h, chain, power) {
  const armLimits = chain.transferring && chain.kit.transfer.limits
  const [lowerBound, upperBound] = src.bounds.map((x) => x.slice())
  const planes = guard(chain, lowerBound, upperBound)
  // When direct feedback takes over an interrupted swing, the
  // inward-rotated shin can sweep across the lowered rifle.
  if (chain.hand === 'rifle' && !chain.transferring)
    planes.push([
      [
        [5, 1],
        [15, -1],
        [16, 0.4],
      ],
      5,
    ])
  for (const [row, b] of planes) {
    const stop = row.map(
      ([j, a]) =>
        q[j] - Math.sign(a) * stoppingDistance(-Math.sign(a) * dq[j], power.maxAccel[j] * 0.4, h),
    )
    const slack = row.reduce((d, [, a], i) => d + a * stop[i], -b * rad)
    row.forEach(([j, a], i) => {
      const limit = stop[i] - slack / (row.length * a)
      if (a > 0) lowerBound[j] = Math.max(lowerBound[j], limit)
      else upperBound[j] = Math.min(upperBound[j], limit)
    })
  }
  const belt = chain.belt
  const lo = [],
    hi = []
  for (let j = 0; j < q.length; j++) {
    const max = power.maxRate[j],
      a = power.maxAccel[j] * 0.64,
      b = a * h
    if (!max || !a) {
      lo.push(0)
      hi.push(0)
      continue
    }
    // Trapezoidal integration, with a full braking reserve at either stop.
    const speed = (d) => {
      // Reflected inertia can grow during braking. Keep a margin between
      // planned stopping acceleration and the available servo acceleration.
      const b = power.maxAccel[j] * 0.4 * h
      const budget = Math.max(0, d / h)
      const n = Math.floor((Math.sqrt(1 + (8 * budget) / b) - 1) / 2)
      return budget / (1 + n) + 0.5 * n * b
    }
    const arm = armLimits && j >= 4 && j < 8
    let lower = arm ? armLimits[0][j - 4] : lowerBound[j]
    let upper = arm ? armLimits[1][j - 4] : upperBound[j]
    if (belt) {
      if (j === 8) lower = Math.max(lower, belt.hip_min * rad)
      if (j === 0 && q[1] < belt.release_out * rad) lower = Math.max(lower, belt.pitch_min * rad)
      if (j === 1)
        lower = Math.max(
          lower,
          (q[0] < belt.pitch_min * rad ? belt.release_out : belt.out_min) * rad,
        )
    }
    // A newly requested exchange can start outside the preferred envelope.
    // Brake within the real rate limits, then let the preparation phase park.
    const upperRate = Math.min(max, speed(upper - q[j] - 0.5 * h * dq[j]))
    const lowerRate = Math.max(-max, -speed(q[j] - lower + 0.5 * h * dq[j]))
    const next = (v) => clamp(clamp(v, lowerRate, upperRate), dq[j] - b, dq[j] + b)
    lo.push(next(dq[j] - b))
    hi.push(next(dq[j] + b))
  }
  return { lo, hi }
}

// All coordinates of a planned segment must follow the same scalar
// progress. A different speed reduction for each leg would trace a
// different path in shape space and change the resulting rotation.
function coordinated(q, dq, goal, power, h, limits, braking = false) {
  const d = goal.map((x, j) => x - q[j])
  const dist = norm(d)
  if (dist < 1e-10) return null
  let speed = Infinity,
    acc = Infinity,
    dot = 0,
    sq = 0
  for (let j = 0; j < q.length; j++) {
    d[j] /= dist
    if (Math.abs(d[j]) < 1e-8) continue
    if (!power.maxRate[j]) return null
    speed = Math.min(speed, power.maxRate[j] / Math.abs(d[j]))
    acc = Math.min(acc, power.maxAccel[j] / Math.abs(d[j]))
    dot += d[j] * dq[j]
    sq += d[j] * d[j]
  }
  if (limits) acc = Math.min(acc, limits.acc)
  const v = dot / sq
  if (v < -1e-6 || d.some((a, j) => Math.abs(v * a - dq[j]) > 1e-4)) return null
  const b = 0.62 * acc * h
  const budget = Math.max(0, dist / h - v / 2)
  const n = Math.floor((Math.sqrt(1 + (8 * budget) / b) - 1) / 2)
  const stop = budget / (n + 1) + 0.5 * n * b
  const top = Math.min(
    stop,
    limits?.speed ?? speed * 0.81,
    speed,
    braking ? Math.max(0, v - b) : v + 0.94 * acc * h,
  )
  const bottom = Math.min(top, Math.max(0, v - acc * h))
  const rates = d.map((u) => top * u)
  const lo = d.map((u) => (u >= 0 ? bottom : top) * u)
  const hi = d.map((u) => (u >= 0 ? top : bottom) * u)
  return { rates, lo, hi, residual: V(), sync: true }
}

function shapeResponse(src, q, dq, c, goal, need, locked, act, h, driving, power, segment) {
  if (segment) {
    const sync = coordinated(q, dq, goal, power, h, segment)
    if (sync) return sync
  }
  const motion = c.transferring ? c.path(h) : null
  const { lo, hi } = bounds(src, q, dq, h, c, power)
  let gainAll = 42
  if (segment)
    for (let j = 0; j < q.length; j++) {
      const dist = Math.abs(goal[j] - q[j])
      if (dist > 1e-5 && power.maxRate[j] > 0)
        gainAll = Math.min(
          gainAll,
          power.maxRate[j] / dist,
          0.88 * Math.sqrt((1.28 * power.maxAccel[j]) / dist),
        )
    }
  if (segment) {
    let low = 0,
      high = Infinity
    for (let j = 0; j < q.length; j++) {
      const a = goal[j] - q[j]
      if (Math.abs(a) < 1e-6) continue
      low = Math.max(low, (a > 0 ? lo[j] : hi[j]) / a)
      high = Math.min(high, (a > 0 ? hi[j] : lo[j]) / a)
    }
    if (high > 0 && high >= low) gainAll = clamp(gainAll, low, high)
  }
  const rest = goal.map((a, j) => {
    if (motion && j >= 4 && j < 8) return motion.rates[j - 4]
    const d = a - q[j]
    if (segment) return gainAll * d
    const gain = c.change?.waiting && j >= 4 ? 28 : driving || locked(j) ? 13 : 3.8
    const v = Math.min(gain * Math.abs(d), 0.86 * Math.sqrt(1.28 * power.maxAccel[j] * Math.abs(d)))
    return driving
      ? Math.sign(d) * Math.min(v, power.maxRate[j])
      : clamp(Math.sign(d) * v, lo[j], hi[j])
  })
  const out = rest.map((v, j) => clamp(v, lo[j], hi[j])),
    err = need.clone()
  for (let j = 0; j < q.length; j++) {
    if (!act(j)) out[j] = 0
    err.addScaledVector(c.parts[j + 1].response, -out[j])
  }
  for (let pass = 0; pass < 5; pass++) {
    for (let k = 0; k < q.length; k++) {
      const j = pass % 2 ? k : q.length - 1 - k
      if (!act(j) || locked(j)) continue
      const b = c.parts[j + 1].response
      const leg = driving && j >= 8
      const cost = (leg ? 0.021 : 0.00035) + (leg ? 0.34 : 0.009) * b.lengthSq()
      const delta = (b.dot(err) + cost * (rest[j] - out[j])) / (b.lengthSq() + cost)
      const next = clamp(out[j] + delta, lo[j], hi[j])
      err.addScaledVector(b, out[j] - next)
      out[j] = next
    }
  }
  return { rates: out, residual: err, lo, hi }
}

export class Pilot {
  constructor(src, articulated = true, { armed = true, controller = src, clearance = true } = {}) {
    this.src = src
    this.calibration = controller
    this.articulated = articulated
    this.q = src.q0.slice()
    if (armed && src.equipment?.items.launcher)
      this.q.splice(4, 4, ...src.equipment.items.launcher.arm_deg.map((a) => a * rad))
    this.dq = this.q.map(() => 0)
    this.chain = new Equipped(src, armed).pose(this.q, this.dq)
    this.model =
      controller === src ? this.chain : new Equipped(controller, armed).pose(this.q, this.dq)
    this.manifold = new Engines(src, clearance, src.burst)
    this.fixedPorts = src.ports.every((port) => port.drive === 'fixed')
    this.manifold.geometry(this.chain)
    this.drive = V(...driveAxis[src.name]).normalize()
    this.station = null
    this.home = src.q0.slice()
    this.returning = false
    this.standard = false
    this.power = new Power(src, this.chain)
    this.strokes = new Strokes()
    this.response = new Response()
    this.selections = []
    this.deviation = new Deviation()
    this.passive = true
    this.stabilizing = false
    this.xyz = V()
    this.velocity = V()
    this.R = Q()
    this.H = V()
    this.w = V()
    this.counter = 0
    this.time = 0
    this.peakRate = 0
    this.turnError = 0
    this.accumulatedError = 0
    this.rms = 0
    this.commanded = Q()
    this.attitudeNs = 0
    this.translationNs = 0
    this.impulse = 0
    this.force = V()
    this.applied = V()
    this.spin = V()
    this.events = []
    this.wanted = V()
    this.demand = V()
    this.motion = null
    this.burn = null
    this.hold = null
    this.braking = false
    this.unmet = 0
    this.lastGoal = this.q.slice()
    this.noPropellant = null
  }
  setPure(enabled) {
    this.deviation.close('mode')
    this.pulse = this.sweep = null
    this.turnChoice = this.turnRanking = null
    this.noPropellant = enabled
      ? {
          t: this.time,
          x: this.xyz.clone(),
          v: this.velocity.clone(),
          H: this.H.clone(),
          impulse: this.impulse,
          mass: this.chain.mass,
          dx: 0,
          dv: 0,
          dh: 0,
        }
      : null
    this.motion = this.station = this.burn = this.hold = this.pair = null
    this.stabilizing = false
    if (enabled && this.chain.shield) this.chain.throw = null
    this.manifold.close()
  }
  ballistic() {
    const b = this.noPropellant
    return b
      ? {
          start_s: b.t,
          start_m: b.x.toArray(),
          velocity_m_s: b.v.toArray(),
          momentum_Nms: b.H.toArray(),
          max_error_m: b.dx,
          max_dv_m_s: b.dv,
          max_dH_Nms: b.dh,
          impulse_Ns: this.impulse - b.impulse,
        }
      : null
  }
  relax(target, local, ready = false) {
    this.home = (ready ? this.src.q0 : this.src.rest).slice()
    this.returning = true
    this.standard = true
    // Sample the sight at the key event, even when another mouse event
    // arrives before the next physics tick.
    this.settleAt = target ? { target: target.clone(), local: local.clone() } : null
    this.restRequest = this.time
  }
  resume() {
    this.standard = false
    this.settleAt = null
  }
  // Spin if the joints were motionless in this shape. A fast arm
  // movement alone is not evidence of external angular momentum.
  freeSpin() {
    return this.H.clone()
      .applyQuaternion(this.R.clone().invert())
      .applyMatrix3(this.model.inverse)
      .length()
  }
  navigation(control, free) {
    const { target, local, boost, position } = control
    const a = rated[this.src.name]
    this.stabilizing = !!control.stabilize
    this.braking = Boolean(position)
    if (!position) this.station = null
    const world = this.wanted.setScalar(0)
    this.passive =
      !this.despin && control.track === false && !position && !local.lengthSq() && !control.roll
    let acceleration = 0
    if (position) {
      if (
        !this.station ||
        !this.station.position.equals(position) ||
        this.stabilizing !== this.station.relax
      ) {
        this.station = new Station(this, position)
        this.station.relax = this.stabilizing
        if (this.stabilizing) this.relax(target, local)
        else if (this.velocity.length() > 0.005) {
          this.resume()
          this.returning = false
        }
      }
      // A rolling craft first sheds angular momentum with the reversible
      // allocation. Switch to the same mark, without resetting the clock
      // or declaring it reached, as soon as a balanced return is possible.
      if (!this.station.guide && this.articulated && this.H.length() / this.chain.mass < 1e-5)
        this.station.guide = new Return(position)
      if (this.station.guide) this.station.guide.decide(this, world)
      else acceleration = this.station.approach(this, a, world, free)
      this.motion = null
    } else if (local.lengthSq()) {
      const m = this.motion
      world
        .copy(local)
        .normalize()
        .applyQuaternion(control.camera || target)
      if (!m || !m.input.equals(local)) {
        this.motion = {
          input: local.clone(),
          entry: this.velocity.clone(),
          applied: V(),
          start: this.time,
        }
      }
      acceleration = a
    } else this.motion = null
    const steer = world.clone()
    if (this.motion) {
      // Only correct deviation accumulated during this input. Rotating
      // the camera must not turn an existing inertial velocity with it.
      const drift = this.velocity.clone().sub(this.motion.entry).sub(this.motion.applied)
      steer.add(drift.multiplyScalar(-1.08 / a).clampLength(0, 0.7)).normalize()
    }
    if (position) {
      if (acceleration > 0) this.commanded.copy(reference(this.R, this.drive, steer))
      else this.commanded.copy(this.R)
    } else if (this.passive || this.despin) this.commanded.copy(this.R)
    else if (this.motion) this.commanded.copy(target)
    else this.commanded.copy(target)
    const body = steer.applyQuaternion(this.R.clone().invert())
    const dot = this.drive.dot(body)
    const factor = this.station ? this.station.scale(dot) : 1
    this.demand.copy(body).multiplyScalar(acceleration * factor * this.model.mass)
    return body
  }
  posture(error, roll) {
    const chain = this.chain
    let goal =
      this.standard || this.returning
        ? this.home.slice()
        : this.station || this.motion
          ? this.src.q0.slice()
          : this.q.slice()
    if (this.articulated && !this.standard && !this.station?.guide) this.station?.posture(goal)
    if (chain.change) goal = this.src.q0.slice()
    chain.command(goal)
    // On release and after C the arm can settle faster than
    // the legs. Lower the axe only when the right thigh has cleared it.
    if (chain.hand === 'axe' && !chain.transferring) {
      const recovery = this.station || this.returning || this.standard || chain.change
      const bent = this.q[14] > 23 * rad || this.q[15] > 15 * rad || this.q[17] > 47 * rad
      if (recovery ? bent : !this.passive && (roll || error.length() > 0.48 * rad))
        goal.splice(4, 4, ...axeCarry)
    }
    this.lastGoal = goal
    return goal
  }
  followRates(rates, angle) {
    this.steering = false
    this.translation = this.segment = this.assistance = null
    this.coordinated = true
    return { rates, lo: rates.slice(), hi: rates.slice(), angle }
  }
  plan(control, h) {
    const { q, dq, chain, model, manifold: e } = this
    this.preparing = !!control.preparing
    this.liveAim = !!control.mouse || (this.liveAim && control.steering)
    this.automatic = !!control.automatic
    // Avoid a whole new limb swing for a small residual. The measured
    // angular momentum is never zeroed, even below this dead band.
    this.despin =
      !!control.despin &&
      !this.noPropellant &&
      (this.freeSpin() > spinRelease ||
        (this.pair instanceof SpinBrake &&
          this.pair.phase === 'brakingSpin' &&
          this.H.length() / chain.mass > 1e-7))
    this.boost = !!control.boost
    // Establish permission from this tick's input and measured state.
    // A late solver result cannot carry a previous dash into a coast,
    // standard turn, position hold or the synthetic W used by preparation.
    const phase =
      this.noPropellant || this.preparing
        ? null
        : this.despin
          ? 'despin'
          : control.stabilize
            ? 'stabilize'
            : this.boost && control.local.lengthSq() && !control.position
              ? 'dash'
              : control.fastSight && !control.position
                ? control.roll
                  ? 'roll'
                  : 'turn'
                : null
    this.fastSight = !!control.fastSight && !this.preparing
    e.begin(h, phase)
    if (this.noPropellant) {
      control = { ...control, local: V(), position: null }
      if (control.stabilize && !this.stabilizing)
        this.relax(control.target, control.local, this.automatic)
      else if (!control.stabilize && this.stabilizing) {
        this.resume()
        this.returning = false
      }
    }
    if (control.stabilize && !this.noPropellant) {
      control = { ...control, local: V(), position: null, track: false, roll: 0 }
      if (!this.hold) {
        this.resume()
        this.returning = false
        this.hold = {
          start: this.time,
          stages: 0,
          rejected: new Set(),
          burn: null,
          settling: false,
          entry: this.xyz.clone(),
        }
      }
      const state = this.hold
      // The 5 mm/s acceptance band isn't a throttle cut. If the measured
      // velocity is still along the active braking line, use the last
      // fractional pulse before releasing the limbs for the return.
      const speed = this.velocity.length()
      const trim =
        this.automatic &&
        state.burn?.recovery &&
        state.burn.fired &&
        state.burn.phase !== 'blocked' &&
        state.burn.phase !== 'unavailable' &&
        speed > 1e-5 &&
        this.velocity.dot(state.burn.entry) < -0.91 * speed
      if (
        !state.settling &&
        ((speed < 0.005 && !trim && this.H.length() / chain.mass < 1e-5) ||
          !this.articulated ||
          (state.stages >= 8 && !state.burn) ||
          this.time - state.start > 145)
      ) {
        this.relax(control.target, control.local, this.automatic)
        state.settling = true
        const burn = state.burn
        if (
          burn?.recovery &&
          burn.fired &&
          this.automatic &&
          speed < 0.005 &&
          this.H.length() / chain.mass < 1e-8 &&
          norm(dq) < 1e-8 &&
          norm(q.map((v, i) => v - burn.path.at(-1)[i])) < 1e-9
        )
          state.recovery = burn.recovery
        state.burn = null
      }
    } else if (this.hold) {
      this.hold = null
      this.resume()
      this.returning = false
    }
    if (this.standard && !control.stabilize) {
      if (!this.settleAt)
        this.settleAt = { target: control.target.clone(), local: control.local.clone() }
      else if (
        this.settleAt.target.angleTo(control.target) > 1e-6 ||
        !this.settleAt.local.equals(control.local)
      ) {
        this.resume()
        this.returning = false
      }
    }
    if (model !== chain) model.pose(q, dq)
    this.power.setLimits(this.calibration, model)
    chain.avoidPlate(this)
    // Infer the angular rate at fixed joint angles from current readings.
    // In a probe this uses only the controller's estimated mass distribution.
    const free = this.w.clone()
    for (let j = 0; j < q.length; j++) free.addScaledVector(model.parts[j + 1].response, -dq[j])
    const intent = this.navigation(control, free)
    this.deviation.begin(this, control)
    if (this.hold && !this.hold.settling) {
      this.passive = false
      this.wanted.copy(this.velocity).negate().normalize()
      const state = this.hold,
        burn = state.burn
      if (
        burn &&
        (burn.phase === 'blocked' ||
          burn.phase === 'unavailable' ||
          burn.elapsed > 130 ||
          (burn.fired && burn.entry.dot(this.wanted) < 0.9))
      ) {
        state.burn = null
        if (!burn.fired && burn.sample) state.rejected.add(burn.sample)
        if (!burn.sample) state.stages = 8
      }
      if (
        !state.burn &&
        state.stages < 8 &&
        this.H.length() / chain.mass < 1e-5 &&
        !chain.change &&
        !chain.throw &&
        !chain.tuck
      ) {
        state.burn = new Burn(this, this.R, this.wanted, true, 0.04, true)
        state.burn.excluded = state.rejected
        state.stages++
      }
      intent.copy(this.wanted).applyQuaternion(this.R.clone().invert())
    }
    const error = logarithm(this.R, this.commanded),
      angle = error.length()
    this.turnError = angle
    const roll = control.roll || 0
    const manipulatingEquipment = chain.change || chain.throw
    if (manipulatingEquipment) {
      // Keep the weapon stowed until the legs clear its transfer path.
      if (!(this.pair instanceof Barrel && chain.change?.waiting)) this.pair = null
      if (this.hold) this.hold.burn = null
    }
    const moving = this.motion
    if (moving) {
      if (this.burn?.fired && this.burn === moving.burn && this.manifold.total > 0)
        moving.engaged = (moving.engaged || 0) + h
      // Give a combined key chord a measurable velocity increment before
      // deploying a zero-force couple. Coast through the subsequent roll.
      // All phases stay in the same inertial error budget.
      if (!roll) moving.turning = false
      else if (
        moving.engaged >= (control.boost ? 1 : 0.72) ||
        (this.time - moving.start > 4 && this.burn?.phase === 'unavailable')
      )
        moving.turning = true
    }
    // A moving sight must not repeatedly cancel an unfinished translation.
    // Fall back to a turn only when there is no usable thrust direction.
    const impulseReady =
      moving &&
      ((moving.engaged || 0) >= (this.boost ? 0.7 : 0.38) || this.time - moving.start > 5.8)
    this.steering = !!(
      moving &&
      control.steering &&
      !roll &&
      this.articulated &&
      !this.standard &&
      !manipulatingEquipment &&
      impulseReady &&
      moving.burn?.phase === 'unavailable'
    )
    const sequence = !!moving?.turning || this.steering
    const eligible =
      !manipulatingEquipment &&
      !this.station &&
      !this.hold &&
      !this.standard &&
      !this.passive &&
      !this.noPropellant
    const program = pulseStep(
      this,
      error,
      !this.pair &&
        (!moving || (this.steering && control.mouse)) &&
        !roll &&
        !this.passive &&
        !manipulatingEquipment &&
        !this.standard &&
        !this.returning &&
        !this.station &&
        !this.hold &&
        !chain.tuck,
      !manipulatingEquipment && !this.passive && !chain.tuck && !this.pair,
      control.mouse,
    )
    const recovery = this.hold?.recovery
    if (recovery) {
      if (
        this.automatic &&
        this.calibration === recovery.src &&
        recovery.tick < recovery.timed.length
      ) {
        e.close()
        this.burn = null
        return this.followRates(recovery.timed.rate(++recovery.tick), angle)
      }
      this.hold.recovery = null
    }
    if (program) {
      this.burn = null
      return this.followRates(program, angle)
    }
    if (eligible && !this.pair && moving && roll && !this.burn) this.pair = barrelChoice(this, roll)
    if (
      this.despin &&
      supportsRoll(this) &&
      !(this.pair instanceof SpinBrake) &&
      this.src.name !== 'ball'
    )
      this.pair = new SpinBrake(this)
    if (this.pair instanceof SpinBrake && this.despin) this.strokes.afterCouple = true
    if (moving || manipulatingEquipment || this.standard || this.hold || this.station || roll)
      this.strokes.afterCouple = false
    if (this.pair instanceof Pivot || this.pair instanceof Barrel || this.pair instanceof Arrest) {
      if (this.noPropellant) this.pair = null
    } else {
      if (!supportsRoll(this)) this.pair = null
      else if (roll && !this.pair && (!this.motion || sequence) && eligible)
        this.pair = new Roll(this)
      if (
        !this.pair &&
        eligible &&
        this.src.name === 'zeong' &&
        (roll || ((!this.motion || this.steering) && angle > 10 * rad)) &&
        (!this.triedPivot ||
          this.triedPivot.boost !== this.boost ||
          this.triedPivot.roll !== roll ||
          this.triedPivot.aim.angleTo(this.commanded) > 0.25)
      ) {
        this.triedPivot = { aim: this.commanded.clone(), boost: this.boost, roll }
        this.pair = pivotChoice(this, error, roll)
      } else if (!eligible) this.triedPivot = null
    }
    let rollShape = this.pair?.next(this, roll, control)
    if (!rollShape) this.pair = null
    if (
      !manipulatingEquipment &&
      !this.pair &&
      ((this.hold && !this.hold.settling && !this.hold.burn) ||
        (this.station && !this.station.guide)) &&
      this.H.length() / chain.mass >= 1e-5 &&
      this.articulated &&
      !this.noPropellant &&
      (!this.arrestAttempt || this.time - this.arrestAttempt > 0.5)
    ) {
      this.arrestAttempt = this.time
      this.pair = arrest(this, free)
      rollShape = this.pair?.next(this)
    }
    const soloTurn = sequence && !this.pair
    const turn = this.strokes.next(
      this,
      error,
      h,
      !this.pair && !this.passive && !this.hold && !this.station && (!this.motion || soloTurn),
      roll,
      offerSwing,
    )
    if (
      this.motion &&
      !this.pair &&
      !soloTurn &&
      this.articulated &&
      !this.standard &&
      !manipulatingEquipment
    ) {
      const tolerance = control.tolerance ?? 0.2
      // Finish the first short pulse even if the reticle is moving.
      // Allocation still checks the current camera vector and drift cone.
      const old = this.motion.burn
      const sustained =
        old &&
        old.boost === !!control.boost &&
        old.tolerance === tolerance &&
        ((roll && old.fired && old.entry.dot(this.wanted) > 0.66) ||
          (control.steering &&
            (!impulseReady || (control.mouse && !old.ready)) &&
            old.entry.dot(this.wanted) > 0.4)) &&
        !['unavailable', 'blocked'].includes(old.phase)
      // During a sweep preserve the partial manoeuvre. When the view
      // comes to rest, solve for both the final direction and the sight.
      const guided = control.steering && !roll
      const tracked =
        guided &&
        old &&
        old.boost === !!control.boost &&
        old.tolerance === tolerance &&
        !this.preparing &&
        old.track(this, control)
      const changed = guided && old && !control.mouse && old.entry.dot(this.wanted) < 0.99999
      if (tracked) this.motion.burn = tracked
      else if (
        changed ||
        (!sustained && !old?.compatible(this.wanted, !!control.boost, tolerance))
      ) {
        this.motion.burn = new Burn(this, control.target, this.wanted, !!control.boost, tolerance)
        this.motion.burn.guided = guided
        this.motion.burn.live = guided && control.mouse
      }
      this.burn = this.motion.burn
    } else {
      this.burn = this.hold?.burn || this.station?.guide?.burn || null
      if (this.motion) this.motion.burn = null
    }
    const stroke = rollShape || (!manipulatingEquipment && (this.burn?.next(this, h) || turn))
    if (this.burn?.approachRate) {
      // Use the same power arbiter and free-base integration as a turn.
      // Cancelling the hold also discards its unexecuted profile.
      e.close()
      return this.followRates(this.burn.approachRate, angle)
    }
    const goal = stroke || this.posture(error, roll)
    const axis = error.clone().normalize()
    const target = error
      .clone()
      .setLength(
        this.motion || this.station
          ? Math.min(1.05, 1.8 * angle, Math.sqrt(1.07 * braking(this.src.name, axis) * angle))
          : Math.min(1.1, 4.5 * angle, Math.sqrt(1.9 * angle)),
      )
    if (this.station) target.clampLength(0, this.station.turn)
    const belt = chain.belt
    const leftReady = !belt || (q[1] >= belt.out_min * rad && q[0] >= belt.pitch_min * rad)
    const legsReady = !belt || q[8] >= belt.hip_min * rad
    const movingLeft = Boolean(chain.throw || chain.tuck || !leftReady)
    const movingRight = Boolean(chain.change || chain.kit?.items.launcher)
    // Direct angular feedback can start before a path is selected.
    // Give the axe room to lift, even when the pilot starts a roll.
    const lifting = chain.hand === 'axe' && (q[4] < 18 * rad || q[5] < 37 * rad || q[7] < 52 * rad)
    const parkLeg = chain.kit?.transfer && chain.change
    const manipulating = (j) =>
      (j < 4 && movingLeft) ||
      (j >= 4 && j < 8 && movingRight) ||
      (j >= 14 && lifting) ||
      (parkLeg && j >= 8) ||
      (!legsReady && j === 8)
    if (
      chain.change?.waiting &&
      !this.pair &&
      leftReady &&
      legsReady &&
      q.every((x, j) => {
        if (j < 4) return true
        const tolerance = j < 8 ? 1e-8 : 0.001
        return Math.abs(x - goal[j]) < tolerance && Math.abs(dq[j]) < tolerance
      })
    )
      chain.change.waiting = false
    const movable = (j) => this.src.maxRate[j] > 0
    const mandatory = (j) =>
      this.station?.guide ||
      chain.change ||
      stroke ||
      this.passive ||
      this.despin ||
      this.standard ||
      this.returning ||
      !this.articulated ||
      manipulating(j)
    const driving = this.braking || (this.wanted.lengthSq() > 0 && !soloTurn)
    // Interrupted paths keep their reserved braking profile. Starting
    // the next swing immediately can change reflected inertia so much
    // that the last moving joint no longer stops in the available arc.
    const previous = this.segment
    const interrupted =
      previous &&
      !chain.transferring &&
      norm(dq) > 1e-6 &&
      (!stroke || norm(goal.map((x, j) => x - previous.goal[j])) > 1e-6)
    const coast =
      interrupted && coordinated(q, dq, previous.goal, this.power, h, previous.limits, true)
    const limits = stroke && (this.pair?.limits || this.burn?.limits || this.strokes.limits || true)
    const fixed = this.pair && norm(dq) < 1e-8 && norm(q.map((x, j) => x - goal[j])) < 1e-11
    const zero = fixed && q.map(() => 0)
    const resting = fixed && { rates: zero, lo: zero, hi: zero, residual: V() }
    const { rates, residual, lo, hi, sync } =
      coast ||
      resting ||
      shapeResponse(
        this.src,
        q,
        dq,
        model,
        goal,
        target.clone().sub(free),
        mandatory,
        movable,
        h,
        driving,
        this.power,
        limits,
      )
    this.coordinated = !!sync
    this.segment = coast ? previous : sync ? { goal, limits } : null
    const pairRoll = !!roll || (angle > 1e-7 && Math.abs(error.x) > 0.9999 * angle)
    const blend = driving ? 0.48 : pairRoll ? 0.5 : 0
    residual.lerp(target.clone().multiplyScalar(0.9).sub(free), blend)
    if (this.standard && !driving) residual.copy(free).negate()
    if (this.station) residual.clampLength(0, this.station.authority)
    const torque = residual.applyMatrix3(model.locked).multiplyScalar(4.5)
    const desired = this.demand
    if (this.passive) torque.setScalar(0)
    if (coast || manipulatingEquipment) e.close()
    else if (this.pair) this.pair.allocate(this, h)
    else if (this.station?.guide && !this.burn) e.close()
    else if (this.hold?.settling && !this.noPropellant && free.length() > 1e-5) {
      const brake = free.clone().applyMatrix3(model.locked).multiplyScalar(-5)
      e.prepare(model, V(), brake, V(), h)
      e.couple(model, brake)
    } else if (this.steering) {
      e.close()
      e.prepare(model, desired, V(), intent, h)
    } else if (this.noPropellant || this.passive || soloTurn) e.close()
    else if (this.burn) this.burn.allocate(this, h)
    else {
      e.prepare(model, desired, torque, intent, h)
      if (this.station) this.station.allocate(this, model, desired, torque, intent, free, !!roll)
      else if (this.motion && !this.articulated) e.solve(model, desired, torque, 3.5, !!roll)
      else if ((pairRoll || !this.articulated || free.length() > 1e-6) && !this.standard)
        e.couple(model, torque)
      else e.close()
    }
    this.assistance = null
    const correction =
      !this.hold &&
      !this.pair &&
      !this.station &&
      !this.standard &&
      !this.passive &&
      !coast &&
      !this.noPropellant &&
      this.deviation.active &&
      !chain.change &&
      !chain.throw &&
      !chain.tuck &&
      (!this.motion ||
        (this.burn?.ready &&
          this.burn.fired &&
          (control.roll || control.turning || free.length() > 0.0001)))
    if (correction && !this.motion) e.close()
    this.translation =
      this.pair instanceof Pivot || this.pair instanceof Barrel
        ? this.pair.base
        : this.motion && !this.pair
          ? e.ports.map((b) => b.force)
          : null
    if (correction && !this.articulated) assist(this, control, h, free, rates, error)
    if (model !== chain) e.geometry(chain)
    return { rates, angle, lo, hi }
  }
  step(control, h = dt) {
    const { R, H, w, chain, q, dq, manifold: e } = this
    const { rates, lo, hi } = this.plan(control, h)
    this.response.begin(this, !!control.boost, control.tolerance ?? 0.2)
    const pending = this.burn?.selection || this.burn?.fit || this.burn?.turn
    const choice = this.burn
      ? !pending && this.burn.available && this.burn.decision
      : this.pair?.decision || this.turnChoice
    if (
      choice &&
      !this.station &&
      (!this.hold || (this.automatic && choice.task === 'brake')) &&
      choice !== this.lastDecision &&
      (choice !== this.lastTurn || choice !== this.turnChoice)
    ) {
      const candidates = this.burn?.ranking || this.pair?.ranking || this.turnRanking || []
      this.selections.push({
        time_s: this.counter * dt,
        motion_source: motionSource(choice),
        choice,
        candidates,
        weights: this.src.weights ?? null,
      })
      this.lastDecision = choice
      if (choice === this.turnChoice) this.lastTurn = choice
    }
    enforceStops(this.src, q, dq, rates, lo, hi, h)
    this.power.limit(this, rates, h, lo, hi)
    let retest = false
    const vmid = rates.map((v, j) => 0.5 * (v + dq[j]))
    const qmid = q.map((a, i) => a + (h * (3 * dq[i] + rates[i])) / 8)
    const midR = increment(R.clone(), w, h / 2)
    if (
      this.motion &&
      this.articulated &&
      !this.preparing &&
      this.burn?.phase === 'swing' &&
      !this.pair &&
      this.coordinated
    ) {
      chain.pose(qmid, vmid, h / 2)
      e.geometry(chain)
      if (this.burn.early(this, midR)) {
        retest = true
        this.translation = e.ports.map((b) => b.force)
        this.power.scale = 1
      }
    }
    if (this.steering && !this.pair) {
      chain.pose(qmid, vmid, h / 2)
      e.geometry(chain)
      const axis = this.wanted.clone().applyQuaternion(midR.clone().invert())
      const tol = control.boost ? (control.tolerance ?? 0.2) : 0.025
      const drive = authority(e, chain, V(), null, 0, axis, tol)
      if (drive && e.command(chain, drive.values)) {
        e.throttle(e.ceiling)
        retest = true
        this.translation = e.ports.map((b) => b.force)
        this.power.scale = 1
      }
    }
    // A preparation turn may use registered jets. None of its thrust
    // is exempt from the shared turn budget as requested translation.
    if (this.preparing) this.translation = null
    const allocated = e.ports.map((b) => b.force)
    // A moving leg or a payload can cross a previously free ray. Reject
    // the entire command before accounting any impulse for this valve.
    if (e.clearance && e.ports.some((p) => p.force)) {
      chain.pose(
        q.map((a, j) => a + h * vmid[j]),
        rates,
        h,
      )
      e.verifyPose(chain)
    }
    chain.pose(qmid, vmid, h / 2)
    // Integrate the wrench at the actual mid-step mass centre; the same
    // throttle and surface direction determine translation and rotation.
    e.verifyPose(chain)
    if (!this.station && !this.hold) {
      const base = this.translation,
        ref = this.deviation.reference
      if (base && e.ports.some((b, j) => base[j] && b.blocked)) {
        e.close()
        this.translation = null
      } else {
        const delta = V()
        for (const [i, b] of e.ports.entries()) {
          const f = base ? base[i] * this.power.scale : 0
          ref.addScaledVector(b.f, f)
          delta.addScaledVector(b.f, b.force - f)
        }
        ref.applyQuaternion(midR).divideScalar(chain.mass)
        delta.applyQuaternion(midR).divideScalar(chain.mass)
        const cone =
          this.motion &&
          !this.preparing &&
          this.articulated &&
          control.boost &&
          !this.burn?.fallback &&
          !this.finishingPulse
        const current = this.pulse?.current
        const committed = current?.compensated && !current.stopped
        const k = this.deviation.scale(
          delta,
          h,
          cone ? this.wanted : null,
          control.tolerance ?? 0.2,
          committed,
        )
        if (k < 1) {
          if (this.deviation.active) this.deviation.active.limited++
          for (const [i, b] of e.ports.entries()) {
            const f = base ? base[i] * this.power.scale : 0
            b.force = k * b.force + (1 - k) * f
          }
        }
      }
    }
    if (retest || e.ports.some((b, i) => allocated[i] !== b.force)) {
      chain.pose(q, dq)
      e.geometry(chain)
      const reduced = this.power.retest(this, rates, h)
      this.deviation.reference.multiplyScalar(reduced)
      chain.pose(qmid, vmid, h / 2)
      e.geometry(chain)
    }
    this.power.record(this.dq, rates, h)
    e.sum(h)
    const torque = this.spin.copy(e.moment)
    const force = this.applied.copy(e.net)
    const impulse = torque.applyQuaternion(midR).multiplyScalar(h)
    const a = this.force.copy(force).applyQuaternion(midR).divideScalar(chain.mass)
    this.xyz.addScaledVector(this.velocity, h).addScaledVector(a, 0.5 * h * h)
    this.velocity.addScaledVector(a, h)
    if (this.motion) this.motion.applied.addScaledVector(this.wanted, h * a.dot(this.wanted))
    if (this.station && this.fixedPorts && !e.total && (dq.some(Boolean) || rates.some(Boolean))) {
      coastAttitude(this, rates, h)
    } else {
      const hmid = H.clone().addScaledVector(impulse, 0.5).applyQuaternion(midR.clone().invert())
      increment(R, chain.spinFromMomentum(hmid, vmid), h)
    }
    H.add(impulse)
    for (let i = 0; i < q.length; i++) q[i] += vmid[i] * h
    this.dq = rates
    chain.pose(q, rates, h)
    this.counter++
    this.time += h
    w.copy(chain.spinFromMomentum(H.clone().applyQuaternion(R.clone().invert()), rates))
    chain.advance(this, h)
    this.station?.observe(this, h)
    if (this.returning) {
      const rest = this.home.slice()
      if (chain.shouldered || chain.belt || chain.tuck) chain.command(rest)
      if (
        !chain.change &&
        !chain.throw &&
        norm(q.map((v, i) => v - rest[i])) < 0.2 * rad &&
        norm(rates) < 0.6 * rad
      )
        this.returning = false
    }
    e.geometry(chain)
    this.peakRate = Math.max(this.peakRate, w.length())
    this.turnError = logarithm(R, this.commanded).length()
    this.accumulatedError += this.turnError ** 2 * h
    this.rms = Math.sqrt(this.accumulatedError / this.time)
    this.impulse += e.total * h
    const b = this.noPropellant
    if (b) {
      const path = b.x.clone().addScaledVector(b.v, this.time - b.t)
      b.dx = Math.max(b.dx, this.xyz.distanceTo(path))
      b.dv = Math.max(b.dv, this.velocity.distanceTo(b.v))
      b.dh = Math.max(b.dh, this.H.distanceTo(b.H))
      if (e.total || b.dv || b.dh || Math.abs(b.mass - chain.mass) > 1e-6)
        throw Error('纯 AMBAC 守恒检查失败')
    }
    if (this.wanted.lengthSq() && !this.preparing) this.translationNs += e.total * h
    else this.attitudeNs += e.total * h
    this.unmet = this.demand.distanceTo(e.net) / this.model.mass
    this.deviation.sample(this, h)
    this.response.sample(this)
  }
}
