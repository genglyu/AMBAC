// Six-axis free flight. No independent position actuator. The only
// external impulses here are the non-negative, measured outlet loads.
import { Vector3 } from 'three'
import { clamp, dt, rad } from './mechanics.js'
import { Attitude as Quaternion, increment, logarithm } from './rotation.js'
import { Engines } from './engines.js'
import { Station } from './station.js'
import { Equipped } from './equipment.js'

const V = (...v) => new Vector3(...v),
  Q = () => new Quaternion()
const norm = (a) => Math.max(0, ...a.map(Math.abs))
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
  // pitch of Ball or Oggo needs the small reverse bank and the wheel.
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

function bounds(src, q, dq, h, chain) {
  const armLimits = chain.transferring && chain.kit.transfer.limits
  let hip = -Infinity,
    knee = Infinity
  const planes = chain.kit?.transfer.envelope.hip
  if (planes) {
    const x = q[14] - stoppingDistance(-dq[14], src.maxAccel[14], h)
    const y = q[17] + stoppingDistance(dq[17], src.maxAccel[17], h)
    for (const [a, b] of planes) {
      const slack = x - a * y - b * rad
      hip = Math.max(hip, x - slack * 0.5)
      knee = Math.min(knee, y + (slack * 0.5) / a)
    }
  }
  const belt = chain.belt
  const lo = [],
    hi = []
  for (let j = 0; j < q.length; j++) {
    const max = src.maxRate[j],
      a = src.maxAccel[j],
      b = a * h
    if (!max || !a) {
      lo.push(0)
      hi.push(0)
      continue
    }
    // Trapezoidal integration, with a full braking reserve at either stop.
    const speed = (d) => {
      const budget = Math.max(0, d / h)
      const n = Math.floor((Math.sqrt(1 + (8 * budget) / b) - 1) / 2)
      return budget / (1 + n) + 0.5 * n * b
    }
    const arm = armLimits && j >= 4 && j < 8
    let lower = arm ? armLimits[0][j - 4] : src.bounds[0][j]
    let upper = arm ? armLimits[1][j - 4] : src.bounds[1][j]
    if (j === 14) lower = Math.max(lower, hip)
    if (j === 17) upper = Math.min(upper, knee)
    // Keep the downward pointing rifle outside the right shin when
    // the forearm counter-rotates during a main-engine burn.
    if (chain.hand === 'rifle' && !chain.change) {
      if (j === 5) lower = Math.max(lower, 14 * rad)
      if (j === 6) lower = Math.max(lower, 0)
    }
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
    const upperRate = Math.min(max, dq[j] + b, speed(upper - q[j] - 0.5 * h * dq[j]))
    lo.push(Math.min(upperRate, Math.max(-max, dq[j] - b, -speed(q[j] - lower + 0.5 * h * dq[j]))))
    hi.push(upperRate)
  }
  return { lo, hi }
}

function shapeResponse(src, q, dq, c, goal, need, locked, act, h, driving) {
  const motion = c.transferring ? c.path(h) : null
  const { lo, hi } = bounds(src, q, dq, h, c)
  const rest = goal.map((a, j) => {
    if (motion && j >= 4 && j < 8) return motion.rates[j - 4]
    const d = a - q[j]
    const gain =
      c.change?.waiting && (j >= 14 || (j >= 4 && j < 8)) ? 23 : driving || locked(j) ? 5.5 : 2.5
    const v = Math.min(gain * Math.abs(d), 0.88 * Math.sqrt(2 * src.maxAccel[j] * Math.abs(d)))
    return driving
      ? Math.sign(d) * Math.min(v, src.maxRate[j])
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
  return { rates: out, residual: err }
}

function changeWheel(p, moment, h) {
  const d = V()
  for (let j = 0; j < 3; j++) {
    const cap = p.src.wheel[j],
      limit = p.src.wheelTorque[j] * h,
      from = p.wheel.getComponent(j)
    d.setComponent(
      j,
      clamp(
        -moment.getComponent(j) * h,
        Math.max(-limit, -cap - from),
        Math.min(limit, cap - from),
      ),
    )
  }
  return d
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
    this.manifold = new Engines(src, clearance)
    this.manifold.geometry(this.chain)
    this.drive = V(...driveAxis[src.name]).normalize()
    this.station = null
    this.home = src.q0.slice()
    this.returning = false
    this.standard = false
    this.exchangeCoast = null
    this.xyz = V()
    this.velocity = V()
    this.R = Q()
    this.H = V()
    this.w = V()
    this.wheel = V()
    this.counter = 0
    this.time = 0
    this.wheelUse = 0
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
    this.braking = false
    this.unmet = 0
    this.peakWheel = 0
    this.lastGoal = this.q.slice()
  }
  relax(target, local) {
    this.home = this.src.rest.slice()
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
  navigation({ target, local, boost, position }, free) {
    const a = rated[this.src.name]
    this.braking = Boolean(position)
    if (!position) this.station = null
    const world = this.wanted.setScalar(0)
    let acceleration = 0
    if (position) {
      if (!this.station || !this.station.position.equals(position)) {
        this.station = new Station(this, position)
        if (this.velocity.length() > 0.005) {
          this.resume()
          this.returning = false
        }
      }
      acceleration = this.station.approach(this, a, world, free)
      this.motion = null
    } else if (local.lengthSq()) {
      const m = this.motion
      // Use the commanded direction in the vehicle frame at the start
      // of each input. Tilting to expose a bank must not chase itself.
      if (!m || !m.input.equals(local)) {
        const ray = local.clone().normalize().applyQuaternion(this.R)
        this.motion = {
          input: local.clone(),
          relative: ray.applyQuaternion(target.clone().invert()),
          entry: this.velocity.clone(),
        }
      }
      world.copy(this.motion.relative).applyQuaternion(target)
      acceleration = a * (boost ? 1 : 0.52)
    } else this.motion = null
    const steer = world.clone()
    if (this.motion) {
      const drift = this.velocity.clone().sub(this.motion.entry)
      drift.addScaledVector(world, -drift.dot(world))
      steer.add(drift.multiplyScalar(-1.08 / a).clampLength(0, 0.72)).normalize()
    }
    if (position) {
      if (acceleration > 0) this.commanded.copy(reference(this.R, this.drive, steer))
      else this.commanded.copy(target)
    } else this.commanded.copy(acceleration > 0 ? reference(target, this.drive, steer) : target)
    const body = steer.applyQuaternion(this.R.clone().invert())
    const dot = this.drive.dot(body)
    const factor = this.station ? this.station.scale(dot) : clamp((dot - 0.64) / 0.33, 0, 1)
    this.demand.copy(body).multiplyScalar(acceleration * factor * this.model.mass)
    return body
  }
  posture(error, roll) {
    const chain = this.chain
    const goal = this.station && !this.standard ? this.src.q0.slice() : this.home.slice()
    const legs = goal.length === 20
    if (legs && !this.returning && !this.standard && this.articulated) {
      if (this.wanted.lengthSq() > 0) for (let j = 8; j < 20; j++) goal[j] = this.src.q0[j]
      // With no shoulder valves, a Zaku can reorient its soles and use
      // differential foot thrust. All limb movements cost angular momentum.
      if (this.src.name === 'zaku') {
        const turn = clamp(error.x * 2.2 + roll * 0.4, -1, 1)
        goal[12] += turn * 10 * rad
        goal[18] -= turn * 10 * rad
        goal[13] -= Math.abs(turn) * 16 * rad
        goal[19] -= Math.abs(turn) * 16 * rad
      }
    }
    if (this.articulated) this.station?.posture(goal)
    chain.command(goal)
    this.lastGoal = goal
    return goal
  }
  coastThroughExchange(control, driving, angle) {
    // A quiet exchange is an internal motion. Firing one-sided outlets
    // against each direction reversal builds an avoidable velocity error.
    // Give the wheel and free limbs the first attempt at recovery.
    const work = this.chain.change
    if (driving || control.roll || this.chain.throw) {
      this.exchangeCoast = null
      return false
    }
    if (this.exchangeCoast && this.exchangeCoast.target.angleTo(control.target) > 1e-6) {
      this.exchangeCoast = null
      return false
    }
    if (
      work &&
      work.elapsed === 0 &&
      !this.exchangeCoast &&
      Math.max(angle, this.w.length()) < 0.5 * rad
    )
      this.exchangeCoast = { target: control.target.clone(), last: this.time }
    const coast = this.exchangeCoast
    if (!coast) return false
    if (work) coast.last = this.time
    else if (this.time - coast.last >= 4) {
      this.exchangeCoast = null
      return false
    }
    return true
  }
  plan(control, h) {
    const { q, dq, chain, model, manifold: e } = this
    if (this.standard) {
      if (!this.settleAt)
        this.settleAt = { target: control.target.clone(), local: control.local.clone() }
      else if (
        this.settleAt.target.angleTo(control.target) > 1e-6 ||
        !this.settleAt.local.equals(control.local)
      )
        this.resume()
    }
    if (model !== chain) model.pose(q, dq)
    chain.avoidPlate(this)
    // Infer the angular rate at fixed joint angles from current readings.
    // In a probe this uses only the controller's estimated mass distribution.
    const free = this.w.clone()
    for (let j = 0; j < q.length; j++) free.addScaledVector(model.parts[j + 1].response, -dq[j])
    const intent = this.navigation(control, free)
    const error = logarithm(this.R, this.commanded),
      angle = error.length()
    const roll = control.roll || 0
    const goal = this.posture(error, roll)
    const axis = error.clone().normalize()
    const target = error
      .clone()
      .setLength(
        Math.min(1.05, 1.8 * angle, Math.sqrt(1.07 * braking(this.src.name, axis) * angle)),
      )
    if (this.station) target.clampLength(0, this.station.turn)
    if (
      this.standard &&
      this.returning &&
      q.length === 20 &&
      this.time - this.restRequest < 2.6 &&
      free.length() > 0.16 * rad
    ) {
      // Keep leverage for removing residual spin until the final ankle
      // extension. A perfectly flat pair of soles has almost no yaw moment.
      for (let j = 8; j < 20; j++) goal[j] = this.src.q0[j]
    }
    const belt = chain.belt
    const leftReady = !belt || (q[1] >= belt.out_min * rad && q[0] >= belt.pitch_min * rad)
    const legsReady = !belt || q[8] >= belt.hip_min * rad
    const movingLeft = Boolean(chain.throw || chain.tuck || !leftReady)
    const movingRight = Boolean(chain.change || chain.kit?.items.launcher)
    const parkLeg = chain.kit?.transfer && chain.change
    const manipulating = (j) =>
      (j < 4 && movingLeft) ||
      (j >= 4 && j < 8 && movingRight) ||
      (parkLeg && j >= 14) ||
      (!legsReady && j === 8)
    if (
      chain.change?.waiting &&
      leftReady &&
      legsReady &&
      q.every((x, j) => {
        if ((j < 4 || j >= 8) && j < 14) return true
        const tolerance = j < 8 ? 1e-8 : 0.001
        return Math.abs(x - goal[j]) < tolerance && Math.abs(dq[j]) < tolerance
      })
    )
      chain.change.waiting = false
    const movable = (j) => this.src.maxRate[j] > 0
    const mandatory = (j) => this.standard || this.returning || !this.articulated || manipulating(j)
    const driving = this.braking || this.wanted.lengthSq() > 0
    const { rates, residual } = shapeResponse(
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
    )
    // Both the body and the remaining motion of the limbs must be braked.
    const blend = driving
      ? 0.38
      : this.src.name === 'zeong'
        ? 0.09
        : this.src.name === 'oggo' || this.src.name === 'ball'
          ? 0.2
          : 0.32 * clamp(1 - angle / (3 * rad), 0, 1)
    residual.lerp(target.clone().multiplyScalar(0.85).sub(free), blend)
    if (this.standard && !driving) {
      // A return stroke counter-rotates the hull. Do not accumulate a
      // large external spin fighting that temporary internal momentum.
      residual.copy(free).negate()
    }
    if (this.station) residual.clampLength(0, this.station.authority)
    const torque = residual.applyMatrix3(model.locked).multiplyScalar(3.55)
    const dw = changeWheel(this, torque, h)
    torque.addScaledVector(dw, 1 / h)
    if (this.coastThroughExchange(control, driving, angle)) torque.setScalar(0)
    const desired = this.demand
    e.prepare(model, desired, torque, intent, h)
    if (this.station) this.station.allocate(this, model, desired, torque, intent, free, !!roll)
    else e.solve(model, desired, torque, driving ? 2.1 : 1.5, !!roll)
    if (model !== chain) e.geometry(chain)
    return { rates, dw, angle }
  }
  step(control, h = dt) {
    const { R, H, w, wheel, chain, q, dq, manifold: e } = this
    const { rates, dw } = this.plan(control, h)
    const vmid = rates.map((v, j) => 0.5 * (v + dq[j]))
    const qmid = q.map((a, i) => a + (h * (3 * dq[i] + rates[i])) / 8)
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
    const midR = increment(R.clone(), w, h / 2)
    // Integrate the wrench at the actual mid-step mass centre; the same
    // throttle and surface direction determine translation and rotation.
    e.verifyPose(chain)
    e.sum(h)
    const torque = this.spin.copy(e.moment)
    const force = this.applied.copy(e.net)
    const impulse = torque.applyQuaternion(midR).multiplyScalar(h)
    const hmid = H.clone().addScaledVector(impulse, 0.5).applyQuaternion(midR.clone().invert())
    const midW = chain.omega(hmid, wheel.clone().addScaledVector(dw, 0.5), vmid)
    const a = this.force.copy(force).applyQuaternion(midR).divideScalar(chain.mass)
    this.xyz.addScaledVector(this.velocity, h).addScaledVector(a, 0.5 * h * h)
    this.velocity.addScaledVector(a, h)
    increment(R, midW, h)
    H.add(impulse)
    wheel.add(dw)
    this.wheelUse = Math.max(...wheel.toArray().map((v, i) => Math.abs(v) / this.src.wheel[i]))
    this.peakWheel = Math.max(this.peakWheel, this.wheelUse)
    for (let i = 0; i < q.length; i++) q[i] += vmid[i] * h
    this.dq = rates
    chain.pose(q, rates, h)
    this.counter++
    this.time += h
    w.copy(chain.omega(H.clone().applyQuaternion(R.clone().invert()), wheel, rates))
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
    if (this.wanted.lengthSq()) this.translationNs += e.total * h
    else this.attitudeNs += e.total * h
    this.unmet = this.demand.distanceTo(e.net) / this.model.mass
  }
}
