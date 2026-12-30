// Position hold uses only the physical manifold. On the bipedal rigs the
// soles and backpack point largely the same way. A late turn to chase a
// centimetre of drift can undo the entire braking burn.
import { Vector3 } from 'three'
import { clamp, rad } from './mechanics.js'
import { increment } from './rotation.js'

const V = () => new Vector3()

// Linear feedback in inverse seconds, then torque weighting and the
// fraction of throttle available for steering against the desired burn.
const rocket = { position: 0.095, velocity: 1.05, weight: 0.45, trim: 0.04 }
const pod = { position: 0.05, velocity: 0.42, weight: 0.1, trim: 0.018 }
const ball = { ...pod, position: 0.064, velocity: 0.55, weight: 0.082 }
const skirt = { ...pod, position: 0.07, velocity: 0.6 }

// Rehearse the torque-free drift of the current locked shape. The next valve solve rechecks every opening. Only the
// first part of the first interval can reach the plant.
function intercept(p, model, position, free) {
  const e = p.manifold
  const open = e.ports.filter((b) => !b.blocked && (!e.clearance || !e.clearance.blocker(b, model)))
  const R = p.R.clone()
  const H = free.clone().applyMatrix3(model.locked).add(model.extra).applyQuaternion(R)
  const omega = V()
  const spin = (rotation) =>
    omega.copy(H).applyQuaternion(rotation.clone().invert()).applyMatrix3(model.inverse)
  const span = clamp((0.9 * 2 * Math.PI) / Math.max(0.01, p.w.length()), 12, 48)
  const bins = 18,
    step = span / bins
  const sub = Math.ceil(step / 0.32),
    h = (0.5 * step) / sub
  const advance = () => {
    for (let i = 0; i < sub; i++) {
      const mid = increment(R.clone(), spin(R), h * 0.5)
      increment(R, spin(mid), h)
    }
  }
  const table = []
  for (let i = 0; i < bins; i++) {
    advance()
    for (const b of open)
      table.push({
        n: b.f.clone().applyQuaternion(R),
        remaining: 1 - (i + 0.5) / bins,
        jet: b,
        impulse: 0,
        max: (b.cap * step) / model.mass,
      })
    advance()
  }
  // Each column contributes n times its scalar delta-v to final velocity
  // and a further factor of remaining time to displacement. Scale the
  // displacement by span. Fit both residuals with non-negative commands.
  const v = p.velocity.clone().negate()
  const x = position.clone().sub(p.xyz).divideScalar(span).add(v)
  const weight = 2.1 ** 2,
    penalty = 0.046
  for (let pass = 0; pass < 12; pass++) {
    for (let j = 0; j < table.length; j++) {
      const a = table[pass % 2 ? table.length - 1 - j : j],
        t = a.remaining
      const delta = clamp(
        (v.dot(a.n) + weight * t * x.dot(a.n) - penalty * a.impulse) /
          (1 + weight * t * t + penalty),
        -a.impulse,
        a.max - a.impulse,
      )
      a.impulse += delta
      v.addScaledVector(a.n, -delta)
      x.addScaledVector(a.n, -t * delta)
    }
  }
  const request = V()
  for (const a of table.slice(0, open.length))
    request.addScaledVector(a.jet.f, (a.impulse * model.mass) / step)
  return request
}

export class Station {
  constructor(p, position) {
    this.position = position.clone()
    this.legs = p.q.length === 20
    this.gains = this.legs
      ? rocket
      : p.src.name === 'ball'
        ? ball
        : p.src.name === 'zeong'
          ? skirt
          : pod
    // The RX has two additional soles and a lateral pair at each shoulder.
    this.radius = p.src.name === 'rx78' ? 7 : 5
    this.entry = p.src.name === 'rx78' ? 0.67 : 0.38
    this.near = false
    this.next = null
    this.error = 0
    this.turn = 0
    this.authority = 0
    this.inBand = 0
    this.inside = position.distanceTo(p.xyz) <= 0.25 && p.velocity.length() <= 0.05
  }
  observe(p, h) {
    const inBand = this.position.distanceTo(p.xyz) <= 0.25 && p.velocity.length() <= 0.05
    this.inBand = inBand && this.inside ? this.inBand + h : 0
    this.inside = inBand
  }
  get held() {
    return this.inBand >= 10 - 1e-9
  }
  approach(p, rated, direction, free) {
    const offset = this.position.clone().sub(p.xyz)
    const range = offset.length(),
      v = p.velocity.length()
    // The predictive mode needs a sweeping bank. At rest an inaccessible
    // direction must first be reached using the available steering moment.
    // Remove transient joint momentum before deciding that the next
    // revolution is available. Exit if the spin dies during preparation.
    const speedWithoutLimbs = free.length()
    if (this.legs && range < this.radius && v < this.entry && speedWithoutLimbs > 0.09)
      this.near = true
    if (
      range > 2 * this.radius ||
      v > 2 * this.entry ||
      speedWithoutLimbs < 0.04 ||
      p.chain.change ||
      p.standard
    )
      this.near = false
    if (!this.near) this.next = null
    const kp = this.near ? 0.052 : this.gains.position
    const speed = Math.min(18, kp * range, Math.sqrt(0.4 * rated * range))
    const difference = offset.setLength(speed).sub(p.velocity)
    this.error = difference.length()
    this.turn = this.near ? 0 : this.legs ? 0.27 : Math.min(0.46, 0.3 + 0.14 * this.error)
    this.authority = this.legs
      ? Math.min(0.117, 0.08 * this.error + 0.00003)
      : Math.min(0.063, 0.05 * this.error)
    if (this.error < 1e-5) return 0
    direction.copy(difference).normalize()
    return Math.min(rated, this.error * (this.near ? 0.57 : this.gains.velocity))
  }
  scale(cosine) {
    return this.near || !this.legs ? 1 : clamp((cosine - 0.6) / 0.4, 0, 1)
  }
  posture(goal) {
    // Bend both hips and spread the feet slightly. This puts the sole
    // reaction axes on the opposite side of vertical from the backpack.
    if (this.near)
      for (const j of [8, 14]) {
        goal[j] = 37 * rad
        goal[j + 1] = 17 * rad
        goal[j + 3] = 10 * rad
        goal[j + 4] = 10 * rad
        goal[j + 5] = -10 * rad
      }
  }
  allocate(p, model, force, moment, intent, free, roll) {
    const e = p.manifold
    if (this.near) {
      if (!this.next || p.time > this.next.until) {
        this.next = { force: intercept(p, model, this.position, free), until: p.time + 0.25 }
      }
      e.solve(model, this.next.force, V(), 0.02)
      return
    }
    e.solve(model, force, moment, this.gains.weight, roll)
    // Steering the hull can require a burn against the direction of
    // braking. Reserve a small margin for it and taper with velocity error.
    const net = V()
    let total = 0
    for (const b of e.ports) {
      net.addScaledVector(b.f, b.force)
      total += b.force
    }
    const dot = net.normalize().dot(intent)
    const along = clamp((dot - 0.52) / (this.legs ? 0.36 : 0.38), 0, 1)
    const spin = clamp(1 - p.w.length() / (this.legs ? 0.42 : 0.32), 0, 1)
    const { trim } = this.gains
    const allowed =
      trim * ((this.legs ? 0.13 : 0.05) + spin) +
      ((this.legs ? 0.96 : 0.92) - trim) * along ** (this.legs ? 1.25 : 1.5)
    const cap = Math.min(1, (this.error * allowed * model.mass) / Math.max(1, total))
    for (const b of e.ports) b.force *= cap
  }
}
