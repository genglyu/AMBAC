// Oppose the sole banks by bending the knees and rotating the hips.
// Each direction has its own measured moment axis, since an equipped
// vehicle is asymmetric. Verify the actual net force before firing.
import { Vector3 } from 'three'
import { logarithm, fastRoll, rollRate } from './rotation.js'
import { Engines } from './engines.js'
import { Rehearsal } from './stroke.js'
import { loss, profile } from './loss.js'
import { Equipped } from './equipment.js'
import { pathLimits } from './power.js'
import { dt, rad } from './mechanics.js'
import couples from './couples.json' with { type: 'json' }

const ballArms = [16.67, 0.033, 5.1745, 16.67, 0.033, 5.1745].map((x) => x * rad)
const max = (a) => Math.max(...a.map(Math.abs))
const delta = (a, b) => max(a.map((x, j) => x - b[j]))
const V = (...a) => new Vector3(...a)
export function supportsRoll(p) {
  const c = p.chain
  return (
    p.articulated &&
    !p.noPropellant &&
    (p.src.name === 'ball' || couples[p.src.name]) &&
    (p.src.name === 'ball' ||
      (c.kit && c.hand === c.kit.order[0] && !c.loose && !c.throw && !c.change))
  )
}

export class Roll {
  constructor(p) {
    const src = p.calibration,
      c = p.chain
    this.ball = src.name === 'ball'
    const bank = couples[src.name]
    if (!this.ball && bank?.urdf !== src.urdfHash) throw Error('滚转姿势与当前装配不符')
    this.scratch = new Equipped(src).pose(p.q)
    const ready = (this.home = src.q0.slice())
    c.command(ready)
    this.ready = delta(ready, p.q) < 0.001
    this.poses = {}
    this.axes = {}
    const [lo, hi] = src.motors.urdf_bounds_rad
    for (const side of [-1, 1]) {
      const q = this.ball ? ballArms.slice() : bank.roll[side].q.slice()
      if (q.length !== lo.length || q.some((x, j) => !(x >= lo[j] && x <= hi[j])))
        throw Error('滚转动作超过关节行程')
      this.poses[side] = q
      this.axes[side] = this.ball ? V(1, 0, 0) : V(...bank.roll[side].axis).normalize()
    }
    this.axis = this.axes[1]
    this.flows = p.manifold.ports.map((b) => (b.name.startsWith('sole') ? b.cap : 0))
    this.phase = 'deploy'
    this.side = 0
    this.target = null
    this.limits = null
  }
  // Q/E requests a continuing rate, not a rest-to-rest slew. Compare
  // the next 45 degrees of roll. Include deployment, the measured
  // direction of both opposed banks, and time coasting at the chosen
  // rate after the acceleration pulse. The servo measures spin afresh.
  choose(p, side) {
    const q = this.poses[side],
      src = p.calibration
    const r = new Rehearsal(p, p.commanded)
    const rotation = logarithm(p.R, r.move(p.R.clone(), p.q, q, 10))
    const remaining = Math.max(0.01, 45 * rad - rotation.x * side)
    const angle =
      Math.hypot(rotation.y, rotation.z) / rad + 45 * Math.hypot(this.axis.y, this.axis.z)
    const c = r.chain.pose(q)
    const e = new Engines(src)
    e.geometry(c)
    if (this.ball) e.couple(c, V(side * 1e6, 0, 0))
    else if (!e.command(c, this.flows)) return
    e.sum(0)
    const alpha = e.moment.clone().applyMatrix3(c.inverse).dot(this.axis) * side
    if (alpha <= 1e-7 || e.net.length() > 1e-8) return
    const base = pathLimits(src, c, p.q, q)
    if (!base) return
    const ranking = []
    for (const pace of p.boost ? [1] : [1, 0.78, 0.58]) {
      const prep = base.timed(pace, dt)
      const cap = Math.sqrt(2 * remaining * alpha)
      const goal = p.fastSight ? fastRoll : rollRate
      for (const rate of [goal, 30, 18, 12]) {
        const speed = Math.min(cap, rate * rad)
        if (rate < goal && speed === cap) continue
        const burn = speed / alpha
        const seconds =
          prep.time +
          0.5 * (p.manifold.activeBurst?.duration(burn, prep.time) ?? burn) +
          remaining / speed
        const cost = loss(
          src,
          c.mass,
          { angle, positive: prep.positive_J, impulse: e.total * burn, seconds },
          p.boost,
        )
        ranking.push({ task: 'roll', sample: ranking.length, pace, rate_deg_s: rate, ...cost })
      }
    }
    this.ranking = ranking
    this.decision = {
      ...ranking.reduce((a, b) => (b.score < a.score ? b : a)),
      eligible: ranking.length,
    }
  }
  next(p, input, control) {
    const axis = this.axis.clone().applyQuaternion(p.R)
    const spin = p.H.dot(axis)
    const active =
      input && (!p.motion || p.motion.turning) && !p.station && !control.stabilize && !p.standard
    this.fire = false
    if (!active && p.passive && !control.stabilize && !p.standard) {
      this.phase = 'coast'
      this.target = null
      return p.q.slice()
    }
    const steady = Math.abs(spin) < 0.02 * rad * p.chain.locked.elements[0]
    const braking = !active && !steady && (!p.standard || control.stabilize)
    if (!active && (!braking || this.phase === 'return')) {
      if (delta(p.q, this.home) < 1e-7 && max(p.dq) < 1e-6) return null
      this.phase = 'return'
      return this.move(p, this.home)
    }
    const side = active ? input : -Math.sign(spin)
    const q = this.poses[side]
    this.side = side
    this.axis = this.axes[side]
    if (active && (this.sign !== side || this.fast !== p.boost)) {
      this.decision = null
      if (this.ready && max(p.dq) < 1e-6 && p.H.length() / p.chain.mass < 1e-6) this.choose(p, side)
      this.sign = side
      this.fast = p.boost
    }
    this.rate = active
      ? (this.decision?.rate_deg_s ?? (p.fastSight ? fastRoll : control.boost ? rollRate : 30)) *
        rad *
        side
      : 0
    if (!this.ready) {
      if (delta(p.q, this.home) > 1e-7 || max(p.dq) > 1e-6) return this.move(p, this.home)
      this.ready = true
    }
    if (delta(q, p.q) > 1e-11 || max(p.dq) > 1e-8) {
      this.phase = braking ? 'reverse' : 'deploy'
      return this.move(p, q)
    }
    this.fire = true
    this.phase = braking ? 'braking' : 'power'
    return q
  }
  move(p, q) {
    if (this.target !== q) {
      if (max(p.dq) > 1e-6) return p.q.slice()
      this.target = q
      const pace = this.rate && q === this.poses[this.sign] ? this.decision?.pace : 1
      this.limits = profile(pathLimits(p.calibration, this.scratch, p.q, q), pace)
    }
    return q
  }
  allocate(p, h) {
    const e = p.manifold
    e.close()
    if (!this.fire) return
    if (this.ball) e.couple(p.chain, V(this.side * 1e6, 0, 0))
    else if (!e.command(p.chain, this.flows)) {
      this.phase = 'blocked'
      return
    }
    const net = V(),
      moment = V()
    for (const b of e.ports) {
      net.addScaledVector(b.f, b.force)
      moment.addScaledVector(b.arm, b.force)
    }
    // For a given angular momentum the rotational velocity is I^-1 H.
    const inverse = p.chain.inverse
    const current = p.H.clone().applyQuaternion(p.R.clone().invert()).applyMatrix3(inverse)
    const available = moment.applyMatrix3(inverse).dot(this.axis)
    const command = this.rate
      ? this.rate - current.dot(this.axis)
      : -p.H.dot(this.axis.clone().applyQuaternion(p.R)) / p.chain.locked.elements[0]
    if (net.length() > 1e-9 || available * this.side < 1e-8 || command * this.side <= 0) {
      e.close()
      return
    }
    e.throttle(Math.min(e.ceiling, command / (available * h)))
  }
}
