// Simultaneous forward acceleration and roll about a principal axis.
// In a given posture both valve vectors have the *same* net force and
// opposite moments. Their midpoint is the movement-only command.
import { Vector3 } from 'three'
import { clamp, rad } from './mechanics.js'
import { fastRoll, rollRate } from './rotation.js'
import { Equipped } from './equipment.js'
import { pathLimits } from './power.js'
import { criteria, loss } from './loss.js'
import library from './barrels.json' with { type: 'json' }

const V = (...a) => new Vector3(...a)
const norm = (a) => Math.max(...a.map(Math.abs))
const distance = (a, b) => norm(a.map((x, i) => x - b[i]))
const sum = (a) => a.reduce((s, x) => s + x, 0)
const blend = (a, b, t) => a.map((x, i) => (1 - t) * x + t * b[i])
export function canBarrel(p) {
  const c = p.chain
  return (
    library[p.src.name] &&
    p.articulated &&
    !p.noPropellant &&
    c.kit &&
    c.hand === c.kit.order[0] &&
    !c.loose &&
    !c.throw &&
    !c.change &&
    !p.standard
  )
}
export function barrelChoice(p, direction) {
  if (!canBarrel(p) || !p.motion || !direction || p.chain !== p.model || p.H.length() > 1e-5)
    return null
  const bank = library[p.src.name]
  if (bank.urdf !== p.src.urdfHash) throw Error('滚转动作与装配记录不匹配')
  const home = p.src.q0.slice()
  p.chain.command(home)
  if (
    distance(p.q, home) > 0.0001 ||
    norm(p.dq) > 0.0001 ||
    p.wanted.dot(V(1, 0, 0).applyQuaternion(p.R)) < 0.99999
  )
    return null
  const options = []
  for (const g of bank.poses) {
    const rate = Math.sqrt(2 * 45 * rad * g.alpha)
    const slew = rate / g.alpha
    const duration = Math.max(slew, 1 / g.acc)
    const flow = sum(g.flows[direction === 1 ? 0 : 1])
    const cost = loss(p.calibration, p.model.mass, {
      angle: g.peak,
      positive: g.positive_J,
      impulse: flow * duration,
      seconds: g.time + duration,
      onset: g.time,
    })
    cost.gain_m_s = Math.max(0, criteria.horizon_s - g.time) * g.acc
    if (p.boost) {
      cost.objective = 'gain'
      cost.score = -cost.gain_m_s
    }
    options.push({ g, cost: { task: 'barrel', sample: g.sample, ...cost } })
  }
  const winner = options.reduce((a, b) => (b.cost.score < a.cost.score ? b : a))
  const result = new Barrel(p, winner.g)
  result.ranking = options.map((v) => v.cost)
  result.decision = { ...winner.cost, eligible: options.length }
  p.turnChoice = result.decision
  return result
}
export class Barrel {
  constructor(p, g) {
    this.g = g
    this.path = g.path
    this.home = p.q.slice()
    this.index = 0
    this.axis = V(...g.axis)
    this.entry = p.wanted.clone()
    this.phase = 'deploy'
    this.scratch = new Equipped(p.src)
    this.fire = false
  }
  retreat(p) {
    // The stowed axe clears the shin along the deployed segments. A
    // straight interpolation to the launcher pose can cut through it.
    if (this.phase !== 'return') {
      this.phase = 'return'
      this.limits = null
      this.returnIndex = Math.min(this.index, this.path.length - 1)
    }
    while (this.returnIndex >= 0) {
      const q = this.returnIndex ? this.path[this.returnIndex - 1] : this.home
      if (distance(p.q, q) > 1e-10 || norm(p.dq) > 1e-7) {
        this.limits ??= pathLimits(p.calibration, this.scratch, p.q, q)
        return q
      }
      this.returnIndex--
      this.limits = null
    }
    return null
  }
  next(p, roll, control) {
    this.base = null
    this.fire = false
    const forward = p.motion && p.wanted.dot(this.entry) > 0.999
    const spin = p.H.length() / p.chain.mass > 1e-5
    if (this.phase === 'return' || p.chain.change?.waiting) return this.retreat(p)
    if (p.passive && !p.stabilizing && !p.standard) {
      this.phase = 'coast'
      return p.q.slice()
    }
    this.braking = !forward && (p.station || control.stabilize)
    if (!canBarrel(p) || (!forward && (!this.braking || !spin))) return this.retreat(p)
    this.side = forward ? roll : 0
    if (!this.side && this.index < this.path.length) return this.retreat(p)
    while (this.index < this.path.length) {
      const q = this.path[this.index]
      if (distance(p.q, q) > 1e-10 || norm(p.dq) > 1e-7) {
        this.phase = 'deploy'
        this.limits ??= pathLimits(p.calibration, this.scratch, p.q, q)
        return q
      }
      this.index++
      this.limits = null
    }
    this.fire = true
    return this.path.at(-1)
  }
  allocate(p, h) {
    const e = p.manifold,
      c = p.model
    e.close()
    e.position(c, this.g.servo, h)
    if (!this.fire) return
    if (
      e.ports.some(
        (b, i) =>
          this.g.flows.some((a) => a[i] > 0) &&
          (b.blocked === 'slewing' || b.servo.distanceTo(b.demand) > 1e-8),
      )
    ) {
      this.phase = 'slew'
      return
    }
    const goal = this.side * (p.fastSight ? fastRoll : p.boost ? rollRate : 30) * rad
    const throttle = this.braking
      ? Math.min(1, Math.abs(p.w.dot(this.axis)) / (h * this.g.alpha * e.ceiling))
      : 1
    const fraction = clamp(
      (goal - p.w.dot(this.axis)) / (h * this.g.alpha * e.ceiling * Math.max(throttle, 1e-8)),
      -1,
      1,
    )
    const [a, b] = this.g.flows
    const raw = blend(a, b, 0.5 - 0.5 * fraction).map((x) => x * throttle)
    const scale = e.command(c, raw)
    if (!scale) {
      this.phase = 'blocked'
      return
    }
    e.throttle(e.ceiling)
    this.base = blend(a, b, 0.5).map((x) => x * throttle * scale * e.ceiling)
    this.phase = this.side ? 'power' : this.braking ? 'braking' : 'burn'
  }
}
