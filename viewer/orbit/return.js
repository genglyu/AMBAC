// Two balanced burns with an inertial coast. The first removes incoming
// speed and starts the return. While coasting we can turn the useful
// nozzle direction around, then brake at the measured stopping distance.
import { Burn } from './burn.js'

const lead = { rx78: 15, zaku: 18, ball: 36, zeong: 35, oggo: 42 }
// Coast time to turn into the second burn. The shorter estimates are
// specific to continuous paths on the fixed-port craft. They set the
// requested return speed only. Re-evaluate braking distance every tick.
const routedLead = { ball: 16, oggo: 20 }
export class Return {
  constructor(position) {
    this.position = position.clone()
    this.phase = 'approach'
    this.pass = 0
    this.rejected = new Set()
    this.burn = null
  }
  canRoute(p, direction) {
    const v = p.velocity.length()
    return (
      routedLead[p.src.name] &&
      v > 0.005 &&
      p.velocity.clone().addScaledVector(direction, v).length() <= 1e-8
    )
  }
  decide(p, direction) {
    const r = this.position.clone().sub(p.xyz)
    const v = p.velocity.length()
    if (this.burn && ['blocked', 'unavailable'].includes(this.burn.phase)) {
      if (this.burn.sample) this.rejected.add(this.burn.sample)
      else this.retryAt = p.time + 0.5
      this.burn = null
    }
    if (this.retryAt) {
      if (p.time < this.retryAt) return
      this.retryAt = null
      this.rejected.clear()
    }
    if (this.finished) {
      this.rejected.clear()
      this.burn = null
      this.finished = false
      this.phase = this.phase === 'approach' ? 'catch' : 'approach'
      this.pass++
    }
    if (this.phase === 'coast' && r.length() < 0.18 && v < 0.001) return
    if (p.chain.change || p.chain.throw || p.chain.tuck) {
      this.burn = null
      this.phase = 'approach'
      return
    }
    if (!this.burn) {
      if (v < 0.0005 && r.length() < 0.18) {
        this.phase = 'coast'
        return
      }
      if (this.phase === 'coast') this.phase = 'approach'
      const target = p.velocity.clone().negate()
      if (this.phase === 'approach') target.addScaledVector(r, 1 / lead[p.src.name])
      if (target.length() < 1e-7) {
        this.phase = 'catch'
        target.copy(p.velocity).negate()
      }
      if (target.length() < 1e-10) return
      this.burn = new Burn(p, p.R, target.normalize(), true, 0.04, true)
      this.routed = false
      this.burn.dock = this
      this.burn.excluded = this.rejected
    }
    direction.copy(this.burn.entry)
  }
  scale(p, net, h, limit = 1) {
    const n = net.clone().normalize()
    const a = net.length() / p.chain.mass
    const gap = this.position.clone().sub(p.xyz).dot(n)
    const speed = p.velocity.dot(n)
    let goal = 0
    if (this.phase === 'approach') {
      // Signed gap at zero speed, then choose a return speed allowing
      // for the turnaround and both finite-duration burns.
      const L = Math.max(0, gap + (speed * speed) / (2 * a))
      const T = this.routed ? routedLead[p.src.name] : lead[p.src.name]
      const c = 0.5 / a + 0.5 / Math.min(a, 1)
      goal = (2 * L) / (T + Math.sqrt(T * T + 4 * c * L))
    } else if (speed < 0 && -gap > (speed * speed) / (2 * a) - 0.5 * speed * h) {
      return 0
    }
    const fraction = (goal - speed) / (a * h)
    // Keep the rated braking distance as a conservative reference. The
    // last measured velocity error caps even a fully charged pulse.
    if (fraction <= limit) this.finished = true
    return Math.min(limit, Math.max(0, fraction))
  }
}
