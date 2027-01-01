// Render between the last two fixed steps. The renderer owns its own
// forward kinematics. No interpolated input ever reaches a controller.
import { Equipped } from './equipment.js'
import { Engines } from './engines.js'
import { dt } from './mechanics.js'

export class Display {
  capture(p) {
    const c = p.chain
    if (this.pilot !== p) {
      this.pilot = p
      this.q = p.q.slice()
      this.xyz = p.xyz.clone()
      this.R = p.R.clone()
      this.units = p.manifold.ports.map((b) => b.unit.clone())
      this.frame = {
        xyz: p.xyz.clone(),
        R: p.R.clone(),
        q: p.q.slice(),
        chain: new Equipped(p.src, !!c.kit),
        manifold: new Engines(p.src, false),
      }
    }
    this.tick = p.counter
    this.xyz.copy(p.xyz)
    this.R.copy(p.R)
    this.dq = p.dq
    for (let j = 0; j < this.q.length; j++) this.q[j] = p.q[j]
    for (const [i, b] of p.manifold.ports.entries()) this.units[i].copy(b.unit)
    this.hand = c.hand
    this.elapsed = c.change?.elapsed
    this.loose = !!c.loose
    if (c.loose) {
      this.x = c.loose.x.clone()
      this.rotation = c.loose.R.clone()
    }
  }
  sample(p, t) {
    const c = p.chain
    if (
      t >= 1 ||
      this.pilot !== p ||
      this.tick + 1 !== p.counter ||
      c.hand !== this.hand ||
      !!c.loose !== this.loose
    )
      return p
    const frame = this.frame,
      { chain, manifold, q } = frame
    frame.time = p.time - (1 - t) * dt
    frame.velocity = p.velocity
    frame.R.copy(this.R).slerp(p.R, t)
    frame.xyz.copy(this.xyz).lerp(p.xyz, t)
    // Recover the physical ramp, including a turnaround inside a tick.
    const rates = this.dq.map((v, i) => v + t * (p.dq[i] - v))
    for (let j = 0; j < q.length; j++) q[j] = this.q[j] + 0.5 * t * dt * (this.dq[j] + rates[j])
    chain.hand = c.hand
    chain.change = c.change && {
      ...c.change,
      elapsed: (1 - t) * (this.elapsed ?? 0) + t * c.change.elapsed,
    }
    chain.loose = c.loose && {
      x: this.x.clone().lerp(c.loose.x, t),
      R: this.rotation.clone().slerp(c.loose.R, t),
    }
    chain.pose(q, rates)
    for (const [i, b] of manifold.ports.entries()) {
      const active = p.manifold.ports[i]
      b.unit.copy(this.units[i]).lerp(active.unit, t).normalize()
      b.force = active.force
      b.blocked = active.blocked
    }
    manifold.geometry(chain)
    return frame
  }
}
