// After a mass release, a velocity-only brake can leave (or even
// increase) spin. Only for an explicit stop or position mark: find a
// posture with angular braking authority on both sides of every axis.
// The accompanying impulse is measured and must subsequently be removed.
import { Vector3 } from 'three'
import { Rehearsal } from './stroke.js'
import { project } from './range_guards.js'
import { authority } from './wrench.js'
import { Engines } from './engines.js'
import { pathLimits } from './power.js'
import { loss } from './loss.js'
import { rad } from './mechanics.js'
import library from './recipes.json' with { type: 'json' }

const V = (...a) => new Vector3(...a)
const norm = (a) => Math.max(...a.map(Math.abs))
const gap = (a, b) => norm(a.map((x, j) => x - b[j]))
const sum = (a) => a.reduce((s, v) => s + v, 0)

export function arrest(p, free) {
  if (!p.articulated || p.noPropellant || p.chain.change || p.chain.throw || p.chain.tuck)
    return null
  const book = library[p.src.name]
  if (!book || book.urdf !== p.src.urdfHash) return null
  const r = new Rehearsal(p, p.R),
    c = r.chain,
    e = new Engines(p.calibration)
  let best,
    count = 0
  const momentum = free.clone().applyMatrix3(p.model.locked)
  for (const g of Object.values(book.poses).flat()) {
    const q = project(c, g.path.at(-1).slice(), r.lo, r.hi)
    c.pose(q)
    e.position(c, g.servo, 5)
    e.position(c, g.servo, 5)
    let margin = Infinity
    for (let i = 0; i < 6 && margin; i++) {
      const axis = V().setComponent(i >> 1, i % 2 ? 1 : -1)
      const sign = authority(e, c, axis, null, Infinity)
      margin = Math.min(margin, sign?.alpha || 0)
    }
    if (margin < 1e-4) continue
    const w = momentum.clone().applyMatrix3(c.inverse)
    const a = authority(e, c, w.clone().normalize().negate(), null, Infinity)
    if (!a) continue
    const limits = pathLimits(p.calibration, c, p.q, q)
    const step = limits?.estimate() || { time: 0, positive_J: 0 }
    const turn = w.length() * (0.8 / a.alpha + 0.2 / margin)
    const seconds = step.time + turn
    const impulse = (sum(a.values) + a.force.length() * c.mass) * turn
    const score = loss(
      p.calibration,
      c.mass,
      {
        angle: (w.length() * (step.time + 0.5 * turn)) / rad,
        impulse,
        positive: step.positive_J,
        seconds,
      },
      p.boost,
    )
    count++
    if (!best || score.score < best.score.score)
      best = { q, limits, score, servo: g.servo, sample: g.sample }
  }
  if (!best) return null
  p.turnChoice = { task: 'arrest', eligible: count, sample: best.sample, ...best.score }
  return new Arrest(best)
}

export class Arrest {
  constructor(best) {
    Object.assign(this, best)
    this.phase = 'braking'
    this.fire = false
  }
  next(p) {
    this.fire = false
    if (
      (!p.stabilizing && !p.station) ||
      p.chain.change ||
      p.chain.throw ||
      p.H.length() / p.chain.mass < 1e-6
    )
      return null
    if (this.phase === 'braking') {
      if (norm(p.dq) > 0.00001) return p.q.slice()
      this.phase = 'deploy'
    }
    if (gap(p.q, this.q) < 1e-9 && norm(p.dq) < 1e-7) this.fire = true
    return this.q
  }
  allocate(p, h) {
    const e = p.manifold,
      c = p.model
    e.close()
    e.position(c, this.servo, h)
    if (!this.fire || e.ports.some((b) => b.servo.distanceTo(b.demand) > 1e-8)) return
    this.phase = 'brakingSpin'
    const rate = p.w.length()
    if (rate < 1e-10) return
    const axis = p.w.clone().normalize().negate()
    const full = authority(e, c, axis, null, Infinity)
    if (!full) {
      this.phase = 'unavailable'
      return
    }
    const gain = Math.min(1, rate / (h * full.alpha))
    if (
      !e.command(
        c,
        full.values.map((v) => v * gain),
      )
    )
      this.phase = 'blocked'
  }
}
