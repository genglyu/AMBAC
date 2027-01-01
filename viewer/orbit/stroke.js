// A free joint stroke can run out of travel. Search for a different way
// to reload the limbs and a second stroke, integrating total momentum.
// These forecasts never set body pose or velocity on the real pilot.
import { Vector3 } from 'three'
import { pathLimits } from './power.js'
import { profile, loss } from './loss.js'
import { axeCarry, guard, project } from './range_guards.js'
import { Equipped } from './equipment.js'
import { EquipmentSweep } from './interference.js'
import { spinTracking } from './deviation.js'
import { dt, rad, clamp } from './mechanics.js'
import { increment, logarithm } from './rotation.js'
const V = () => new Vector3()
const norm = (x) => Math.max(0, ...x.map(Math.abs))

function box(src, c, q) {
  const [lo, hi] = src.bounds.map((v) => v.slice())
  for (let j = 0; j < q.length; j++) if (!src.maxRate[j]) lo[j] = hi[j] = q[j]
  if (c.kit?.items.launcher)
    for (let j = 4; j < 8; j++) lo[j] = hi[j] = c.hand === 'axe' ? axeCarry[j - 4] : q[j]
  c.constraints = guard(c, lo, hi)
  if (c.tuck) {
    const stowed = q.slice()
    c.command(stowed)
    for (let j = 0; j < 4; j++) lo[j] = hi[j] = stowed[j]
  }
  if (c.belt) {
    lo[8] = c.belt.hip_min * rad
    lo[0] = c.belt.pitch_min * rad
    lo[1] = c.belt.out_min * rad
  }
  return [lo, hi]
}

export class Rehearsal {
  constructor(p, goal) {
    this.start = p.R.clone()
    this.goal = goal.clone()
    const c = p.model
    this.src = p.calibration
    this.q = p.q.slice()
    this.fast = !!p.boost
    this.mass = c.mass
    this.home = this.src.q0
    this.chain = new Equipped(this.src, !!c.kit)
    this.equipmentClearance = c.kit && p.manifold?.clearance
    this.chain.hand = c.hand
    this.chain.loose = c.loose
    this.chain.tuck = c.tuck
    const [lo, hi] = box(this.src, this.chain, this.q)
    this.lo = lo
    this.hi = hi
    this.angle = logarithm(this.start, goal).length()
    this.best = null
    this.seed = (536281 + p.counter * 13) >>> 0
    this.count = 0
  }
  random() {
    this.seed = (Math.imul(1664525, this.seed) + 1013904223) >>> 0
    return this.seed / 4294967296
  }
  // Midpoint quadrature of the local connection along a shape segment.
  move(R, a, b, n = 3) {
    const pose = a.slice(),
      drive = V()
    for (let k = 0; k < n; k++) {
      for (let j = 0; j < a.length; j++) pose[j] = a[j] + ((b[j] - a[j]) * (k + 0.5)) / n
      const c = this.chain.pose(pose)
      drive.setScalar(0)
      for (let j = 0; j < a.length; j++) drive.addScaledVector(c.parts[j + 1].response, b[j] - a[j])
      increment(R, drive, 1 / n)
    }
    return R
  }
  predict(path) {
    return path.reduce(
      (R, a, i) => this.move(R, i ? path[i - 1] : this.q, a, 7),
      this.start.clone(),
    )
  }
  measure(path, n = this.fixedEnd ? 10 : 5) {
    const R = this.start.clone(),
      trace = []
    for (let i = 0; i < path.length; i++) {
      this.move(R, i ? path[i - 1] : this.q, path[i], n)
      trace.push(logarithm(R, this.goal))
    }
    return trace
  }
  // Stay near a direct turn where the shape change allows it. A small,
  // soft cost on off-axis excursions leaves the second-order rotations
  // of a closed shape cycle available to the solver.
  *refine() {
    const { lo, hi, chain } = this
    const path = this.best.path
    const initial = logarithm(this.start, this.goal)
    const epsilon = 1e-4
    let trace = this.measure(path)
    const n = path.length,
      last = n - 1
    const maxIter = this.q.length > 6 ? 10 : 8
    for (let iter = 0; iter < maxIter; iter++) {
      const cols = []
      const weight = iter < maxIter - 3 ? 0.028 : iter === maxIter - 3 ? 0.0005 : 0
      const diff = (t) => t.map((x, k) => x.clone().addScaledVector(initial, -(last - k) / n))
      const loss = (t) => t.reduce((a, e, k) => a + (k === last ? 1 : weight) * e.lengthSq(), 0)
      const fine = !this.fixedEnd && iter >= maxIter - 3
      const base = fine ? this.measure(path) : trace
      if (fine) trace = this.measure(path, 20)
      const residual = diff(trace)
      if (!weight && trace[last].length() < 0.00035) break
      for (const q of this.fixedEnd ? path.slice(0, -1) : path)
        for (let j = 0; j < q.length; j++) {
          if (hi[j] === lo[j]) continue
          const x = q[j]
          q[j] = x + epsilon
          const d = this.measure(path).map((e, k) => e.sub(base[k]).divideScalar(-epsilon))
          q[j] = x
          cols.push({ q, j, x, d })
          if (cols.length % 5 === 0) yield
        }
      const slack = residual.map((x) => x.clone())
      const lambda = iter < maxIter - 3 ? 0.00024 : 0.00008
      for (let pass = 0; pass < 8; pass++)
        for (let i = 0; i < cols.length; i++) {
          const { q, j, x, d } = cols[pass % 2 ? cols.length - i - 1 : i]
          let num = lambda * (x - q[j]),
            den = lambda
          for (let k = 0; k < n; k++) {
            const w = k === last ? 1 : weight
            num += d[k].dot(slack[k]) * w
            den += d[k].lengthSq() * w
          }
          const v = clamp(q[j] + num / den, Math.max(x - 0.5, lo[j]), Math.min(x + 0.5, hi[j]))
          for (let k = 0; k < n; k++) slack[k].addScaledVector(d[k], q[j] - v)
          q[j] = v
        }
      for (const q of path) project(chain, q, lo, hi)
      for (let step = 0; step < 4; step++) {
        const next = this.measure(path, fine ? 20 : undefined)
        if (loss(diff(next)) < loss(residual)) {
          trace = next
          break
        }
        for (const { q, j, x } of cols) q[j] = step === 3 ? x : (q[j] + x) / 2
      }
    }
    return trace[last].length()
  }
  tryStroke() {
    const { lo, hi, q, start, goal, chain, best, home } = this
    const trial = this.count++
    const sigma = this.random() * 0.75 + 0.25
    const a = q.map((v, j) => {
      if (trial === 0) return home[j]
      const r = hi[j] - lo[j]
      if (best && trial > 12 && trial % 4)
        return best.path[0][j] + r * (this.random() - 0.5) * (trial % 3 ? 0.3 : 0.95)
      return home[j] + r * (this.random() - 0.5) * 2 * sigma
    })
    if (trial < 10)
      for (let j = 0; j < q.length; j++) a[j] = q[j] + ((a[j] - q[j]) * (trial + 1)) / 10
    project(chain, a, lo, hi)
    const path = []
    const R = start.clone()
    let interim = 0
    if (trial > 3 && ((best?.path.length === 3 && trial % 12 !== 8) || trial % 4 === 0)) {
      const via = project(
        chain,
        q.map((v, j) => {
          const r = hi[j] - lo[j]
          if (best && trial > 12 && trial % 4) {
            a[j] = clamp(
              best.path[1][j] + r * (this.random() - 0.5) * (trial % 3 ? 0.3 : 0.95),
              lo[j],
              hi[j],
            )
            return best.path[0][j] + r * (this.random() - 0.5) * (trial % 3 ? 0.3 : 0.95)
          }
          return home[j] + r * (this.random() - 0.5) * 2 * sigma
        }),
        lo,
        hi,
      )
      project(chain, a, lo, hi)
      this.move(R, q, via)
      path.push(via)
      interim = logarithm(R, goal).length()
      this.move(R, via, a)
    } else this.move(R, q, a)
    interim = Math.max(interim, logarithm(R, goal).length())
    const b = a.slice()
    let err = logarithm(R, goal)
    for (let iter = 0; iter < 4; iter++) {
      chain.pose(b)
      for (let pass = 0; pass < 4; pass++) {
        for (let k = 0; k < q.length; k++) {
          const j = pass % 2 ? k : q.length - k - 1,
            dir = chain.parts[j + 1].response
          const u = clamp(b[j] + dir.dot(err) / (dir.lengthSq() + 0.004), lo[j], hi[j])
          err.addScaledVector(dir, b[j] - u)
          b[j] = u
        }
      }
      project(chain, b, lo, hi)
      err = logarithm(this.move(R.clone(), a, b), goal)
      if (err.length() < 0.002) break
    }
    const excursion = norm(a.map((x, j) => x - q[j])) + norm(b.map((x, j) => x - a[j]))
    const score =
      err.length() +
      Math.min(0.085, 0.28 * this.angle) * Math.max(0, interim - 0.9 * this.angle) +
      0.00055 * excursion
    const candidate = { path: [...path, a, b], score, expected: err.length(), interim }
    if (!best || best.score > score) this.best = candidate
    if (path.length) {
      const group = trial % 4 ? 1 : 0
      this.visits ??= []
      if (!this.visits[group] || this.visits[group].score > score) this.visits[group] = candidate
    }
  }
  *polish() {
    const sweep = this.equipmentClearance && new EquipmentSweep(this.equipmentClearance)
    const choices = [this.best]
    for (const c of this.visits || []) if (c && !choices.includes(c)) choices.push(c)
    const routes = []
    for (const c of choices) {
      this.best = c
      c.remaining = yield* this.refine()
      // A braking posture may leave little travel for the next turn.
      // Add a second candidate with room to unload the legs, then let
      // the optimizer move that intermediate point as well. The extra
      // motion still has to pass the equipment sweep and normal pricing.
      if (this.reacquire && !c.extended && c.remaining > 2 * rad) {
        const via = project(this.chain, this.home.slice(), this.lo, this.hi)
        choices.push({ extended: true, path: [via, ...c.path.map((q) => q.slice())] })
      } else if (c.extended && c.remaining > 0.18 * rad) {
        c.remaining = yield* this.refine()
      }
      if (sweep && !(yield* sweep.clearPath(this.chain, this.q, c.path, this.afterCouple ? 20 : 1)))
        continue
      const state = this.start.clone()
      const initial = logarithm(this.start, this.goal)
      let angle = 0
      // Only excess travel away from the requested rotation is a cost.
      for (const [i, goal] of c.path.entries()) {
        const origin = i ? c.path[i - 1] : this.q
        for (let t = 1; t <= 8; t++) {
          const point = (s) => origin.map((v, j) => v + ((goal[j] - v) * s) / 8)
          this.move(state, point(t - 1), point(t), 2)
          const e = logarithm(this.start, state)
          const along = clamp(e.dot(initial) / Math.max(initial.lengthSq(), 1e-16), 0, 1)
          angle = Math.max(angle, e.addScaledVector(initial, -along).length() / rad)
        }
      }
      const segments = c.path
        .map((q, i) => pathLimits(this.src, this.chain, i ? c.path[i - 1] : this.q, q))
        .filter(Boolean)
      for (const pace of this.fast ? [1] : [1, 0.78, 0.58]) {
        let seconds = 0,
          positive = 0
        for (const part of segments) {
          const predicted = part.timed(pace, dt)
          seconds += part === segments.at(-1) ? predicted.settle : predicted.time
          positive += predicted.positive_J
        }
        const leg_s = seconds
        if (c.remaining > 0.5 * rad) {
          // Forecast unfinished turns at the projected angular progress
          // per second. This is a duration estimate, never an angle tax.
          const factor = this.angle / Math.max(this.angle * 0.1, this.angle - c.remaining)
          seconds *= factor
          positive *= factor
        }
        const cost = loss(
          this.src,
          this.mass,
          {
            angle,
            positive,
            impulse: 0,
            seconds,
          },
          this.fast,
        )
        routes.push({
          ...c,
          pace,
          decision: {
            task: 'stroke',
            pace,
            leg_s,
            left_deg: c.remaining / rad,
            ...(c.extended ? { extended: true } : {}),
            ...cost,
          },
        })
      }
      // More exploration can cost longer than the resulting move.
      if (c.remaining < 0.18 * rad && angle < 9) break
    }
    if (!routes.length) return Infinity
    const min = Math.min(...routes.map((c) => c.remaining))
    const pool = routes.filter((c) => c.remaining <= Math.max(0.17 * rad, min + 0.035 * rad))
    const preferred = pool.reduce((a, b) => (b.decision.score < a.decision.score ? b : a))
    preferred.decision.eligible = pool.length
    preferred.decision.tested = routes.length
    this.prices = pool.map((c) => c.decision)
    this.best = preferred
    return preferred.remaining
  }
}

// Work in small deterministic batches. Pilot still owns all velocities,
// the power arbiter and joint-stop checks throughout a rehearsal.
export class Strokes {
  constructor() {
    this.applied = 0
    this.tried = 0
    this.clean()
  }
  clean() {
    this.dwell = 0
    this.search = null
    this.path = null
    this.timer = 0
    this.limits = null
    this.goal = null
    this.waiting = false
  }
  next(p, error, h, enabled, roll, offer) {
    if (
      !enabled ||
      !p.articulated ||
      p.chain.change ||
      p.chain.throw ||
      p.chain.tuck ||
      // Residual spin can survive an exhausted brake. In that posture
      // falling back to independent joint feedback can swing the boot
      // through the shield. Keep checking the coordinated exit path,
      // without treating the predicted angle as a completed turn.
      (!this.afterCouple && p.H.length() / p.chain.mass > 1e-4 && p.freeSpin() > spinTracking) ||
      p.standard ||
      p.returning
    ) {
      this.clean()
      return null
    }
    const angle = error.length()
    if (
      this.goal &&
      (this.roll !== roll ||
        this.fast !== p.boost ||
        (!roll && this.goal.angleTo(p.commanded) > 0.14))
    ) {
      this.clean()
    }
    // A braking couple can end outside the usual equipment envelope.
    // Start the next turn with a checked, coordinated path instead of
    // sweeping an arm and a foot independently across one another.
    if (this.afterCouple && !roll && angle >= 0.48 * rad) this.waiting = true
    else if (!roll) offer(p, error)
    if (this.path) {
      this.timer += h
      const q = this.path[0]
      if (
        this.timer > 4.2 ||
        (norm(p.q.map((x, i) => x - q[i])) < 0.00001 && norm(p.dq) < 0.0001)
      ) {
        this.path.shift()
        this.timer = 0
        if (!this.path.length) {
          this.clean()
          return null
        }
      }
      if (this.timer === 0)
        this.limits = profile(
          pathLimits(p.calibration, this.search.chain, p.q, this.path[0]),
          this.pace,
        )
      return this.path[0]
    }
    if (!this.search) {
      const slow = angle > 0.48 * rad && p.w.dot(error) < angle * Math.min(0.095, angle * 0.68)
      this.dwell = slow ? this.dwell + h : 0
      if (!this.waiting && this.dwell < (p.liveAim && p.q.length > 6 ? 0.09 : 0.16)) return null
      if (angle < 0.48 * rad) {
        this.clean()
        return null
      }
      this.waiting = true
      if (norm(p.dq) > 0.06) return p.q.slice()
      this.roll = roll
      this.fast = p.boost
      this.goal = p.commanded.clone()
      this.search = new Rehearsal(p, this.goal)
      this.search.afterCouple = this.afterCouple
      this.search.reacquire = this.afterCouple && !roll && angle > 15 * rad
      // Identical attempts use the same proposal sequence. Choosing a
      // different pace must not reshuffle the next search by one clock tick.
      this.search.seed = (536281 + this.tried * 13) >>> 0
      this.tried++
    }
    const s = this.search
    if (!s.iter) {
      for (let j = 0; j < (p.liveAim ? (p.q.length > 6 ? 18 : 32) : p.q.length > 6 ? 8 : 18); j++)
        s.tryStroke()
      if (s.count >= (p.q.length > 6 ? 144 : 270)) s.iter = s.polish()
    } else {
      let next = s.iter.next()
      for (
        let j = 0;
        j < (p.liveAim ? (p.q.length > 6 ? 8 : 14) : p.q.length > 6 ? 3 : 7) && !next.done;
        j++
      )
        next = s.iter.next()
      if (!next.done) return p.q.slice()
      const b = s.best
      if (next.value < s.angle - Math.min(0.12 * rad, 0.075 * s.angle)) {
        this.pace = b.pace
        p.turnChoice = b.decision
        this.afterCouple =
          this.afterCouple && (b.remaining > 2 * rad || p.freeSpin() > spinTracking)
        p.turnRanking = s.prices
        this.path = b.path
        this.limits = profile(
          pathLimits(p.calibration, this.search.chain, p.q, this.path[0]),
          this.pace,
        )
        this.applied++
        this.timer = 0
      } else this.clean()
    }
    return p.q.slice()
  }
}
