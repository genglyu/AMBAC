// Solve for a complete finite stroke before driving a joint into a stop.
// Integrate the angular connection on the planned line in shape space.
// The task is only three-dimensional, even with twenty powered joints.
import { dt, rad, clamp } from './mechanics.js'
import { Rehearsal } from './stroke.js'
import { logarithm } from './rotation.js'
import { project } from './range_guards.js'
import { propose } from './translation.js'
import { pathLimits } from './power.js'
import { loss, profile } from './loss.js'

const max = (x) => Math.max(...x.map(Math.abs))
function direct(r, weights) {
  const { lo, hi, chain, q, start, goal } = r
  const next = q.slice()
  const cols = []
  const d = 1e-4
  for (let j = 0; j < q.length; j++)
    if (hi[j] - lo[j] > 1e-8) cols.push({ v: next, j, low: lo[j], high: hi[j], weight: weights[j] })
  const predict = (n) => logarithm(r.move(start.clone(), q, next, n), goal)
  let err = logarithm(start, goal)
  for (let t = 0; t < 8; t++) {
    const smooth = t < 3 ? 0.0001 : 2e-6
    const n = t < 3 ? 3 : 5
    const before = err.length()
    if (t > 2 && before < 0.08 * rad) break
    if (t > 4 && before > 5 * rad) return null
    const approx = predict(n)
    for (const c of cols) {
      const { j, weight } = c
      const a = next[j]
      next[j] = a + d
      c.d = predict(n)
        .sub(approx)
        .multiplyScalar(weight / d)
        .toArray()
      next[j] = a
      c.x = 0
      c.low = (lo[j] - a) / weight
      c.high = (hi[j] - a) / weight
      c.v = c.step ??= q.map(() => 0)
    }
    propose(cols, err.toArray(), [1, 1, 1], smooth, 0.9)
    const saved = next.slice()
    for (const c of cols) next[c.j] += c.weight * c.v[c.j]
    project(chain, next, lo, hi)
    for (let line = 0; line < 4; line++) {
      err = predict(12)
      if (err.length() < before) break
      if (line === 3) return null
      for (let j = 0; j < q.length; j++) next[j] = (next[j] + saved[j]) / 2
    }
  }
  if (err.length() > 0.2 * rad) return null
  const last = predict(36)
  return last.length() < 0.25 * rad ? next : null
}
function excess(r, q, axis) {
  let angle = 0
  for (const t of [0.25, 0.5, 0.75, 1]) {
    const x = r.q.map((v, j) => v + (q[j] - v) * t)
    const d = logarithm(r.start, r.move(r.start.clone(), r.q, x, 6))
    const f = clamp(d.dot(axis) / axis.lengthSq(), 0, 1)
    angle = Math.max(angle, d.addScaledVector(axis, -f).length() / rad)
  }
  return angle
}
function shapes(r, accel) {
  const weights = r.q.map(() => 1)
  const active = accel.filter((a) => a > 0)
  const typical = active.reduce((a, v) => a + v, 0) / active.length
  const initial = logarithm(r.start, r.goal)
  const paths = []
  for (const w of [
    weights,
    accel.map((a) => clamp(Math.sqrt(a / typical), 0.35, 2.25)),
    accel.map((a) => clamp(a / typical, 0.15, 3.5)),
  ]) {
    const q = direct(r, w)
    if (!q || paths.some((x) => max(q.map((v, j) => v - x.q[j])) < 1e-4)) continue
    const limits = pathLimits(r.src, r.chain, r.q, q)
    if (!limits) continue
    paths.push({ q, limits, angle: excess(r, q, initial) })
  }
  return paths
}
export function swingOptions(p, goal = p.commanded) {
  // Only the identical initial state of a comparison shares the geometric
  // fit. Each pilot prices, selects and integrates its own motion.
  const cache = p.counter === 0 ? p.firstTarget : null
  const accel = Array.from(p.power.maxAccel)
  const key =
    cache &&
    JSON.stringify(['swing', p.q, p.R.toArray(), goal.toArray(), accel, p.chain.hand, p.chain.mass])
  let paths = cache?.get(key)
  if (!paths) {
    paths = shapes(new Rehearsal(p, goal), accel)
    cache?.set(key, paths)
  }
  const choices = []
  for (const { q, limits, angle } of paths) {
    for (const pace of p.boost ? [1] : [1, 0.78, 0.58]) {
      const { settle, positive_J } = limits.timed(pace, dt)
      const cost = loss(
        p.calibration,
        p.model.mass,
        { angle, positive: positive_J, impulse: 0, seconds: settle },
        p.boost,
      )
      choices.push({
        q: q.slice(),
        limits: profile({ ...limits }, pace),
        decision: { task: 'swing', pace, sample: choices.length, ...cost },
      })
    }
  }
  return choices.sort((a, b) => a.decision.score - b.decision.score)
}

// A user may steer during a stroke. Discard remaining waypoints on
// a new goal. The common joint servo keeps its normal stopping reserve.
export function offerSwing(p, error) {
  const controller = p.strokes
  if (
    !p.articulated ||
    p.standard ||
    p.returning ||
    p.chain.change ||
    p.chain.throw ||
    p.chain.tuck ||
    p.H.length() / p.chain.mass > 1e-6 ||
    controller.search ||
    controller.path ||
    error.length() < 0.55 * rad ||
    max(p.dq) > 1e-5
  )
    return
  const prev = controller.offered
  if (
    prev &&
    prev.goal.angleTo(p.commanded) < 0.006 &&
    prev.R.angleTo(p.R) < 0.002 &&
    prev.boost === p.boost &&
    max(prev.q.map((a, i) => a - p.q[i])) < 0.01
  )
    return
  controller.offered = { R: p.R.clone(), q: p.q.slice(), goal: p.commanded.clone(), boost: p.boost }
  const picks = swingOptions(p)
  if (!picks.length) return
  const b = picks[0]
  applySwing(p, b)
  p.turnChoice = { ...b.decision, eligible: picks.length }
  p.turnRanking = picks.map((x) => x.decision)
}

export function applySwing(p, b) {
  const controller = p.strokes
  controller.goal = p.commanded.clone()
  controller.roll = 0
  controller.fast = p.boost
  controller.path = [b.q]
  controller.limits = b.limits
  controller.pace = b.decision.pace
  controller.timer = 0
  controller.applied++
}
