// For the two unarmed, fixed-port craft a useful braking pose may be
// almost a right angle away. Solve for a continuous zero-impulse path
// to several measured thrust configurations before committing to one.
// The control points are seeds. Their old timings and scores never fly.
import { Vector3 } from 'three'
import pulses from './pulses.json' with { type: 'json' }
import { Rehearsal } from './stroke.js'
import { Engines } from './engines.js'
import { pathEstimate } from './power.js'
import { loss } from './loss.js'
import { propose } from './translation.js'
import { project } from './range_guards.js'
import { retime, schedule } from './tempo.js'
import { Predictor } from './pulse_model.js'
import { checkProfile } from './continuation.js'
import { Attitude, increment } from './rotation.js'
import { dt, rad } from './mechanics.js'

const gap = (a, b) => Math.max(...a.map((v, j) => Math.abs(v - b[j])))

// The zero-momentum connection is linear in shape velocity. Integrate
// one piece of the quadratic path in its own parameter, before retiming.
function bend(chain, points, i, steps) {
  const q = points[i],
    a = points[i - 1] || q,
    b = points[i + 1] || q
  const pose = q.slice(),
    v = q.slice(),
    R = new Attitude(),
    h = 1 / steps
  const w = new Vector3()
  for (let k = 0; k < steps; k++) {
    const u = (k + 0.5) * h
    for (let j = 0; j < q.length; j++) {
      const d = q[j] - a[j],
        e = b[j] - q[j]
      pose[j] = q[j] + (u - 0.5) * d + 0.5 * u * u * (e - d)
      v[j] = d + u * (e - d)
    }
    chain.pose(pose)
    w.setScalar(0)
    for (let j = 0; j < q.length; j++) w.addScaledVector(chain.parts[j + 1].response, v[j])
    increment(R, w, h)
  }
  return R
}

function orientation(r, points, n) {
  const R = r.start.clone()
  for (let j = 0; j < points.length; j++) R.multiply(bend(r.chain, points, j, n))
  return R
}

// Keep the two end shapes fixed. Each interior coordinate affects just
// three pieces. Reuse the forward orientations and backward thrust axes
// for the rest of each finite difference. Never force a particular roll
// about the requested deceleration vector.
function* align(r, points, axis, goal) {
  const { lo, hi, chain } = r,
    length = points.length,
    delta = 1e-4
  const variables = []
  for (let i = 1; i < length - 1; i++)
    for (let j = 0; j < lo.length; j++)
      if (hi[j] - lo[j] > 1e-7) variables.push({ v: points[i], i, j, low: lo[j], high: hi[j] })
  let work = 0
  for (let k = 0; k < 9; k++) {
    const n = k < 4 ? 3 : 6
    const accurate = k < 6 ? n : 20
    const prefix = [r.start.clone()],
      suffix = [],
      rotations = []
    suffix[length] = axis
    for (let j = 0; j < length; j++) {
      rotations[j] = bend(chain, points, j, n)
      prefix.push(prefix[j].clone().multiply(rotations[j]))
    }
    for (let j = length - 1; j >= 0; j--)
      suffix[j] = suffix[j + 1].clone().applyQuaternion(rotations[j])
    const initial = axis.clone().applyQuaternion(prefix[length])
    const e = (
      n === accurate
        ? initial.clone()
        : axis.clone().applyQuaternion(orientation(r, points, accurate))
    ).sub(goal)
    const error = e.lengthSq()
    if (error < 1e-10) {
      if (accurate === 20) return true
      k = 5
      continue
    }
    yield
    for (const col of variables) {
      const { v, i, j } = col
      col.x = v[j]
      v[j] += delta
      const R = prefix[i - 1].clone()
      for (let h = i - 1; h <= i + 1; h++) R.multiply(bend(chain, points, h, n))
      col.d = suffix[i + 2].clone().applyQuaternion(R).sub(initial).divideScalar(delta).toArray()
      v[j] = col.x
      work += n * 3
      if (work >= 160) {
        work = 0
        yield
      }
    }
    propose(variables, e.toArray(), [1, 1, 1], k < 4 ? 5e-5 : 1e-8, k < 4 ? 0.82 : 0.39)
    for (const q of points.slice(1, -1)) project(chain, q, lo, hi)
    for (let step = 0; step < 4; step++) {
      const R = orientation(r, points, accurate)
      if (axis.clone().applyQuaternion(R).distanceToSquared(goal) < error) break
      if (step === 3) return false
      for (const col of variables) col.v[col.j] = 0.5 * (col.x + col.v[col.j])
      yield
    }
  }
  return true
}

// All braking seeds are in nominal newtons. Recheck the installed
// ports, manifolds, plume masks and moment about the live COM.
function* endpoints(p, r, seeds, choices) {
  const src = p.calibration,
    e = new Engines(src)
  const pool = [
    ...seeds.map((g) => ({ g, path: g.path })),
    ...choices.filter((x) => x.moment < 1e-5),
  ]
  const stops = []
  for (const { g, path } of pool) {
    const q = path.at(-1)
    if (stops.some((x) => gap(x.q, q) < 0.02)) continue
    const c = r.chain.pose(q)
    e.position(c, g.servo, 5)
    if (!e.command(c, g.forces)) continue
    e.sum(0)
    if (e.moment.length() > e.net.length() * 1e-6 || e.net.length() < c.mass * 0.01) continue
    const axis = e.net.clone().normalize()
    const duration = (c.mass * p.velocity.length()) / e.net.length()
    const home = pathEstimate(src, c, q, [src.q0])
    const fromBase = axis.clone().applyQuaternion(r.move(new Attitude(), src.q0, q, 4))
    stops.push({
      q,
      axis,
      fromBase,
      duration,
      home,
      path,
      sample: g.sample,
      impulse: e.total * duration,
      forces: e.ports.map((b) => b.force),
      servo: g.servo,
    })
    yield
  }
  return stops
}

// First prune by approximate direction, joint travel and time to stop.
// The ranking here only limits the search. The flight choice uses loss()
// with both limb strokes replayed and a forecast for the braking burn.
function* shortlist(r, goal, stops) {
  const { src, start, q } = r,
    proposals = []
  const include = (points, seed, stop, reverse = false) => {
    const R = orientation(r, points, 3)
    const angle = stop.axis.clone().applyQuaternion(R).angleTo(goal)
    let travel = 0
    for (let i = 1; i < points.length; i++) travel += Math.sqrt(gap(points[i], points[i - 1]))
    const score = angle * 12 + travel * 0.163 + stop.duration * 0.7 + stop.home.time * 0.85
    proposals.push({ points, seed, stop, angle, score, reverse })
  }
  for (const t of stops) {
    include([q, ...t.path], t.sample, t)
    if (t.path.length >= 4) include([q, ...t.path.flatMap((a) => [a, a])], t.sample, t)
  }
  if (!proposals.some((x) => x.angle < 0.27 && x.points.length > 4 && x.score < 6)) {
    const initial = r.move(start.clone(), q, src.q0, 8)
    const pool = []
    for (const [i, action] of pulses[src.name].poses.entries()) {
      if (action.impulse) continue
      const last = action.flow.points.at(-1)
      const relative = increment(
        new Attitude(),
        new Vector3(...action.axis).normalize(),
        action.angle * rad,
      )
      // Time reversal at zero momentum inverts the shape rotation. Account
      // for the two joins, which depend on the current and final poses.
      for (const reverse of [false, true]) {
        const R = reverse
          ? r.move(start.clone(), q, last, 5).multiply(relative.clone().invert())
          : r.move(initial.clone().multiply(relative), last, src.q0, 4)
        const local = goal.clone().applyQuaternion(R.invert())
        const ranked = []
        for (const stop of stops) {
          const angle = stop.fromBase.angleTo(local)
          const rank =
            angle * 10 +
            stop.duration * 0.7 +
            stop.home.time * 0.8 +
            action.ticks * dt * action.flow.points.length * 0.26
          if (angle < 1.33) ranked.push({ action, stop, reverse, rank })
        }
        pool.push(...ranked.sort((a, b) => a.rank - b.rank).slice(0, 2))
      }
      if (i % 8 === 0) yield
    }
    const best = pool.sort((a, b) => a.rank - b.rank).slice(0, 40)
    for (const { action, stop, reverse } of best) {
      const path = action.flow.points
      include(
        [q, ...(reverse ? path.slice().reverse() : path), stop.q],
        action.sample,
        stop,
        reverse,
      )
      yield
    }
  }
  return proposals.sort((a, b) => a.score - b.score)
}

function eligible(p, dock) {
  const src = p.calibration
  return (
    (src.name === 'ball' || src.name === 'oggo') &&
    // On a return leg the existing position controller performs a second,
    // stricter pointing correction at the end of the projected path.
    // Use the actual free spin including the inertia of the current pose.
    (dock
      ? p.station?.guide === dock && p.freeSpin() < 1e-7
      : p.automatic && p.H.length() / p.chain.mass < 1e-8) &&
    p.articulated &&
    !p.noPropellant &&
    p.model === p.chain &&
    !src.absentLinks?.length &&
    !src.loads?.length &&
    !p.chain.kit &&
    src.ports.every((x) => x.drive === 'fixed') &&
    pulses[src.name].urdf === src.urdfHash &&
    p.dq.every((x) => Math.abs(x) < 1e-8)
  )
}

export function* brakePath(p, goal, seeds, choices, dock) {
  if (!eligible(p, dock)) return { tried: 0, results: [] }
  const r = new Rehearsal(p, p.R),
    { src } = r
  const speed = p.velocity.length()
  const stops = yield* endpoints(p, r, seeds, choices)
  if (!stops.length) return { tried: 0, results: [] }
  const list = yield* shortlist(r, goal, stops)
  const results = []
  let tried = 0
  for (const item of list) {
    if (item.points.length < 3) continue
    if (tried === 10) break
    tried++
    const { stop, points: path } = item
    // Reduce abrupt reversals before projecting onto the pointing
    // constraint. Long rotations need more of the seed's joint travel.
    const blend = path.length > 16 ? 0.3 : 0.53
    const points = path.map((q, i) =>
      !i || i === path.length - 1 || path.length <= 3
        ? q.slice()
        : q.map((x, j) => x + blend * (0.5 * (path[i - 1][j] + path[i + 1][j]) - x)),
    )
    if (!(yield* align(r, points, stop.axis, goal))) continue
    const profile = yield* retime(src, { points, forces: [] })
    if (!profile) continue
    const replay = yield* checkProfile(p, new Predictor(src), schedule(profile))
    if (!replay || gap(replay.q, stop.q) > 1e-9) continue
    const drift = stop.axis.clone().applyQuaternion(replay.R).angleTo(goal)
    if (!(drift < (dock ? 0.003 : Math.min(0.004, 0.0015 / speed)))) continue
    // The burn has zero planned moment and fixed joints. Keep the same
    // attitude reference when pricing the return. Its initial state is
    // checked again once the actual jet impulse has been delivered.
    // C requests position, not joint reset. Its second burn is selected
    // from the actual arrival pose rather than through an assumed q0.
    let home, recovery
    if (!dock) {
      const back = yield* retime(src, { points: [stop.q, src.q0], forces: [] })
      if (!back) continue
      const atRest = { R: replay.R, q: stop.q, dq: stop.q.map(() => 0) }
      home = yield* checkProfile(atRest, new Predictor(src), schedule(back), null, r.start)
      if (!home || gap(home.q, src.q0) > 1e-9) continue
      recovery = { src, timed: schedule(back), tick: 0 }
    }
    const cost = loss(
      src,
      r.mass,
      {
        angle: Math.max(replay.angle, home?.angle ?? 0),
        positive: replay.positive + (home?.positive ?? 0),
        impulse: stop.impulse,
        seconds:
          replay.seconds +
          (p.manifold.activeBurst?.duration(stop.duration, replay.seconds) ?? stop.duration) +
          (home?.seconds ?? 0),
        onset: replay.seconds,
      },
      p.boost,
    )
    results.push({
      cost,
      q: [stop.q],
      servo: stop.servo,
      forces: stop.forces,
      normal: stop.axis,
      sample: stop.sample,
      R: replay.R,
      drift: Math.tan(drift),
      profile: schedule(profile),
      recovery,
      seed: item.seed,
      reverse: item.reverse,
    })
    if (results.length >= 2) break
  }
  // The pilot may issue another command while the solver is yielding.
  if (
    !eligible(p, dock) ||
    p.calibration !== src ||
    gap(r.q, p.q) > 1e-9 ||
    r.start.angleTo(p.R) > 1e-6 ||
    p.velocity.clone().addScaledVector(goal, speed).length() > 1e-8
  )
    return { tried: 0, results: [] }
  return { tried, results }
}
