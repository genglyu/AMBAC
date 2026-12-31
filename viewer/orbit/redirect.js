// The part of the attitude parallel to the desired acceleration does
// not affect braking. Solve only for the two transverse errors. Always
// finish at a measured zero-moment thrust configuration.
import { Vector3 } from 'three'
import { Rehearsal } from './stroke.js'
import { Attitude } from './rotation.js'
import { rad } from './mechanics.js'
import { project } from './range_guards.js'
import { propose } from './translation.js'

const peak = (a) => Math.max(...a.map(Math.abs))

// A rearward diagonal can have no useful projection on any stored
// approach. Preserve the facing constraint of S. Aim a balanced bank
// as close as possible within that cone, then solve for a different
// shape path to its unchanged terminal joint configuration.
export function* facingRoutes(p, aim, world, choices) {
  const src = p.calibration
  if (
    !['ball', 'oggo'].includes(src.name) ||
    p.model !== p.chain ||
    src.absentLinks?.length ||
    src.loads?.length ||
    p.chain.kit ||
    p.H.length() / p.chain.mass > 1e-8 ||
    p.R.angleTo(aim) > 32 * rad
  )
    return []
  const local = world.clone().applyQuaternion(aim.clone().invert())
  const ranked = choices
    .filter((x) => x.moment < 1e-6 && x.acc > 0.01)
    .map((x) => ({ x, angle: x.normal.angleTo(local) }))
    .filter((x) => x.angle < 121 * rad)
    .sort((a, b) => a.angle - b.angle)
  const used = [],
    offers = []
  for (const { x, angle } of ranked) {
    const q = x.path.at(-1)
    if (used.some((a) => peak(a.map((v, i) => v - q[i])) < 0.15)) continue
    if (used.length === 5) break
    used.push(q)
    const axis = x.normal.clone().cross(local).normalize()
    const goal = aim
      .clone()
      .multiply(new Attitude().setFromAxisAngle(axis, Math.min(angle, 31.65 * rad)))
    const r = new Rehearsal(p, goal)
    // This is a one-shot search, not a stream of repeated strokes.
    // An extra idle frame must not choose the opposite lateral drift.
    r.seed = 536281
    r.fixedEnd = true
    for (let i = 0; i < 80; i++) {
      const path = Array.from({ length: i % 2 ? 4 : 5 }, () =>
        r.lo.map((v, j) => v + (r.hi[j] - v) * r.random()),
      )
      path.push(q.slice())
      const error = r.predict(path).angleTo(goal)
      if (!r.best || r.best.error > error) r.best = { path, error }
      if (i % 4 === 3) yield
    }
    yield* r.refine()
    const path = r.best.path,
      R = p.R.clone()
    let start = p.q,
      tilt = 0
    for (const next of path) {
      // Check the facing through the swing as well as during the burn.
      let previous = start
      for (let i = 1; i <= 16; i++) {
        const pose = start.map((v, j) => v + ((next[j] - v) * i) / 16)
        r.move(R, previous, pose, 1)
        previous = pose
        tilt = Math.max(tilt, R.angleTo(aim) / rad)
      }
      start = next
    }
    if (tilt > 31.95) continue
    const force = x.normal.clone().applyQuaternion(R).multiplyScalar(x.acc)
    const along = force.dot(world),
      camera = force.clone().applyQuaternion(aim.clone().invert())
    if (along <= 0.002 || local.toArray().some((v, j) => v * camera.getComponent(j) < -1e-6))
      continue
    offers.push({
      ...x,
      g: { ...x.g, pace: 1 },
      path,
      R,
      refit: true,
      along,
      drift: force.cross(world).length() / along,
      angle: R.angleTo(aim) / rad,
      peak: tilt,
    })
  }
  // Compare costs only among similarly oriented banks. The normal
  // relative drift band becomes too wide near perpendicular thrust.
  const least = Math.min(...offers.map((x) => Math.atan(x.drift)))
  return offers.filter((x) => Math.atan(x.drift) <= least + rad)
}

function* align(r, path, axis, goal) {
  const { lo, hi, chain } = r
  const variables = []
  for (const q of path.slice(0, -1))
    for (let j = 0; j < q.length; j++)
      if (hi[j] - lo[j] > 1e-6) variables.push({ v: q, j, low: lo[j], high: hi[j] })
  const delta = 1e-4
  const predict = (n) => {
    const R = r.start.clone()
    let q = r.q
    for (const next of path) {
      r.move(R, q, next, n)
      q = next
    }
    return axis.clone().applyQuaternion(R)
  }
  for (let k = 0; k < 13; k++) {
    const n = k < 8 ? 5 : 12
    const accurate = k >= 10 ? 28 : n
    const u = predict(n)
    const e = (n === accurate ? u.clone() : predict(accurate)).sub(goal)
    const loss = e.lengthSq()
    if (loss < 1e-12) {
      if (accurate === 28) break
      k = 9
      continue
    }
    let diff = 0
    for (const c of variables) {
      const { v, j } = c
      c.x = v[j]
      v[j] += delta
      c.d = predict(n).sub(u).divideScalar(delta).toArray()
      v[j] = c.x
      if (++diff % 7 === 0) yield
    }
    propose(
      variables,
      e.toArray(),
      [1, 1, 1],
      k < 5 ? 0.00007 : k < 8 ? 0.000003 : 2e-8,
      k < 5 ? 0.7 : 0.26,
    )
    for (const q of path.slice(0, -1)) project(chain, q, lo, hi)
    for (let line = 0; line < 5; line++) {
      if (predict(accurate).distanceToSquared(goal) < loss) break
      for (const c of variables) c.v[c.j] = line === 4 ? c.x : 0.5 * (c.x + c.v[c.j])
    }
  }
}
export function* redirect(p, end, normal, direction, viaCount = 0) {
  const r = new Rehearsal(p, p.R)
  const R = r.move(p.R.clone(), r.q, end, 12)
  const err = normal.clone().applyQuaternion(R).distanceTo(direction)
  const { chain, lo, hi } = r
  const short = err < 0.03
  for (let trial = 0; trial < (short ? 56 : viaCount ? 250 : 120); trial++) {
    const path = [],
      rot = p.R.clone()
    let q = r.q,
      travel = 0
    const count = short ? 2 : viaCount ? viaCount : trial < 8 ? 1 : trial % 2 ? 2 : 3
    for (let i = 0; i <= count; i++) {
      const next =
        i === count
          ? end.slice()
          : project(
              chain,
              r.q.map((x, j) => {
                const seed = r.best?.path
                const near =
                  trial % 4 && seed?.length === count + 1 ? seed[i][j] : 0.5 * (x + end[j])
                const d = viaCount
                  ? trial % 4 === 0
                    ? 2.4
                    : 1
                  : short
                    ? Math.max(0.02, Math.sqrt(err)) * [2, 4, 7, 1][trial % 4]
                    : trial < 8
                      ? 0.04 * (trial + 1)
                      : trial % 3 === 0
                        ? 0.48
                        : 1.6
                return near + (hi[j] - lo[j]) * (r.random() - 0.5) * d
              }),
              lo,
              hi,
            )
      travel += peak(next.map((x, j) => x - q[j]))
      r.move(rot, q, next, 5)
      path.push(next)
      q = next
    }
    const score =
      normal.clone().applyQuaternion(rot).angleTo(direction) + Math.min(0.002, err * 0.03) * travel
    if (!r.best || score < r.best.score) r.best = { path, score }
    if (trial % 8 === 7) yield
  }
  yield* align(r, r.best.path, normal, direction)
  return r.best.path
}
