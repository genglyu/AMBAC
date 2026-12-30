// The part of the attitude parallel to the desired acceleration does
// not affect braking. Solve only for the two transverse errors. Always
// finish at a measured zero-moment thrust configuration.
import { Vector3 } from 'three'
import { Rehearsal } from './stroke.js'
import { project } from './range_guards.js'
import { propose } from './translation.js'

const peak = (a) => Math.max(...a.map(Math.abs))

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
