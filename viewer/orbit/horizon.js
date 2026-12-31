// A short impulse now, plus a feasible angular braking reserve in the
// terminal pose. Apply only the first measured tick and solve again.
import { Vector3 } from 'three'
import { maximize } from './wrench.js'
import { dt } from './mechanics.js'
import { Engines } from './engines.js'
import { sine } from './rotation.js'
const V = (...args) => new Vector3(...args)

function columns(e, c, R) {
  return e.ports.flatMap((b, i) =>
    b.blocked || e.clearance?.blocker(b, c)
      ? []
      : [
          {
            i,
            cap: b.cap / c.mass,
            hand: b.feed,
            aux: b.aux,
            f: b.f.clone().applyQuaternion(R),
            arm: b.arm.clone().applyQuaternion(R),
          },
        ],
  )
}

export function reserve(p, b) {
  const c = b.scratch.pose(b.path.at(-1)),
    e = new Engines(p.calibration)
  e.position(c, b.servo, 4)
  e.position(c, b.servo, 4)
  return columns(e, c, b.terminal)
}

export function anticipate(p, b, mid, final = false) {
  const e = p.manifold,
    c = p.chain
  const s = p.wanted
  const debt = p.H.clone().divideScalar(c.mass)
  const now = columns(e, c, mid),
    later = final ? [] : b.reserve
  const a = now.concat(later),
    n = a.length + 1
  if (n < 4) return null
  const rhs = [],
    cost = new Float64Array(n)
  const tol = b.boost ? b.tolerance : Math.min(0.015, Math.max(0.001, b.forecast))
  const reach = final ? dt : 0.046,
    brake = 0.16
  const bound = (fn, limit = 0, d = 0) => {
    const row = new Float64Array(n + 1)
    for (let i = 0; i < a.length; i++) row[i] = fn(a[i], i)
    row[n - 1] = d
    row[n] = Math.max(0, limit)
    rhs.push(row)
  }
  // A unitless auxiliary variable lets the linear program start from
  // the origin. The correction of existing angular momentum has priority.
  const scale = Math.max(1e-8, debt.length())
  bound(() => 0, 1, 1)
  cost[n - 1] = scale > 1e-7 ? 100 : 0
  for (let j = 0; j < 3; j++)
    for (const sign of [1, -1]) {
      bound(
        (u, i) => sign * u.arm.getComponent(j) * (i < now.length ? reach : brake),
        0,
        sign * debt.getComponent(j),
      )
      if (!final) {
        const cap = b.boost ? 0.035 : 0.012
        bound(
          (u, i) => (i < now.length ? sign * u.arm.getComponent(j) * reach : 0),
          cap - sign * debt.getComponent(j),
        )
      }
    }
  const u = V()
      .crossVectors(s, Math.abs(s.z) < 0.9 ? V(0, 0, 1) : V(1, 0, 0))
      .normalize(),
    v = V().crossVectors(s, u)
  for (let bank = 0; bank < (final ? 1 : 2); bank++) {
    const row = (fn, limit) => bound((p, i) => (i < now.length === (bank === 0) ? fn(p) : 0), limit)
    for (let j = 0; j < 8; j++) {
      const m = u
        .clone()
        .multiplyScalar(sine(((j + 2) * Math.PI) / 4))
        .addScaledVector(v, sine((j * Math.PI) / 4))
        .addScaledVector(s, -tol * 0.995 * sine((3 * Math.PI) / 8))
      row((p) => p.f.dot(m), 0)
    }
    row((p) => +!p.hand.startsWith('hand_'), e.src.supply / c.mass)
    row((p) => +p.aux, e.src.manifold / c.mass)
    for (const key of ['hand_l', 'hand_r'])
      if (e.src.hands[key]) row((p) => +(p.hand === key), e.src.hands[key] / c.mass)
  }
  for (const [i, p] of a.entries()) {
    bound((_, j) => +(i === j), p.cap)
    cost[i] = i < now.length ? p.f.dot(s) - 0.002 : -0.0003
  }
  const x = maximize(n, rhs, cost)
  if (!x || (!final && scale > 1e-7 && x[n - 1] < 0.9999)) return null
  const values = e.ports.map(() => 0),
    f = V(),
    m = V()
  for (const [j, col] of now.entries()) {
    values[col.i] = x[j] * c.mass
    f.addScaledVector(col.f, x[j])
    m.addScaledVector(col.arm, x[j])
  }
  const along = f.dot(s)
  if (along < 0.000001 || f.clone().cross(s).length() > tol * along + 1e-9) return null
  const expected = m.multiplyScalar(reach).add(debt)
  for (const [j, col] of later.entries())
    expected.addScaledVector(col.arm, brake * x[now.length + j])
  if (expected.length() > (final ? debt.length() * 0.999999 : 3e-7)) return null
  return { values, alpha: along }
}
