// Bounded wrench allocation at a fixed measured pose. All thrust
// variables have units of acceleration (N / kg). Start at the known
// feasible reference, eliminating the need for an artificial load.
import { sine } from './rotation.js'
import { Vector3 } from 'three'

// Maximize the last variable. The origin must be feasible. Bland's rule
// is used for both choices because zero force can give degenerate pivots.
export function maximize(n, rows, objective = null) {
  const m = rows.length
  const basis = Array.from({ length: m }, (_, i) => n + i)
  const cols = Array.from({ length: n }, (_, i) => i)
  const reduced = new Float64Array(n + 1)
  reduced[n - 1] = -1
  if (objective) for (let j = 0; j < n; j++) reduced[j] = -objective[j]
  for (let it = 0; it < 240; it++) {
    let u = -1
    for (let j = 0; j < n; j++) if (reduced[j] < -1e-10 && (u < 0 || cols[j] < cols[u])) u = j
    if (u === -1) {
      const x = new Float64Array(n)
      for (let i = 0; i < m; i++) if (basis[i] < n) x[basis[i]] = Math.max(0, rows[i][n])
      return x
    }
    let exit = -1,
      limit = Infinity
    for (let i = 0; i < m; i++)
      if (rows[i][u] > 1e-10) {
        const length = Math.max(0, rows[i][n]) / rows[i][u]
        if (
          exit < 0 ||
          length < limit - 1e-11 ||
          (Math.abs(length - limit) < 1e-11 && basis[i] < basis[exit])
        ) {
          limit = length
          exit = i
        }
      }
    if (exit === -1) return null
    const pivot = rows[exit],
      scale = 1 / pivot[u]
    for (let j = 0; j <= n; j++) pivot[j] *= scale
    pivot[u] = scale
    for (let i = 0; i <= m; i++) {
      if (i === exit) continue
      const q = i === m ? reduced : rows[i]
      const f = q[u]
      if (!f) continue
      for (let j = 0; j <= n; j++) q[j] -= f * pivot[j]
      q[u] = -f * scale
    }
    const aux = cols[u]
    cols[u] = basis[exit]
    basis[exit] = aux
  }
  return null
}

export function authority(e, c, axis, base = null, leak = 0, along = new Vector3(), cone = 0) {
  const mass = c.mass,
    ports = e.ports
  const b = base || ports.map(() => 0)
  const cols = []
  for (let i = 0; i < ports.length; i++) {
    const p = ports[i]
    if (p.blocked || e.clearance?.blocker(p, c)) continue
    if (p.cap - b[i] > 1e-7) cols.push({ i, k: 1, max: (p.cap - b[i]) / mass })
    if (b[i] > 1e-7) cols.push({ i, k: -1, max: b[i] / mass })
  }
  const n = cols.length + 1
  if (n < 3) return null
  const tau = axis.clone().applyMatrix3(c.locked).divideScalar(mass)
  const rows = []
  function bound(a, s, z) {
    const row = new Float64Array(n + 1)
    row[n] = Math.max(0, z)
    row[n - 1] = s
    for (let i = 0; i < cols.length; i++) row[i] = cols[i].k * a(ports[cols[i].i])
    rows.push(row)
  }
  for (let i = 0; i < 3; i++)
    for (const s of [-1, 1]) {
      if (!cone && Number.isFinite(leak))
        bound((b) => s * b.f.getComponent(i), -s * along.getComponent(i), leak)
      bound((b) => s * b.arm.getComponent(i), -s * tau.getComponent(i), 0)
    }
  if (cone > 0) {
    // Octagon inscribed in the requested circular cone. The projection
    // on the common command axis is the objective, not a component sum.
    const u = new Vector3()
      .crossVectors(along, Math.abs(along.z) < 0.9 ? new Vector3(0, 0, 1) : new Vector3(1, 0, 0))
      .normalize()
    const v = new Vector3().crossVectors(along, u)
    for (const sign of [-1, 1]) bound((p) => sign * p.f.dot(along), -sign, 0)
    for (let k = 0; k < 8; k++) {
      const normal = u
        .clone()
        .multiplyScalar(sine(((k + 2) * Math.PI) / 4))
        .addScaledVector(v, sine((k * Math.PI) / 4))
      bound((p) => normal.dot(p.f), -cone * sine((3 * Math.PI) / 8), 0)
    }
  }
  const bank = (test, cap) => {
    if (!ports.some(test)) return
    const used = ports.reduce((v, p, i) => v + (test(p) ? b[i] : 0), 0)
    bound((p) => Number(test(p)), 0, (cap - used) / mass)
  }
  bank((p) => !p.feed.startsWith('hand_'), e.src.supply)
  bank((p) => p.aux, e.src.manifold)
  for (const side of ['hand_l', 'hand_r']) bank((p) => p.feed === side, e.src.hands[side])
  for (const [i, col] of cols.entries()) {
    const row = new Float64Array(n + 1)
    row[i] = 1
    row[n] = col.max
    rows.push(row)
  }
  const x = maximize(n, rows)
  if (!x || x[n - 1] < 1e-7) return null
  const out = b.slice()
  for (let i = 0; i < cols.length; i++) out[cols[i].i] += x[i] * cols[i].k * mass
  const force = new Vector3(),
    acceleration = new Vector3()
  for (let i = 0; i < ports.length; i++) {
    out[i] = Math.min(ports[i].cap, Math.max(0, out[i]))
    force.addScaledVector(ports[i].f, (out[i] - b[i]) / mass)
    acceleration.addScaledVector(ports[i].arm, out[i] - b[i])
  }
  acceleration.applyMatrix3(c.inverse)
  if (
    force.distanceTo(along.clone().multiplyScalar(x[n - 1])) >
      Math.sqrt(3) * leak + cone * x[n - 1] + 1e-9 ||
    acceleration.distanceTo(axis.clone().multiplyScalar(x[n - 1])) > 1e-9
  )
    return null
  return { alpha: x[n - 1], force, values: out }
}
