// Fit a sequence of limb motions and a sustained, balanced burn together.
// The candidate orientation is obtained by integrating the shape changes,
// never by steering a free force vector or overwriting the actual attitude.
import { Vector3 } from 'three'
import { rad, clamp } from './mechanics.js'
import { Rehearsal } from './stroke.js'
import { project } from './range_guards.js'
import { Engines } from './engines.js'
import { logarithm } from './rotation.js'

const V = (...a) => new Vector3(...a)
const dot = (a, b) => a.reduce((s, x, j) => s + x * b[j], 0)
const add = (a, b, k) => {
  for (let j = 0; j < a.length; j++) a[j] += b[j] * k
}
const norm = (a) => Math.sqrt(dot(a, a))
const scale = (v, f) => v.toArray().map((x) => x * f)
const XY = (x, y, z) => V(x, y, z).normalize()

// A damped least-squares step with simple bounds. Form the smaller
// task-space matrix and eliminate saturated variables before solving again.
function solveSPD(matrix, r, n) {
  for (let i = 0; i < n; i++) {
    const row = matrix[i]
    const root = Math.sqrt(Math.max(row[i], 1e-15))
    r[i] /= root
    for (let j = i + 1; j < n; j++) row[j] /= root
    for (let j = i + 1; j < n; j++) {
      const k = row[j],
        other = matrix[j]
      r[j] -= r[i] * k
      for (let h = j; h < n; h++) other[h] -= k * row[h]
    }
    row[i] = root
  }
  for (let i = n - 1; i >= 0; i--) {
    const row = matrix[i]
    for (let j = n - 1; j > i; j--) r[i] -= r[j] * row[j]
    r[i] /= row[i]
  }
  return r
}
export function propose(variables, residual, weights, lambda, width = 0.4) {
  const n = residual.length
  const mat = Array.from({ length: n }, () => new Float64Array(n))
  const slack = Float64Array.from(residual)
  for (const v of variables) v.free = true
  for (let pass = 0; pass <= variables.length; pass++) {
    for (let i = 0; i < n; i++) {
      mat[i].fill(0)
      mat[i][i] = lambda / weights[i]
    }
    for (const { d, free } of variables)
      if (free) {
        for (let j = 0; j < n; j++) {
          const row = mat[j]
          const x = d[j]
          if (!x) continue
          for (let i = j; i < n; i++) row[i] += x * d[i]
        }
      }
    const step = solveSPD(mat, slack.slice(), n)
    let cut = false
    for (const col of variables)
      if (col.free) {
        const { x, v, j, d, low, high } = col
        const a = x - dot(d, step)
        const y = clamp(a, Math.max(x - width, low), Math.min(x + width, high))
        v[j] = y
        if (a !== y) {
          add(slack, d, y - x)
          col.free = false
          cut = true
        }
      }
    if (!cut) break
  }
}

// Accelerations are planning scales. The physical total is computed by
// the valve manifold after feed, slew and clearance checks.
function budget(key, d) {
  const forward = d.x > 0.45,
    up = d.z > 0.45,
    side = Math.abs(d.y) > 0.45
  switch (key) {
    case 'rx78':
      return forward || up ? 4.3 : 1.4
    case 'zaku':
      return forward || up ? 3.2 : 1.08
    case 'zeong':
      return forward || up ? 5 : 0.5
    case 'ball':
      return side ? 0.25 : 0.65
    case 'oggo':
      return forward ? 4.8 : 0.16
  }
}
function seed(src, local) {
  const q = src.q0.slice()
  if (src.name === 'zeong' && local.x < -0.4) {
    q.splice(0, 6, ...[-50, 14, 1, -50, 14, 1].map((x) => x * rad))
  }
  if (src.name === 'oggo' && local.x > 0.5)
    q.splice(0, 6, ...[80, 5, 25, 80, 5, 25].map((x) => x * rad))
  if (q.length === 20) {
    const lower = local.z < -0.45
    const v =
      local.x < -0.5
        ? [86, 7, 0, 2, -7, 10]
        : local.z > 0.45
          ? [10, 6, 0, 22, -6, -18]
          : lower
            ? [85, 10, 0, 0, -10, -45]
            : [14, 12, 0, 34, 0, 25]
    q.splice(8, 12, ...v.concat(v).map((x) => x * rad))
  }
  return q
}

export class Trim extends Rehearsal {
  constructor(p, aim, world, stops = 1, trial = 0) {
    super(p, aim)
    const { src, chain, lo, hi } = this
    const d = world.clone().applyQuaternion(aim.clone().invert())
    this.trial = trial
    this.world = world.clone()
    this.local = d
    this.capacity = budget(src.name, d) * [1, 0.65, 1, 0.5, 0.33][trial % 5]
    this.force = this.capacity * p.model.mass
    this.valves = new Engines(src, !!p.manifold.clearance)
    this.valves.geometry(chain.pose(this.q))
    this.clearance = this.valves.clearance
    this.seed = (this.seed + trial * 907839) >>> 0
    const pose = seed(src, d)
    if (trial > 0) {
      if (pose.length === 20 && Math.abs(d.z) < 0.8) {
        const aft = [-32, 8, 0, 75, -8, 60],
          fore = [88, 5, 0, -2, -5, 9]
        const neutral = [5, 9, 5, 10, -6, 0]
        const side = [33, 45, -27, 52, 12, 57]
        const a = trial % 6
        const left = [fore, aft, neutral, side, pose.slice(8, 14), aft][a]
        const right = [fore, fore, neutral, side, pose.slice(14, 20), neutral][a]
        if (a !== 4) pose.splice(8, 12, ...left.concat(right).map((x) => x * rad))
      }
      const u = (trial % 7) / 7
      for (let j = 0; j < pose.length; j++)
        pose[j] += u * (hi[j] - lo[j]) * (this.random() - 0.5) * 2
    }
    const q = project(chain, pose, lo, hi)
    this.path = []
    for (let i = 0; i < stops - 1; i++) {
      const via = this.q.map((x, j) => {
        const u = (i + 1) / stops
        const shape = x + (q[j] - x) * u
        return shape + (hi[j] - lo[j]) * (this.random() - 0.5) * 1.5
      })
      this.path.push(project(chain, via, lo, hi))
    }
    this.path.push(q)
    const e = this.valves
    this.mask = e.ports.map((port) => !!port.absent)
    this.f = e.ports.map((port) =>
      /^(main|sole|pod|front_|aft_|lower)/.test(port.name)
        ? Math.min(0.3, (0.8 * port.cap) / this.force)
        : 0,
    )
    this.variables = []
    for (const v of this.path)
      for (let j = 0; j < q.length; j++) {
        if (hi[j] - lo[j] > 1e-6) this.variables.push({ v, j, low: lo[j], high: hi[j] })
      }
    e.ports.forEach((b, j) =>
      this.variables.push({ v: this.f, j, low: 0, high: b.cap / this.force }),
    )
  }
  load(guess) {
    this.force = guess.force
    this.capacity = this.force / this.chain.parts[0].total
    for (let i = 0; i < this.path.length; i++) {
      const q = this.path[i]
      q.splice(0, q.length, ...guess.path[i])
      project(this.chain, q, this.lo, this.hi)
    }
    this.f.splice(0, this.f.length, ...guess.valves)
    this.servo = guess.servo?.map((v) => v.slice())
    for (const v of this.variables)
      if (v.v === this.f) v.high = this.valves.ports[v.j].cap / this.force
    this.residual()
    return this
  }
  // In flight the current actuator trim can be outside the set
  // measured for the ready pose. Include steering angles in the local
  // fit, then re-project through the real manifold before using them.
  steer() {
    for (const [i, b] of this.valves.ports.entries()) {
      if (b.drive === 'fixed' || b.absent) continue
      const v = this.servo[i]
      if (b.drive === 'pitch')
        this.variables.push({ v, j: 0, low: -b.cone * rad, high: b.pitchMax * rad })
      else for (let j = 0; j < 2; j++) this.variables.push({ v, j, low: -b.limit, high: b.limit })
    }
    return this
  }
  residual(accuracy = false) {
    const { chain, world, goal, f, path, mask, valves: e } = this
    const R = this.start.clone(),
      via = []
    for (let i = 0; i < path.length; i++) {
      this.move(R, i ? path[i - 1] : this.q, path[i], accuracy ? 14 : this.live ? 2 : 4)
      if (i < path.length - 1) via.push(...scale(logarithm(R, goal), 1))
    }
    const q = path.at(-1)
    chain.pose(q)
    const body = world.clone().applyQuaternion(R.clone().invert())
    e.geometry(chain)
    if (this.servo) e.position(chain, this.servo, 4)
    else e.prepare(chain, body.clone().multiplyScalar(this.force), V(), body, 4)
    const F = V(),
      M = V()
    for (let i = 0; i < f.length; i++) {
      const b = e.ports[i]
      if (!mask[i]) {
        F.addScaledVector(b.f, f[i])
        M.addScaledVector(b.arm, f[i])
      }
    }
    const along = F.dot(body)
    const drift = F.clone().addScaledVector(body, -along)
    const face = logarithm(R, goal)
    this.eval = { R, F, M, body, along, drift, face, via }
    return [...drift.toArray(), ...scale(M, 0.46), along - 1, ...face.toArray(), ...via]
  }
  test() {
    if (!this.clearance) return
    this.valves.ports.forEach((b, j) => {
      const blocked = b.absent || b.blocked || this.clearance.blocker(b, this.chain)
      this.mask[j] = !!blocked
      if (blocked) this.f[j] = 0
    })
  }
  // Match the requested direction and a zero moment to numerical
  // precision. The longitudinal scale is free, subject to valve capacity.
  *balance(iterations = 14, holdDirection = true, sightFloor = 0, drive = 0) {
    const { variables, chain, path, lo, hi } = this
    const delta = 1e-5
    // With a live sight request, first trade some longitudinal authority
    // for pointing. Always leave a final pass for the actual force and
    // moment equalities. A low pointing error cannot waive those checks.
    // Vanishing thrust also satisfies both transverse and moment
    // equalities. A second pass can ask for longitudinal authority
    // before releasing that target for the final exact balance.
    let sight = false,
      pulling = false,
      accurate = true
    const read = () => {
      this.residual(accurate)
      const { drift, M } = this.eval
      const r = [...scale(drift, holdDirection ? 1 : 0), ...scale(M, 0.4)]
      if (sight) r.push(...scale(this.eval.face, 0.58), Math.min(0, this.eval.along - sightFloor))
      if (pulling) r.push(0.75 * (this.eval.along - drive))
      return r
    }
    for (let iter = 0; iter < iterations; iter++) {
      sight = sightFloor > 0 && iter < iterations - 9
      pulling = drive > 0 && iter < iterations - 6
      accurate = (!this.live && !drive) || iter >= iterations - 5
      read()
      this.test()
      const r = read()
      const nominal = this.eval
      const loss = dot(r, r)
      if (loss < 1e-22 || (!pulling && this.eval.along < 0.0005)) break
      let k = 0
      for (const col of variables) {
        const { v, j } = col
        col.x = v[j]
        if (v === this.f) {
          const b = this.valves.ports[j],
            d = sight || pulling ? nominal.body : this.eval.body
          const f = holdDirection ? b.f.clone().addScaledVector(d, -b.f.dot(d)) : V()
          col.d = this.mask[j] ? [0, 0, 0, 0, 0, 0] : [...f.toArray(), ...scale(b.arm, 0.4)]
          if (sight)
            col.d.push(0, 0, 0, !this.mask[j] && nominal.along < sightFloor ? b.f.dot(d) : 0)
          if (pulling) col.d.push(this.mask[j] ? 0 : 0.75 * b.f.dot(d))
        } else {
          v[j] += delta
          col.d = read().map((x, k) => (x - r[k]) / delta)
          v[j] = col.x
          if (++k % (drive ? 12 : 6) === 0) yield
        }
      }
      propose(
        variables,
        r,
        r.map(() => 1),
        sight || pulling ? 0.00005 : iter < 3 ? 0.00001 : 1e-9,
        drive ? 0.45 : 0.16,
      )
      for (const q of path) project(chain, q, lo, hi)
      for (let pass = 0; pass < 5; pass++) {
        const next = read()
        if (dot(next, next) < loss) break
        for (const c of variables) c.v[c.j] = pass === 4 ? c.x : (c.v[c.j] + c.x) * 0.5
      }
    }
    accurate = true
    read()
    this.test()
    read()
    return this.eval
  }
  *solve(steps = 22) {
    const { path, lo, hi, chain, variables, local: d } = this
    const keep = d.x < -0.5
    for (let i = 0; i < steps; i++) {
      if (i % 4 === 0 || i >= steps - 3) {
        this.residual()
        this.test()
      }
      const polish = i >= steps - 12
      const tight = i >= steps - 6
      const weight = tight ? 0.000001 : polish ? 0.0007 : 1
      const face = (keep ? 0.083 : 0.009) * [1, 0.35, 7, 3, 0.12, 22, 2][this.trial % 7]
      const weights = [
        1,
        1,
        1,
        1,
        1,
        1,
        polish ? 0.00018 : 0.7,
        ...Array(3).fill(weight * face),
        ...Array((path.length - 1) * 3).fill((keep ? 0.029 : 0.003) * weight),
      ]
      const weighted = (a, b) => a.reduce((s, x, j) => s + x * b[j] * weights[j], 0)
      const residual = this.residual(tight)
      const loss = weighted(residual, residual)
      let k = 0
      for (const v of variables) {
        const x = v.v[v.j],
          h = 1e-5
        v.x = x
        v.v[v.j] += h
        v.d = this.residual(tight).map((a, j) => (a - residual[j]) / h)
        v.v[v.j] = x
        v.d2 = weighted(v.d, v.d)
        if (++k % 8 === 0) yield
      }
      const slack = residual.slice()
      for (let pass = 0; pass < 24; pass++) {
        for (let j = 0; j < variables.length; j++) {
          const {
            x,
            v,
            j: a,
            d,
            d2,
            low,
            high,
          } = variables[pass % 2 ? variables.length - 1 - j : j]
          const lambda = polish ? 0.000025 : 0.0008
          const z = v[a] - (weighted(slack, d) + lambda * (v[a] - x)) / (d2 + lambda)
          const y = clamp(z, Math.max(x - 0.46, low), Math.min(x + 0.46, high))
          add(slack, d, y - v[a])
          v[a] = y
        }
      }
      for (const q of path) project(chain, q, lo, hi)
      for (let back = 0; back < 6; back++) {
        const r = this.residual(tight)
        if (weighted(r, r) < loss) break
        for (const v of variables) v.v[v.j] = back === 5 ? v.x : (v.v[v.j] + v.x) * 0.5
      }
    }
    this.residual(true)
    this.test()
    this.residual(true)
    return this.eval
  }
}
