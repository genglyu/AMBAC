// The same registered, rigid bone groups as ms_aperture.skins. Each link
// keeps a small local BVH. Transform the stream planes, not the entire GLB.
import { Quaternion, Vector3 } from 'three'

const V = (...x) => new Vector3(...x)
const trees = new WeakMap()
const tan5 = Math.tan(Math.PI / 36)
const ring = (count) =>
  Array.from({ length: count }, (_, i) => {
    const angle = ((2 * i + 1) * Math.PI) / count
    return [Math.cos(angle), Math.sin(angle)]
  })
const circle = ring(32),
  proxy = ring(16)
// Triangles on all six faces of the mass proxies, in their local frames.
function boxes(parts) {
  const faces = []
  for (const b of parts) {
    const pt = Array.from({ length: 8 }, (_, i) =>
      b.center.map((x, j) => x + (i & (1 << j) ? 0.5 : -0.5) * b.size[j]),
    )
    for (const a of [0, 1, 2]) {
      const u = 1 << ((a + 1) % 3),
        v = 1 << ((a + 2) % 3)
      for (const j of [0, 1 << a])
        faces.push(
          [...pt[j], ...pt[j + u], ...pt[j + v]],
          [...pt[j + u + v], ...pt[j + u], ...pt[j + v]],
        )
    }
  }
  return node(faces)
}
function decode(data, Type) {
  const s = atob(data),
    bytes = new Uint8Array(s.length)
  for (let i = 0; i < s.length; i++) bytes[i] = s.charCodeAt(i)
  return new Type(bytes.buffer)
}

function node(faces) {
  if (!faces.length) return null
  const lo = [Infinity, Infinity, Infinity],
    hi = lo.map((x) => -x)
  for (const f of faces)
    for (let j = 0; j < 9; j++) {
      lo[j % 3] = Math.min(lo[j % 3], f[j])
      hi[j % 3] = Math.max(hi[j % 3], f[j])
    }
  const size = hi.map((v, i) => v - lo[i])
  const r = { lo, hi }
  if (faces.length <= 6) r.faces = faces
  else {
    const k = size.indexOf(Math.max(...size))
    faces.sort((a, b) => a[k] + a[k + 3] + a[k + 6] - b[k] - b[k + 3] - b[k + 6])
    const mid = faces.length >> 1
    r.left = node(faces.slice(0, mid))
    r.right = node(faces.slice(mid))
  }
  return r
}

function build(shell) {
  const xyz = decode(shell.vertices, Float32Array)
  const body = shell.bodies ? decode(shell.bodies, Uint8Array) : new Uint8Array(xyz.length / 3)
  const f = decode(shell.triangles, Uint16Array)
  const faces = (shell.frames || ['item']).map(() => []),
    seams = []
  for (let i = 0; i < f.length; i += 3) {
    const a = f[i],
      b = f[i + 1],
      c = f[i + 2],
      link = body[a]
    if (link !== body[b] || link !== body[c]) {
      seams.push([a, b, c].map((j) => [body[j], V().fromArray(xyz, 3 * j)]))
      continue
    }
    const t = new Float64Array(9)
    for (let k = 0; k < 9; k++) t[k] = xyz[3 * f[i + Math.floor(k / 3)] + (k % 3)]
    faces[link].push(t)
  }
  return { tree: faces.map(node), seams, boxes: shell.boxes?.map(boxes) }
}

// n·(x - lip) <= c. The 32 mm cut is relative to the physical flange.
// Rectangular streams use the oblique bound of ms_aperture.Aperture.
// The seven skirt lips remain fixed as their exhaust direction changes.
function planes(port, mass, result) {
  const n = port.f,
    base = mass ? n : port.flange
  const at = mass ? port.seat : port.at
  let j = 0
  const add = (a, c) => {
    result[j++][1] = c + a.dot(at)
  }
  add(result[j][0].copy(base), -0.032)
  if (port.half && !mass) {
    add(result[j][0].copy(base).negate(), 34)
    const cosine = base.dot(n)
    const beta = Math.acos(Math.min(1, cosine))
    const slope = Math.tan(beta + Math.PI / 36) - Math.tan(beta)
    const x = port.tangentNow
    const y = V().crossVectors(base, x)
    for (const [i, a] of [x, y].entries()) {
      for (const sign of [1, -1]) {
        const d = result[j][0].copy(a).multiplyScalar(sign)
        d.addScaledVector(base, slope - d.dot(n) / cosine)
        add(d, port.half[i])
      }
    }
  } else {
    add(result[j][0].copy(n).negate(), 34)
    // Tangent faces of the circumscribed 32-sided cone from clearance.funnel.
    const a = n.toArray().map(Math.abs)
    const x = V()
      .setComponent(a.indexOf(Math.min(...a)), 1)
      .cross(n)
      .normalize()
    const y = V().crossVectors(n, x)
    for (const [u, v] of mass ? proxy : circle)
      add(
        result[j][0].copy(x).multiplyScalar(u).addScaledVector(y, v).addScaledVector(n, tan5),
        port.radius,
      )
  }
  return result
}

function intersect(t, P, length, buffers) {
  // Clip one triangle against the convex exhaust, including coplanar contact.
  let [a, b] = buffers
  a.set(t)
  let used = 9
  for (let k = 0; k < length; k += 4) {
    const nx = P[k],
      ny = P[k + 1],
      nz = P[k + 2],
      c = P[k + 3]
    let count = 0,
      last = used - 3
    let prev = nx * a[last] + ny * a[last + 1] + nz * a[last + 2] - c
    for (let j = 0; j < used; j += 3) {
      const now = nx * a[j] + ny * a[j + 1] + nz * a[j + 2] - c
      if (now <= 0 !== prev <= 0) {
        const r = prev / (prev - now)
        for (let d = 0; d < 3; d++) b[count++] = a[last + d] + r * (a[j + d] - a[last + d])
      }
      if (now <= 0) {
        b[count++] = a[j]
        b[count++] = a[j + 1]
        b[count++] = a[j + 2]
      }
      last = j
      prev = now
    }
    if (!count) return false
    used = count
    const tmp = a
    a = b
    b = tmp
  }
  return true
}

function hits(node, P, length, buffers) {
  const { lo, hi } = node
  for (let k = 0; k < length; k += 4) {
    const x = P[k],
      y = P[k + 1],
      z = P[k + 2]
    if (
      x * (x > 0 ? lo[0] : hi[0]) + y * (y > 0 ? lo[1] : hi[1]) + z * (z > 0 ? lo[2] : hi[2]) >
      P[k + 3]
    )
      return false
  }
  if (!node.faces)
    return hits(node.left, P, length, buffers) || hits(node.right, P, length, buffers)
  for (const t of node.faces) if (intersect(t, P, length, buffers)) return true
  return false
}

export class Clearance {
  constructor(src, ports) {
    const shell = src.shell
    if (!trees.has(shell)) trees.set(shell, build(shell))
    Object.assign(this, trees.get(shell))
    this.frames = shell.frames
    this.bells = new Map(ports.filter((p) => p.drive === 'bell').map((p) => [p.name, p]))
    this.P = new Float64Array(34 * 4)
    this.halfSpaces = [new WeakMap(), new WeakMap()]
    this.toLocal = new Quaternion()
    this.normal = V()
    this.buffers = [new Float64Array(120), new Float64Array(120)]
    this.tri = new Float64Array(9)
    this.missing = new Set(src.absentLinks)
    this.loads = src.loads || []
    this.still = new Map()
    this.previous = new Map()
    this.framesAtCheck = []
    this.items = []
    for (const [name, s] of Object.entries(src.equipment?.shapes || {})) {
      if (!trees.has(s)) trees.set(s, build(s))
      const part = src.equipment.items[name]
      this.items.push([name, trees.get(s).tree[0], part ? boxes(part.boxes) : null])
    }
  }
  // Cache only an identical relative geometry. A moving foot, a gimbal,
  // the wrist between sockets or a jettison changes this signature. The
  // inertial pose of the whole spacecraft does not enter a plume test.
  sameShape(chain) {
    const saved = this.framesAtCheck
    let i = 0
    let equal = chain === this.lastChain && this.wasHeld === chain.shield
    const compare = ({ p, R }) => {
      let x = saved[i++]
      if (!x) {
        x = { p: p.clone(), R: R.clone() }
        saved.push(x)
        equal = false
      } else if (!x.p.equals(p) || !x.R.equals(R)) {
        x.p.copy(p)
        x.R.copy(R)
        equal = false
      }
    }
    for (const b of chain.parts) compare(b)
    if (chain.wristFrame) compare(chain.wristFrame)
    if (chain.items) for (const load of chain.items.values()) compare(load)
    for (const b of this.bells.values()) compare(b.shell)
    this.lastChain = chain
    this.wasHeld = chain.shield
    if (!equal) this.previous.clear()
  }
  blocker(port, chain) {
    this.sameShape(chain)
    let prev = this.previous.get(port)
    if (prev && prev.f.equals(port.f)) return prev.result
    const result = this.trace(port, chain)
    if (prev) {
      prev.f.copy(port.f)
      prev.result = result
    } else this.previous.set(port, { f: port.f.clone(), result })
    return result
  }
  trace(port, chain) {
    // A forearm inertia box covers the louvre itself. Only the true
    // rectangular outlet and full moving shell apply to those valves.
    return (
      this.test(port, chain, false) ||
      (port.drive !== 'hand' && this.test(port, chain, true)) ||
      null
    )
  }
  // Cache only the planes. In particular, moving a limb still requires
  // testing the new body against a stationary nozzle's exhaust.
  sides(port, mass) {
    const cache = this.halfSpaces[+mass]
    const at = mass ? port.seat : port.at
    const base = mass ? port.f : port.flange
    const tangent = port.half && !mass ? port.tangentNow : null
    let v = cache.get(port)
    if (!v) {
      // A given port has fixed cross-sections for its skin and mass
      // tests. Each cache owns its normals, including the moving lip.
      const length = 2 + (mass ? proxy.length : port.half ? 4 : circle.length)
      v = {
        at: V(),
        base: V(),
        f: V(),
        tangent: V(),
        sides: Array.from({ length }, () => [V(), 0]),
      }
      cache.set(port, v)
    } else if (
      v.at.equals(at) &&
      v.f.equals(port.f) &&
      v.base.equals(base) &&
      (!tangent || v.tangent.equals(tangent))
    )
      return v.sides
    v.at.copy(at)
    v.f.copy(port.f)
    v.base.copy(base)
    if (tangent) v.tangent.copy(tangent)
    return planes(port, mass, v.sides)
  }
  meshHit(shape, local, sides) {
    // Same separating planes and roundoff allowance as hits(). As soon
    // as one plane excludes the root, avoid mapping all remaining sides.
    const { lo, hi } = shape
    const { P, normal } = this
    const inv = this.toLocal.copy(local.R).invert()
    let k = 0
    for (let j = 0; j < sides.length; j++) {
      const a = sides[j][0]
      const { x, y, z } = normal.copy(a).applyQuaternion(inv)
      const c = sides[j][1] - a.dot(local.p) + 1e-7
      if (
        x * (x > 0 ? lo[0] : hi[0]) + y * (y > 0 ? lo[1] : hi[1]) + z * (z > 0 ? lo[2] : hi[2]) >
        c
      )
        return false
      P[k++] = x
      P[k++] = y
      P[k++] = z
      P[k++] = c
    }
    return hits(shape, P, k, this.buffers)
  }
  test(port, chain, mass) {
    const { tree, seams, P, buffers, frames, normal } = this
    const sides = this.sides(port, mass),
      length = sides.length * 4
    for (let i = 0; i < tree.length; i++) {
      const group = frames[i]
      const shape = mass ? this.boxes[i] : tree[i]
      if (!shape || this.missing.has(i)) continue
      const local =
        group === 'wrist_r' ? chain.wristFrame : this.bells.get(group)?.shell || chain.parts[i]
      if (group === 'wrist_r' && this.missing.has(chain.rightForearm)) continue
      const sameFrame = i === port.link && port.drive === 'fixed'
      if (sameFrame && this.still.get(port)?.[+mass]) continue
      if (this.meshHit(shape, local, sides)) return group
      if (sameFrame) {
        if (!this.still.has(port)) this.still.set(port, [false, false])
        this.still.get(port)[+mass] = true
      }
    }
    if (!mass)
      for (const { index, x, radius } of this.loads) {
        const part = chain.parts[index]
        const center = V(...x)
          .applyQuaternion(part.R)
          .add(part.p)
        if (sides.every(([a, c]) => a.dot(center) <= c + radius * a.length())) return 'payload'
      }
    if (chain.kit)
      for (const [name, surface, solid] of this.items) {
        const shape = mass ? solid : surface
        if (!shape) continue
        const load = chain.items.get(name)
        if (name === 'shield' && !chain.shield) continue
        if (name === 'rifle' && port.drive === 'bell' && load.stowed) continue
        const local = load || chain.parts[0]
        if (this.meshHit(shape, local, sides)) return name
      }
    if (!mass && seams.length) {
      let k = 0
      for (const [a, c] of sides) {
        a.toArray(P, k)
        P[k + 3] = c + 1e-7
        k += 4
      }
      for (const f of seams) {
        if (this.missing.size && f.some(([i]) => this.missing.has(i))) continue
        for (let j = 0; j < 3; j++) {
          const [i, v] = f[j],
            link = chain.parts[i]
          normal
            .copy(v)
            .applyQuaternion(link.R)
            .add(link.p)
            .toArray(this.tri, j * 3)
        }
        if (intersect(this.tri, P, length, buffers)) return 'seam'
      }
    }
    return null
  }
}
