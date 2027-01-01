// Check for carried equipment intersections without reskinning the meshes.
// Transform each pair of local BVHs, descending to triangle separating axes.
import { Matrix3, Vector3 } from 'three'

const scratch = () => [new Vector3(), new Vector3(), new Vector3()]

function edges(v, e, normal) {
  e[0].subVectors(v[1], v[0])
  e[1].subVectors(v[2], v[1])
  e[2].subVectors(v[0], v[2])
  normal.crossVectors(e[0], e[1])
}
function apart(a, b, u) {
  const a0 = u.dot(a[0]),
    a1 = u.dot(a[1]),
    a2 = u.dot(a[2])
  const b0 = u.dot(b[0]),
    b1 = u.dot(b[1]),
    b2 = u.dot(b[2])
  const pad = 1e-7 * Math.sqrt(u.lengthSq())
  return (
    Math.max(a0, a1, a2) + pad < Math.min(b0, b1, b2) ||
    Math.max(b0, b1, b2) + pad < Math.min(a0, a1, a2)
  )
}
function intersects(a, b, ea, eb, na, nb, tmp) {
  if (apart(a, b, na) || apart(a, b, nb)) return false
  for (const x of ea)
    for (const y of eb) {
      if (apart(a, b, tmp.crossVectors(x, y))) return false
    }
  // Extra in-plane normals for coplanar faces.
  for (const x of ea) if (apart(a, b, tmp.crossVectors(na, x))) return false
  for (const y of eb) if (apart(a, b, tmp.crossVectors(nb, y))) return false
  return true
}
function separate(a, b, r, d) {
  const v = r.elements
  const x = (b.lo[0] + b.hi[0]) / 2,
    y = (b.lo[1] + b.hi[1]) / 2,
    z = (b.lo[2] + b.hi[2]) / 2
  const X = b.hi[0] - x,
    Y = b.hi[1] - y,
    Z = b.hi[2] - z
  for (let i = 0; i < 3; i++) {
    const p = v[i],
      q = v[i + 3],
      s = v[i + 6]
    const center = p * x + q * y + s * z + d.getComponent(i)
    const extent = Math.abs(p) * X + Math.abs(q) * Y + Math.abs(s) * Z + 1e-7
    if (center + extent < a.lo[i] || center - extent > a.hi[i]) return true
  }
  return false
}
function width(n) {
  return n.hi[0] - n.lo[0] + n.hi[1] - n.lo[1] + n.hi[2] - n.lo[2]
}

class Overlap {
  constructor() {
    this.A = scratch()
    this.B = scratch()
    this.E = scratch()
    this.F = scratch()
    this.n = new Vector3()
    this.m = new Vector3()
    this.tmp = new Vector3()
    this.d = new Vector3()
    this.back = new Vector3()
    this.R = new Matrix3()
    this.inv = new Matrix3()
  }
  test(a, pa, b, pb) {
    const inv = pa.R.clone().invert()
    this.d.subVectors(pb.p, pa.p).applyQuaternion(inv)
    const rot = inv.multiply(pb.R)
    const e = this.R.elements
    for (let j = 0; j < 3; j++)
      this.tmp
        .setScalar(0)
        .setComponent(j, 1)
        .applyQuaternion(rot)
        .toArray(e, 3 * j)
    this.inv.copy(this.R).transpose()
    this.back.copy(this.d).negate().applyMatrix3(this.inv)
    return this.visit(a, b)
  }
  visit(a, b) {
    if (separate(a, b, this.R, this.d) || separate(b, a, this.inv, this.back)) return false
    if (!b.faces && (a.faces || width(b) > width(a)))
      return this.visit(a, b.left) || this.visit(a, b.right)
    if (!a.faces) return this.visit(a.left, b) || this.visit(a.right, b)
    const { A, B, E, F, n, m, tmp } = this
    for (const face of b.faces) {
      for (let j = 0; j < 3; j++)
        B[j]
          .fromArray(face, 3 * j)
          .applyMatrix3(this.R)
          .add(this.d)
      edges(B, F, m)
      for (const tri of a.faces) {
        for (let j = 0; j < 3; j++) A[j].fromArray(tri, 3 * j)
        edges(A, E, n)
        if (intersects(A, B, E, F, n, m, tmp)) return true
      }
    }
    return false
  }
}

// Rehearsals and offline pricing have the same carried geometry. Use
// the rigid bone triangles from the plume-clearance tree, including
// mounted shields, stowed items and the rotating nozzle housings.
export class EquipmentSweep {
  constructor(clearance) {
    this.tests = []
    const items = clearance.items
    if (!items.length) return
    this.pair = new Overlap()
    for (const [j, [key, shape]] of items.entries()) {
      if (key === 'socket' || !shape) continue
      for (const [i, name] of clearance.frames.entries()) {
        const tree = clearance.tree[i]
        if (!tree || clearance.missing.has(i)) continue
        // Same intentional mounting contacts as check_exchange.audit.
        if (key === 'shield' ? name === 'fore_l' : name === 'wrist_r') continue
        const bell = clearance.bells.get(name)
        this.tests.push({ key, shape, name, tree, i, shell: bell?.shell })
      }
      for (const [k, [name, tree]] of items.entries()) {
        // The socket is a fixed fitting, with no Payload of its own.
        if (name === 'socket' ? key === 'saber' : k <= j) continue
        if (tree) this.tests.push({ key, shape, name, tree, i: -1 })
      }
    }
  }
  contact(chain) {
    for (const test of this.tests) {
      const { key, shape, name, tree, i, shell } = test
      if ((key === 'shield' || name === 'shield') && !chain.shield) continue
      const item = chain.items.get(key)
      if (!item) continue
      // The held grip is rigid on its forearm. A stowed payload is
      // rigid on the hull. Never reuse that result during transfer.
      const rigid =
        (item.stowed && (i === 0 || name === 'socket')) || (item.held && i === item.hand)
      if (rigid && test.cleared === item) continue
      const other =
        i < 0
          ? chain.items.get(name) || chain.parts[0]
          : shell || (name === 'wrist_r' ? chain.wristFrame : chain.parts[i])
      if (this.pair.test(shape, item, tree, other)) return key + '/' + name
      if (rigid) test.cleared = item
    }
    return null
  }
  // Sample the coordinated joint path, including the destination. A
  // check of the endpoints alone misses a knee passing a stowed axe.
  // Callers pass a scratch chain, never the live integrated pilot.
  *clearPath(chain, start, path, factor = 1) {
    let count = 0
    for (const q of path) {
      const span = Math.max(...q.map((x, j) => Math.abs(x - start[j])))
      // Narrow gaps near a stowed axe and a boot can fall between
      // coarse knots. Spread long checks over several control ticks.
      const steps = factor * Math.max(2, Math.ceil(span / 0.045))
      for (let i = 1; i <= steps; i++) {
        const sample = q.map((x, j) => start[j] + ((x - start[j]) * i) / steps)
        if (this.contact(chain.pose(sample))) return false
        if (++count % Math.min(60, 12 * factor) === 0) yield
      }
      start = q
    }
    return true
  }
}
