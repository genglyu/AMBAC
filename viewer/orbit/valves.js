// Recover a pure torque with the *current* lever arms. The six nominal
// allocations are only warm starts. Unknown plume clearance is not inferred.
import { Vector3 } from 'three'

function solve(H, rhs, out) {
  // A damped 6 x 6 SPD system. Use a small pivot floor for inactive valves.
  for (let i = 0; i < 6; i++) {
    for (let j = 0; j <= i; j++) {
      let a = H[i * 6 + j]
      for (let k = 0; k < j; k++) a -= H[i * 6 + k] * H[j * 6 + k]
      H[i * 6 + j] = i === j ? Math.sqrt(Math.max(1e-15, a)) : a / H[j * 6 + j]
    }
    let x = -rhs[i]
    for (let j = 0; j < i; j++) x -= H[i * 6 + j] * out[j]
    out[i] = x / H[i * 6 + i]
  }
  for (let i = 5; i >= 0; i--) {
    let x = out[i]
    for (let j = i + 1; j < 6; j++) x -= H[j * 6 + i] * out[j]
    out[i] = x / H[i * 6 + i]
  }
}
const dot = (u, v) => u[0] * v[0] + u[1] * v[1] + u[2] * v[2] + u[3] * v[3] + u[4] * v[4] + u[5] * v[5]

export class Manifold {
  constructor(src) {
    this.src = src
    this.ports = src.ports.map((p) => ({
      ...p,
      local: new Vector3(...p.offset),
      unit: new Vector3(...p.dir),
      at: new Vector3(),
      f: new Vector3(),
      arm: new Vector3(),
      map: new Float64Array(6),
      force: 0,
      warm: 0,
    }))
    this.H = new Float64Array(36)
    this.grad = new Float64Array(6)
    this.x = new Float64Array(6)
    this.direction = new Float64Array(6)
    this.trial = new Float64Array(6)
    this.b = new Float64Array(6)
    this.misses = 0
    this.peakError = 0
    this.peakFraction = 0
  }
  geometry(chain) {
    for (const p of this.ports) {
      const c = chain.parts[p.link]
      p.at.copy(p.local).applyQuaternion(c.R).add(c.p)
      p.f.copy(p.unit).applyQuaternion(c.R)
      p.arm.copy(p.at).sub(chain.com).cross(p.f)
      p.f.toArray(p.map)
      for (let i = 0; i < 3; i++) p.map[i + 3] = p.arm.getComponent(i) / 6
    }
  }
  // KKT form of min ||u-u0||²/2, C u = b, u >= 0.
  // Units of u are N. Scale moment rows by a 6 m reference arm.
  evaluate(x, derivative = false) {
    let cost = -dot(x, this.b)
    if (derivative) {
      this.H.fill(0)
      for (let i = 0; i < 6; i++) {
        this.grad[i] = -this.b[i]
        this.H[i * 6 + i] = 1e-7
      }
    }
    for (const p of this.ports) {
      const c = p.map,
        u = Math.max(0, p.warm + dot(x, c))
      cost += 0.5 * u * u
      if (!derivative) continue
      p.force = u
      if (!u) continue
      for (let i = 0; i < 6; i++) {
        this.grad[i] += c[i] * u
        for (let j = 0; j <= i; j++) this.H[6 * i + j] += c[i] * c[j]
      }
    }
    return cost
  }
  project() {
    const { H, grad, x, direction, trial } = this
    x.fill(0)
    for (let iter = 0; iter < 30; iter++) {
      const cost = this.evaluate(x, true)
      if (dot(grad, grad) < 1e-12) return true
      if (iter > 5) for (let i = 0; i < 6; i++) H[7 * i] -= 9.999e-8
      solve(H, grad, direction)
      const slope = dot(grad, direction)
      let alpha = 1
      for (let reduce = 0; reduce < 32; reduce++) {
        for (let i = 0; i < 6; i++) trial[i] = x[i] + alpha * direction[i]
        if (this.evaluate(trial) <= cost + 0.0001 * alpha * slope + 1e-12 * Math.abs(cost)) break
        alpha *= 0.5
      }
      x.set(trial)
    }
    return false
  }
  apply(chain, delta, h, articulated) {
    this.geometry(chain)
    const { src, ports, b } = this
    for (const p of ports) p.warm = 0
    for (let i = 0; i < 3; i++) {
      const turn = delta.getComponent(i) / h
      b[i + 3] = turn / 6
      const jet = src.jets[i + (turn < 0 ? 3 : 0)]
      const w = Math.abs(turn) / jet.limit
      for (let j = 0; j < ports.length; j++) ports[j].warm += w * jet.valves[j]
    }
    if (src.moving && articulated && delta.lengthSq() > 1e-18) {
      if (!this.project()) {
        this.misses++
        for (const p of ports) p.force = 0
      }
    } else {
      for (const p of ports) p.force = p.warm
    }
    let F = 0,
      aux = 0,
      level = 0
    for (const p of ports) {
      F += p.force
      if (p.aux) aux += p.force
      level = Math.max(level, p.force / p.cap)
    }
    level = Math.max(level, F / src.supply, aux / src.manifold)
    const factor = level > 0.98 ? 0.98 / level : 1
    const actual = new Vector3(),
      linear = new Vector3()
    for (const p of ports) {
      p.force *= factor
      actual.addScaledVector(p.arm, p.force * h)
      linear.addScaledVector(p.f, p.force)
    }
    this.peakError = Math.max(this.peakError, linear.length())
    this.peakFraction = Math.max(this.peakFraction, level * factor)
    return { delta: actual, impulse: F * factor * h, duty: level * factor }
  }
}
