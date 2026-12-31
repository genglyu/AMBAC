// World +Z up. In body coordinates +X is forward and +Y is left.
// The visual skin never feeds mass properties back to the integrator.
import { Matrix3, Matrix4, Quaternion, Vector3 } from 'three'

import { Manifold } from './valves.js'
const V = (...a) => new Vector3(...a)
const mat = () => new Matrix3().set(0, 0, 0, 0, 0, 0, 0, 0, 0)
const identity = [0, 0, 0, 1]
const vec = (a) => new Vector3().fromArray(a)
const unit = (i) => new Vector3().setComponent(i, 1)
export const rad = Math.PI / 180
export const dt = 1 / 120
export const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x))

function translate(K, m, p) {
  // Parallel-axis term m[(p.p)1 - p p^T], column-major.
  const { x, y, z } = p,
    e = K.elements
  e[0] += m * (y * y + z * z)
  e[4] += m * (x * x + z * z)
  e[8] += m * (x * x + y * y)
  e[1] -= m * x * y
  e[3] -= m * x * y
  e[2] -= m * x * z
  e[6] -= m * x * z
  e[5] -= m * y * z
  e[7] -= m * y * z
}

function block(src, i) {
  const joint = src.visual.joints[i - 1]
  return {
    m: src.bodyMass[i],
    up: src.parent[i],
    total: 0,
    pivot: joint ? vec(joint.origin) : V(),
    axis: joint ? vec(joint.axis) : V(),
    offset: vec(src.offset[i]),
    J: mat().set(...src.tensor[i].flat()),
    R: new Quaternion(),
    p: V(),
    unit: V(),
    S: V(),
    K: mat(),
    H: V(),
    response: V(),
  }
}

export class Chain {
  // Bottom-up subtree sums give I and all columns of A in O(number of links).
  // For a subtree with first moment S and second moment K about the body origin,
  // H_j = K e - e (S.p) + p (S.e) - C x [e x (S - m p)].
  constructor(src) {
    this.src = src
    this.parts = src.bodyMass.map((_, i) => block(src, i))
    this.com = V()
    this.locked = mat()
    this.inverse = mat()
    this.tmp = [V(), V(), V()]
    this.rotation = new Matrix4()
    this.U = mat()
    this.spin = new Quaternion()
  }
  pose(q) {
    const { parts, com, locked, inverse, U, rotation, spin } = this
    const [x, y, z] = this.tmp
    for (let i = 0; i < parts.length; i++) {
      const c = parts[i]
      if (i) {
        const b = parts[c.up]
        c.p.copy(c.pivot).applyQuaternion(b.R).add(b.p)
        c.unit.copy(c.axis).applyQuaternion(b.R)
        // Rigid equipment follows the actuated links with zero additional angle.
        c.R.multiplyQuaternions(b.R, spin.setFromAxisAngle(c.axis, i <= q.length ? q[i - 1] : 0))
      } else {
        c.R.fromArray(identity)
        c.p.setScalar(0)
      }
      c.total = c.m
      x.copy(c.offset).applyQuaternion(c.R).add(c.p)
      c.S.copy(x).multiplyScalar(c.m)
      U.setFromMatrix4(rotation.makeRotationFromQuaternion(c.R))
      c.K.multiplyMatrices(U, c.J).multiply(U.transpose())
      translate(c.K, c.m, x)
    }
    for (let i = parts.length - 1; i > 0; i--) {
      const c = parts[i],
        b = parts[c.up]
      b.S.add(c.S)
      b.total += c.total
      for (let j = 0; j < 9; j++) b.K.elements[j] += c.K.elements[j]
    }
    const root = parts[0]
    com.copy(root.S).divideScalar(root.total)
    locked.copy(root.K)
    translate(locked, -root.total, com)
    inverse.copy(locked).invert()
    for (let i = 1; i < parts.length; i++) {
      const c = parts[i],
        e = c.unit
      x.copy(c.S).addScaledVector(c.p, -c.total)
      y.crossVectors(e, x)
      c.H.copy(e)
        .applyMatrix3(c.K)
        .addScaledVector(e, -c.S.dot(c.p))
        .addScaledVector(c.p, c.S.dot(e))
        .sub(z.crossVectors(com, y))
      c.response.copy(c.H).applyMatrix3(inverse).negate()
    }
    return this
  }
  omega(h, relativeMomentum, rates) {
    const w = h.clone().sub(relativeMomentum)
    for (let i = 0; i < rates.length; i++) w.addScaledVector(this.parts[i + 1].H, -rates[i])
    return w.applyMatrix3(this.inverse)
  }
}

export function logarithm(body, target) {
  const q = body.clone().invert().multiply(target).normalize()
  const s = Math.hypot(q.x, q.y, q.z)
  if (s < 1e-12) return V()
  return V(q.x, q.y, q.z).multiplyScalar(((q.w < 0 ? -2 : 2) * Math.atan2(s, Math.abs(q.w))) / s)
}

export function increment(q, rate, h) {
  const angle = rate.length() * h
  if (angle > 1e-13)
    q.multiply(new Quaternion().setFromAxisAngle(rate.clone().normalize(), angle)).normalize()
  return q
}

const axes = [unit(0), unit(1), unit(2)]
export function aim(q, dx, dy, roll = 0) {
  // Aiming and body integration have separate quaternions, including at the poles.
  if (dx) q.multiply(new Quaternion().setFromAxisAngle(axes[2], -dx))
  if (dy) q.multiply(new Quaternion().setFromAxisAngle(axes[1], dy))
  if (roll) q.multiply(new Quaternion().setFromAxisAngle(axes[0], roll))
  return q.normalize()
}

export class Flight {
  constructor(src, articulated) {
    this.src = src
    this.articulated = articulated
    this.q = src.q0.slice()
    this.dq = this.q.map(() => 0)
    this.chain = new Chain(src).pose(this.q)
    this.manifold = new Manifold(src)
    this.manifold.geometry(this.chain)
    this.xyz = V()
    this.velocity = V()
    this.R = new Quaternion()
    this.H = V() // external angular impulse, inertial basis
    this.wheel = V() // relative momentum of the three rotors, body basis
    this.w = V()
    this.peakRate = 0
    this.capacity = vec(src.wheel)
    this.torque = vec(src.wheelTorque)
    this.time = 0
    this.attitudeNs = 0
    this.translationNs = 0
    this.wheelUse = 0
    this.level = 0
    this.force = V()
    this.jetPulse = V()
    this.turnError = 0
    this.rms = 0
    this.accumulatedError = 0
    this.counter = 0
    this.events = []
  }
  rates(need, h) {
    if (!this.articulated) return this.dq
    const { maxRate, maxAccel, bounds } = this.src
    const out = this.dq.slice(),
      lo = [],
      hi = []
    const residual = need.clone()
    const n = out.length
    for (let j = 0; j < n; j++) {
      const a = maxAccel[j],
        v = maxRate[j],
        b = a * h
      // Braking distance to the soft stops bounds the rate before integration.
      const stop = (distance) =>
        Math.sqrt(Math.max(b * b, 2 * a * (distance - 1.5 * h * b) + b * b)) - b
      lo[j] = Math.max(-v, this.dq[j] - b, -stop(this.q[j] - bounds[0][j]))
      hi[j] = Math.min(v, this.dq[j] + b, stop(bounds[1][j] - this.q[j]))
      out[j] = clamp(out[j], lo[j], hi[j])
      residual.addScaledVector(this.chain.parts[j + 1].response, -out[j])
    }
    // Alternating bounded coordinate descent on a regularised momentum residual.
    // Small damping removes self-motion when no task is active.
    for (let pass = 0; pass < 5; pass++) {
      for (let k = 0; k < n; k++) {
        const j = pass % 2 ? k : n - 1 - k
        const b = this.chain.parts[j + 1].response
        const nu = 0.00028 + 0.003 * b.lengthSq()
        const delta = (b.dot(residual) - nu * out[j]) / (b.lengthSq() + nu)
        const next = clamp(out[j] + delta, lo[j], hi[j])
        residual.addScaledVector(b, out[j] - next)
        out[j] = next
      }
    }
    return out
  }
  step(control, h = dt) {
    const { target, local, boost, position } = control
    const { R, H, wheel, chain, q, dq, src } = this
    const err = logarithm(R, target)
    const angle = err.length()
    const direction = angle > 1e-10 ? err.clone().divideScalar(angle) : V()
    const change = direction.clone().applyMatrix3(chain.locked)
    let secs = 0
    for (let j = 0; j < 3; j++) {
      const v = change.getComponent(j)
      secs += Math.abs(v) / src.jets[j + (v > 0 ? 3 : 0)].limit
    }
    const brake = 0.78 / Math.max(secs, 0.2)
    const desired = direction.multiplyScalar(
      Math.min(1.24, 2.55 * angle, Math.sqrt(2 * brake * angle)),
    )
    const predicted = this.w.clone().lerp(desired, 1 - Math.exp(-7.5 * h))
    const previous = H.clone().applyQuaternion(R.clone().invert())
    const free = previous.clone().sub(wheel).applyMatrix3(chain.inverse)
    const rates = this.rates(predicted.clone().sub(free), h)
    // Allocate the remaining momentum first to the rotors, then to the jets.
    const need = predicted.applyMatrix3(chain.locked).sub(previous).add(wheel)
    for (let j = 0; j < q.length; j++) need.addScaledVector(chain.parts[j + 1].H, rates[j])
    const dw = V()
    for (let i = 0; i < 3; i++) {
      const old = wheel.getComponent(i),
        cap = this.capacity.getComponent(i),
        limit = h * this.torque.getComponent(i)
      const increment = clamp(
        -need.getComponent(i),
        Math.max(-limit, -cap - old),
        Math.min(limit, cap - old),
      )
      dw.setComponent(i, increment)
    }
    const jets = this.manifold.apply(chain, need.add(dw), h, this.articulated)
    this.jetPulse.copy(jets.delta)
    this.level = jets.duty
    this.attitudeNs += jets.impulse
    // Time-centred Lie-group update. Only external jets can change inertial H.
    const midR = increment(R.clone(), this.w, h / 2)
    const external = jets.delta.applyQuaternion(midR)
    const hmid = H.clone().addScaledVector(external, 0.5).applyQuaternion(midR.clone().invert())
    const vmid = dq.map((v, j) => (v + rates[j]) * 0.5)
    if (this.articulated) chain.pose(q.map((v, j) => v + vmid[j] * h * 0.5))
    const midW = chain.omega(hmid, wheel.clone().addScaledVector(dw, 0.5), vmid)
    increment(R, midW, h)
    H.add(external)
    wheel.add(dw)
    this.wheelUse = Math.max(...wheel.toArray().map((v, i) => Math.abs(v) / src.wheel[i]))
    if (this.articulated) {
      for (let j = 0; j < q.length; j++) q[j] += vmid[j] * h
      this.dq = rates
      chain.pose(q)
    }
    this.w.copy(chain.omega(H.clone().applyQuaternion(R.clone().invert()), wheel, this.dq))
    this.peakRate = Math.max(this.peakRate, this.w.length())
    this.turnError = logarithm(R, target).length()
    this.accumulatedError += this.turnError ** 2 * h
    this.time += h
    this.rms = Math.sqrt(this.accumulatedError / this.time)
    // Separate ideal translational actuator through the COM.
    const a = this.force
    if (position) {
      const offset = position.clone().sub(this.xyz)
      const speed = Math.min(25, 1.3 * offset.length(), Math.sqrt(2 * 7 * offset.length()))
      a.copy(offset).setLength(speed).sub(this.velocity).multiplyScalar(3.5).clampLength(0, 9)
    } else
      a.copy(local)
        .clampLength(0, 1)
        .applyQuaternion(midR)
        .multiplyScalar(boost ? 13 : 5.5)
    this.xyz.addScaledVector(this.velocity, h).addScaledVector(a, 0.5 * h * h)
    this.velocity.addScaledVector(a, h)
    this.translationNs += src.mass * a.length() * h
    this.counter++
  }
}
