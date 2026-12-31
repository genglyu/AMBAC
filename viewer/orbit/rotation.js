// Keep the flight integrator independent of host libm. In particular, even
// a one-ulp discrepancy in a joint rotation can change a saturated valve
// sequence in a hidden-mass rehearsal. The renderer still uses Three.js.
import { Quaternion, Vector3 } from 'three'

// Reticle input gain. The body still has to follow under the measured
// rate, power, clearance and momentum constraints.
export const fastLook = 1.5
export const rollRate = 42
export const fastRoll = fastLook * rollRate

const half = Math.PI / 2
const tail = 6.123233995736766e-17

// Taylor series on [-pi/4, pi/4], with the first omitted term < 3e-18.
// Only bounded joint/vehicle rotations are integrated here.
function sinReduced(x, z) {
  let p = 1 / 355687428096000
  p = 1 / 1307674368000 + z * p
  p = 1 / 6227020800 + z * p
  p = 1 / 39916800 + z * p
  p = 1 / 362880 + z * p
  p = 1 / 5040 + z * p
  p = 1 / 120 + z * p
  p = 1 / 6 + z * p
  return x + x * z * p
}

function cosReduced(z) {
  let p = 1 / 6402373705728000
  p = 1 / 20922789888000 + z * p
  p = 1 / 87178291200 + z * p
  p = 1 / 479001600 + z * p
  p = 1 / 3628800 + z * p
  p = 1 / 40320 + z * p
  p = 1 / 720 + z * p
  p = 1 / 24 + z * p
  p = 1 / 2 + z * p
  return 1 + z * p
}

export function sine(theta) {
  const n = Math.round(theta / half)
  const x = theta - n * half - n * tail
  const z = -x * x
  return (n & 2 ? -1 : 1) * (n & 1 ? cosReduced(z) : sinReduced(x, z))
}

export function tangent(theta) {
  return sine(theta) / sine(half - theta)
}

function quadrant(y, x) {
  // atan2 for nonnegative arguments. Reciprocal and pi/4 reduction
  // ensure |u| <= sqrt(2)-1 before summing the alternating series.
  if (!y) return 0
  const swapped = y > x
  const r = swapped ? x / y : y / x
  const shifted = r > Math.SQRT2 - 1
  const u = shifted ? (r - 1) / (r + 1) : r
  let a = 0
  const z = -u * u
  for (let k = 43; k > 0; k -= 2) a = 1 / k + z * a
  const t = (shifted ? half / 2 : 0) + u * a
  return swapped ? half - t : t
}

export class Attitude extends Quaternion {
  angleTo(q) {
    const d = Math.min(1, Math.abs(this.dot(q)))
    return 2 * quadrant(Math.sqrt(1 - d * d), d)
  }
  setFromAxisAngle(axis, angle) {
    const theta = angle * 0.5,
      n = Math.round(theta / half)
    const x = theta - n * half - n * tail,
      z = -x * x
    const a = sinReduced(x, z),
      b = cosReduced(z)
    const s = (n & 2 ? -1 : 1) * (n & 1 ? b : a)
    const c = ((n + 1) & 2 ? -1 : 1) * (n & 1 ? a : b)
    return this.set(axis.x * s, axis.y * s, axis.z * s, c)
  }
  slerp(q, t) {
    if (t === 0) return this
    if (t === 1) return this.copy(q)
    const d = this.dot(q),
      cos = Math.min(1, Math.abs(d))
    const s = Math.sqrt(1 - cos * cos)
    const angle = quadrant(s, cos)
    const a = s > 1e-7 ? sine((1 - t) * angle) / s : 1 - t
    const b = (d < 0 ? -1 : 1) * (s > 1e-7 ? sine(t * angle) / s : t)
    return this.set(
      a * this.x + b * q.x,
      a * this.y + b * q.y,
      a * this.z + b * q.z,
      a * this.w + b * q.w,
    ).normalize()
  }
}

export function logarithm(from, to) {
  const q = from.clone().invert().multiply(to).normalize()
  const v = new Vector3(q.x, q.y, q.z)
  const s = v.length()
  if (s < 1e-12) return v.setScalar(0)
  return v.multiplyScalar(((q.w < 0 ? -2 : 2) * quadrant(s, Math.abs(q.w))) / s)
}
export function increment(q, rate, h) {
  const angle = rate.length() * h
  if (angle > 1e-13)
    q.multiply(new Attitude().setFromAxisAngle(rate.clone().normalize(), angle)).normalize()
  return q
}

const axes = [new Vector3(0, 0, 1), new Vector3(0, 1, 0), new Vector3(1, 0, 0)]
export function aim(q, dx, dy, roll = 0) {
  const r = new Attitude()
  if (dx) q.multiply(r.setFromAxisAngle(axes[0], -dx))
  if (dy) q.multiply(r.setFromAxisAngle(axes[1], dy))
  if (roll) q.multiply(r.setFromAxisAngle(axes[2], roll))
  return q.normalize()
}
