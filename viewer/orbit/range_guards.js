// Working ranges for the carried equipment, in addition to the URDF stops.
// A half-space is a set of [joint, coefficient] pairs and its minimum
// weighted angle in degrees. They are applied in rehearsal and on the
// running servo, including the stopping reserve when moving toward a load.
import { rad, clamp } from './mechanics.js'

// The axe head hangs across the right thigh in the relaxed pose.
// Raise the forearm before tucking the knee or spreading the feet.
export const axeCarry = [26, 42, 0, 65].map((x) => x * rad)

// For a linear rate ramp the displacement of this tick is h*(v+w)/2.
// Reserve another h*w/2 in the direction of w to allow a stop next tick.
// At a reversal the interior extremum is bounded by the previous reserve
// h*|v|/2. Intersect the whole power arbitration interval, so even a
// precomputed pulse or an interrupted transfer obeys the installed URDF.
export function enforceStops(src, q, dq, rates, lo, hi, h) {
  const [lower, upper] = src.motors.urdf_bounds_rad
  for (let i = 0; i < q.length; i++) {
    const mid = q[i] + 0.5 * h * dq[i]
    const low = Math.min(0, (lower[i] - mid) / h)
    const high = Math.max(0, (upper[i] - mid) / h)
    // Do not convert round-off at an exactly parked bearing into a new
    // trajectory. This tolerance is in radians, independent of the step.
    const eps = 1e-12 / h
    if (lo[i] < low - eps || hi[i] > high + eps || rates[i] < low - eps || rates[i] > high + eps) {
      lo[i] = clamp(lo[i], low, high)
      hi[i] = clamp(hi[i], low, high)
      rates[i] = clamp(rates[i], low, high)
    }
  }
}

const rightHand = [
  [
    [
      [5, 1],
      [15, -1],
    ],
    5,
  ],
  [
    [
      [5, 1],
      [15, -1],
      [14, -0.42],
    ],
    5 - 0.42 * 20,
  ],
]
const shield = [
  [
    [
      [1, 1],
      [9, -1],
    ],
    4,
  ],
  [
    [
      [1, 1],
      [9, -1],
      [8, -0.18],
    ],
    4 - 0.18 * 20,
  ],
]
export function guard(c, lo, hi) {
  if (!c.kit) return []
  const lower = (j, x) => {
    lo[j] = Math.max(lo[j], x * rad)
  }
  const upper = (j, x) => {
    hi[j] = Math.min(hi[j], x * rad)
  }
  const planes = []
  if (c.kit.items.launcher) {
    // The axe head crosses the back of the right leg. Its handle can
    // also reach the left boot during a strongly twisted knee tuck.
    upper(10, 5)
    upper(11, 79)
    upper(15, 41)
    upper(17, 79)
    for (const [a, b] of c.kit.transfer.envelope.hip)
      planes.push([
        [
          [14, 1],
          [17, -a],
        ],
        b,
      ])
  }
  if (c.shield && !c.throw) {
    lower(0, -14)
    upper(3, 65)
    upper(9, 30)
    upper(11, 80)
    planes.push(...shield)
  }
  if (c.hand === 'saber' && !c.transferring) {
    lower(4, -14)
    lower(5, 15)
    // The hilt can hit an abducted knee. Keep the same clearance
    // between the arm and thigh as when the rifle is in the hand.
    upper(15, 30)
    upper(17, 80)
    planes.push(...rightHand)
    // The stowed rifle crosses the waist. The left shin reaches it
    // during a wide tuck and the right shin during hip extension.
    upper(9, 36)
    lower(14, -23)
  }
  if (c.hand === 'rifle' && !c.transferring) {
    lower(4, -12)
    lower(5, 14)
    lower(6, 0)
    upper(7, 63)
    upper(15, 30)
    upper(17, 80)
    planes.push(...rightHand)
  }
  return planes
}

export function project(c, q, lo, hi, planes = c.constraints) {
  for (let i = 0; i < q.length; i++) q[i] = clamp(q[i], lo[i], hi[i])
  for (const [row, b] of planes) {
    let slack = -b * rad
    for (const [j, a] of row) slack += a * q[j]
    // Prefer to open the loaded arm or raise the hip before taking
    // stroke away from the leg.
    for (const [j, a] of row) {
      if (slack >= 0) break
      const next = clamp(q[j] - slack / a, lo[j], hi[j])
      slack += a * (next - q[j])
      q[j] = next
    }
  }
  return q
}
