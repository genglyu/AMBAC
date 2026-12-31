// Zeong can brace the arms so that skirt, chest and hand flows span
// opposing torque directions at *zero* resultant force. Recheck both
// signs and steering delay at the requested axis before relying on it.
import { Vector3 } from 'three'
import { rad } from './mechanics.js'
import { Engines } from './engines.js'
import { Equipped } from './equipment.js'
import { Attitude, logarithm, fastRoll, rollRate } from './rotation.js'
import { Rehearsal } from './stroke.js'
import { loss, criteria } from './loss.js'
import { authority } from './wrench.js'
import { pathLimits } from './power.js'
import { defaultPosition, defaultVelocity } from './deviation.js'
import library from './pivots.json' with { type: 'json' }

const V = (...v) => new Vector3(...v)
const norm = (a) => Math.max(...a.map(Math.abs))
const distance = (a, b) => norm(a.map((x, j) => x - b[j]))
const sum = (a) => a.reduce((s, v) => s + v, 0)
// The 26 reference directions are the vertices, edge centres and face
// centres of a cube. Project the requested direction onto the nearest
// face. In each octant the ordered components pick a triangle with
// vertices (1,0,0), (1,1,0), (1,1,1), up to signs and permutation.
// Equal components give zero weight to the ambiguous vertex. Interpolate
// angle separately so midpoint ties cannot jump to a different policy.
export function limbEstimate(angle, axis, fast) {
  const refs = library.reference
    .filter((r) => r.mode === (fast ? 'fast' : 'normal'))
    .sort((a, b) => a.degrees - b.degrees)
  const xyz = axis.toArray()
  const order = [0, 1, 2].sort((a, b) => Math.abs(xyz[b]) - Math.abs(xyz[a]))
  const length = Math.abs(xyz[order[0]])
  if (!length || !refs.length || !(angle > 0)) return null
  const vertex = [0, 0, 0]
  const corners = []
  for (let i = 0; i < 3; i++) {
    const j = order[i]
    const next = i === 2 ? 0 : Math.abs(xyz[order[i + 1]])
    const weight = (Math.abs(xyz[j]) - next) / length
    vertex[j] = Math.sign(xyz[j])
    if (weight > 0) corners.push({ weight, point: vertex.slice() })
  }

  const deg = angle / rad
  const lo = refs.findLast((r) => r.degrees <= deg) ?? refs[0]
  const hi = refs.find((r) => r.degrees >= deg) ?? refs.at(-1)
  const t = lo === hi ? 0 : (deg - lo.degrees) / (hi.degrees - lo.degrees)
  const mix =
    lo === hi
      ? [[lo, deg / lo.degrees]]
      : [
          [lo, 1 - t],
          [hi, t],
        ]
  const estimate = { seconds: 0, positive: 0, angle: 0, impulse: 0 }
  for (const [sample, factor] of mix) {
    for (const { weight, point } of corners) {
      const row = sample.rows.find(([d]) => d.every((x, j) => x === point[j]))
      if (!row?.[1]) return null
      estimate.seconds += weight * factor * row[1]
      estimate.positive += weight * factor * row[2]
      estimate.angle += weight * factor * row[3]
    }
  }
  return estimate
}
function baseline(p, angle, axis) {
  const fast = !!p.boost
  const estimate = limbEstimate(angle, axis, fast)
  return estimate ? loss(p.calibration, p.model.mass, estimate, fast) : null
}

// Servo motion and early arm thrust overlap. Their net cost cannot be
// recovered by adding up a separate arm time and a static thrust time.
// Only replay a price from exactly this trim and window. A moved arm,
// changed tolerance or free steering returns to the local prediction.
function calibrated(p, error) {
  const s = p.deviation.active
  if (
    !library.prices ||
    !s ||
    p.motion ||
    s.maxX !== defaultPosition ||
    s.maxV !== defaultVelocity ||
    s.duration > 0.5 ||
    s.dx.length() > 1e-8 ||
    s.dv.length() > 1e-9 ||
    p.H.length() > 1e-7 ||
    p.model !== p.chain ||
    distance(p.src.q0, p.q) > 1e-9 ||
    norm(p.dq) > 1e-9 ||
    p.manifold.ports.some((b) => b.servo.lengthSq() > 1e-14)
  )
    return null
  const near = []
  const angle = error.length() / rad
  let scale = 0
  for (const row of library.prices) {
    if (row.window !== s.horizon) continue
    const offset = Math.abs(angle - row.angle)
    const inside = angle >= 30 && angle <= 90
    const span = inside ? 30 : 10
    if (!(offset < span)) continue
    scale = inside ? 1 : 1 - offset / span
    const factor = 1 - offset / span
    const axis = V(...row.axis).normalize()
    if (
      axis
        .clone()
        .multiplyScalar(row.angle * rad)
        .distanceTo(error) < 1e-7
    )
      return { exact: row }
    if (row.forecasts) {
      const dist = axis.distanceToSquared(error.clone().normalize())
      if (dist < 1.9) near.push({ row, weight: factor * (1 / (0.05 + dist)) ** 3 })
    }
  }
  if (!near.length) return null
  return { near, scale }
}

// Interpolate measured minus predicted values independently for each
// posture and preview policy. At each angle use inverse distance weights
// between unit axes, then blend neighbouring turn angles. Outside the
// measured range taper back to the local prediction over ten degrees.
// Directional authority and leakage are still solved for the new target.
function compensate(model, key, quick, raw) {
  if (!model?.near) return raw
  const delta = [0, 0, 0, 0]
  let sum = 0
  for (const { row, weight } of model.near) {
    const estimate = row.forecasts[key]
    const measured = row.actions[key]?.find((a) => a[0] === quick)
    if (!estimate || !measured) continue
    sum += weight
    for (let i = 0; i < 4; i++) delta[i] += weight * (measured[i + 1] - estimate[i])
  }
  if (!sum) return raw
  return raw.map((x, i) => Math.max(i === 0 ? x / 2 : 0, x + (model.scale * delta[i]) / sum))
}

export function pivotChoice(p, error, roll, continuous = false, only = null) {
  if (
    p.src.name !== 'zeong' ||
    p.noPropellant ||
    p.calibration.urdfHash !== library.urdf ||
    p.calibration.absentLinks?.length ||
    p.calibration.loads?.length ||
    p.H.length() / p.chain.mass > 1e-5
  )
    return null
  const angle = error.length(),
    u = error.clone().normalize()
  const reference = roll || continuous || !p.articulated ? null : baseline(p, angle, u)
  const pure = reference?.score ?? Infinity
  const model = only || roll ? null : calibrated(p, error)
  const prices = model?.exact
  const rehearsal = new Rehearsal(p, p.commanded)
  const c = rehearsal.chain,
    e = new Engines(p.calibration)
  let winner
  const ranking = []
  for (const pose of p.articulated ? [...library.poses, ...library.fixed] : library.fixed) {
    if (only && only !== pose) continue
    if (!p.articulated && distance(pose.q, p.q) > 1e-9) continue
    const R = rehearsal.move(p.R.clone(), p.q, pose.q, 7)
    const d = roll ? V(roll * Math.PI * 0.5, 0, 0) : logarithm(R, p.commanded)
    const arc = d.length()
    const axis = d.normalize()
    c.pose(pose.q)
    e.position(c, pose.servo, 5)
    // The first move also checks the departure angle. Read the valve
    // gate at rest for this candidate, independent of the previous pose.
    e.position(c, pose.servo, 0)
    const pos = authority(e, c, axis),
      neg = authority(e, c, axis.clone().negate())
    if (!pos || !neg) continue
    const task = library.fixed.includes(pose) ? 'fixed' : 'pivot'
    const append = (value, quick) => {
      const candidate = {
        task,
        sample: pose.trialSeed,
        source: prices ? 'replay' : 'forecast',
        ...(model?.near ? { calibrated: true } : {}),
        quick,
        ...value,
      }
      ranking.push(candidate)
      if (!winner || value.score < winner.cost.score) winner = { pose, cost: candidate, pos, neg }
    }
    if (prices) {
      for (const [quick, seconds, angle, positive, impulse] of prices.actions[pose.trialSeed] ||
        []) {
        append(loss(p.calibration, c.mass, { angle, positive, impulse, seconds }, p.boost), quick)
      }
      continue
    }
    const lim = pathLimits(p.calibration, c, p.q, pose.q)
    const est = lim?.estimate() || { time: 0, positive_J: 0 }
    const slew = Math.max(
      ...e.ports.map((b, j) =>
        b.speed ? b.servo.distanceTo(p.manifold.ports[j].servo) / (b.speed * rad) : 0,
      ),
    )
    const rate = Math.sqrt((2 * arc) / (1 / pos.alpha + 1 / neg.alpha))
    const plus = rate / pos.alpha,
      minus = rate / neg.alpha
    const seconds = Math.max(slew, est.time) + plus + minus
    const impulse = plus * sum(pos.values) + minus * sum(neg.values)
    const moving = logarithm(p.R, R)
    const excess =
      moving.addScaledVector(u, -Math.max(0, Math.min(angle, moving.dot(u)))).length() / rad
    const estimate = [seconds, excess, est.positive_J, impulse]
    for (const quick of model?.near ? [false, true] : [null]) {
      const [duration, angle, positive, ns] = compensate(model, pose.trialSeed, quick, estimate)
      const cost = loss(
        p.calibration,
        c.mass,
        { angle, positive, impulse: ns, seconds: duration },
        p.boost,
      )
      append(cost, quick)
    }
  }
  const preferred = winner && winner.cost.score < pure
  if (reference) ranking.push({ task: 'limbs', ...reference })
  p.turnRanking = ranking
  const cost = preferred ? winner.cost : reference && { task: 'limbs', ...reference }
  p.turnChoice = cost && { ...cost, eligible: ranking.length, pure_score: reference?.score ?? null }
  if (!preferred) return null
  const pivot = new Pivot(p, winner.pose, ranking)
  pivot.quick = winner.cost.quick
  pivot.boost = p.boost
  pivot.target = p.commanded.clone()
  pivot.decision = p.turnChoice
  pivot.positive = winner.pos
  pivot.negative = winner.neg
  return pivot
}

export class Pivot {
  constructor(p, pose, ranking) {
    this.pose = pose
    this.ranking = ranking
    this.limits = null
    this.phase = 'deploy'
    this.fire = false
    this.scratch = new Equipped(p.calibration)
  }
  next(p, roll, control) {
    if (roll || p.boost !== this.boost || p.motion || this.target?.angleTo(p.commanded) > 1e-6)
      this.quick = null
    this.base = null
    this.fire = false
    this.linear = !!p.motion
    this.roll = roll
    const passive = !this.goal && p.passive && !p.standard && !p.hold
    if (passive) {
      this.phase = 'coast'
      return p.q.slice()
    }
    this.stopping =
      !this.goal &&
      !!(p.station || p.hold || p.standard || p.despin || (p.motion && !control.turning && !roll))
    if (this.stopping && p.H.length() / p.chain.mass < 1e-5) return null
    if (distance(p.q, this.pose.q) > 1e-10 || norm(p.dq) > 1e-8) {
      this.phase = 'deploy'
      if (!this.limits) {
        if (norm(p.dq) > 1e-6) return p.q.slice()
        this.limits = pathLimits(p.calibration, this.scratch, p.q, this.pose.q)
      }
      // Start applying the commanded couple before the arm motion is
      // completely finished, but only with authority in *both* signs.
      this.overlap = distance(p.q, this.pose.q) < 0.46
      return this.pose.q
    }
    this.overlap = false
    this.error = this.stopping ? V() : logarithm(p.R, this.goal || p.commanded)
    this.fire = true
    return this.pose.q
  }
  // During arm deployment or nozzle slew, the desired moment may
  // require a small unbalanced thrust. Compare its impulse against
  // waiting for the balanced pose. The real midpoint vector is also
  // checked by the common inertial budget before opening any valves.
  preview(p) {
    const state = p.deviation.active
    if (
      !state ||
      !this.positive ||
      !this.negative ||
      this.linear ||
      this.goal ||
      this.roll ||
      this.stopping ||
      p.passive ||
      p.turnError < 0.08
    )
      return null
    const horizon = Math.max(2, state.horizon - state.duration)
    const available =
      Math.min(state.maxV, (state.maxX - state.dx.length()) / horizon) - state.dv.length()
    if (available < 0.0001) return null
    const axis = logarithm(p.R, p.commanded).normalize()
    const leak = Math.min(0.1, available / (Math.sqrt(3) * 0.43))
    const early = authority(p.manifold, p.model, axis, null, leak)
    if (!early) return null
    // Limit acquisition speed to the reverse bank measured at the
    // target posture. Do not extrapolate a one-way acceleration.
    const rate = p.H.clone().applyQuaternion(p.R.clone().invert()).applyMatrix3(p.model.inverse)
    const limit = 0.5 * Math.sqrt(this.negative.alpha * p.turnError)
    if (rate.dot(axis) >= limit) return null
    const saved = early.alpha / this.positive.alpha
    const dImpulse = sum(early.values) - saved * sum(this.positive.values)
    const { time_s, gain_m_s } = criteria
    const weights = (this.quick == null && p.calibration.weights) || criteria.weights
    const extra =
      (weights.fuel * dImpulse) / (p.model.mass * gain_m_s) - (weights.time * saved) / time_s
    if (!(this.quick ?? p.boost) && extra > 0) return null
    const level = Math.min(1, this.negative.alpha / early.alpha)
    return early.values.map((f) => f * level)
  }
  allocate(p, h) {
    const e = p.manifold,
      c = p.model
    e.close()
    e.position(c, this.pose.servo, h)
    if (!this.fire && this.phase !== 'deploy') return
    if (
      !this.fire ||
      e.ports.some((b) => b.blocked === 'slewing' || b.servo.distanceTo(b.demand) > 1e-8)
    ) {
      if (this.fire) this.phase = 'slew'
      const preview = this.preview(p)
      if (preview && e.command(c, preview)) return
      if (this.fire || !this.overlap) return
    }
    if (!this.fire) {
      const arc = logarithm(p.R, this.goal || p.commanded)
      if (this.stopping || arc.length() < 0.12) return
      const axis = arc.normalize()
      const pos = authority(e, c, axis),
        neg = authority(e, c, axis.clone().negate())
      if (!pos || !neg) return
      const gain = Math.min(1, neg.alpha / pos.alpha)
      e.command(
        c,
        pos.values.map((x) => gain * x),
      )
      return
    }
    const w = p.w
    const d = this.error
    const angle = d.length()
    const axis = angle > 1e-8 ? d.clone().normalize() : w.clone().normalize()
    const negative = angle > 1e-8 ? authority(e, c, axis.clone().negate()) : null
    const gyro = V().crossVectors(w, w.clone().applyMatrix3(c.locked)).applyMatrix3(c.inverse)
    let brake = 0.92 * (negative?.alpha || 0)
    if (brake && w.dot(axis) > 0.02 && gyro.lengthSq() > 1e-10) {
      // A zero-spin estimate can badly overstate the available braking
      // about an oblique axis. Reserve the moment required to cancel
      // gyroscopic precession before committing to another acceleration.
      const request = gyro.clone().addScaledVector(w.clone().normalize(), -brake)
      const length = request.length()
      const actual = authority(e, c, request.normalize())
      if (actual && length > 1e-8) brake *= Math.min(1, (0.94 * actual.alpha) / length)
    }
    const stopping = Math.max(
      0,
      Math.sqrt(2 * brake * angle + 0.25 * h * h * brake * brake) - 0.5 * h * brake,
    )
    const speed = Math.min(
      stopping,
      (angle / h) * 0.6,
      (p.fastSight ? fastRoll : (this.quick ?? p.boost) ? rollRate : 30) * rad,
    )
    const needed = axis.multiplyScalar(speed).sub(w).divideScalar(h)
    const target = needed.add(gyro)
    const length = target.length()
    const torque = length > 1e-6 ? authority(e, c, target.normalize()) : null
    const drive =
      this.linear && !this.stopping
        ? authority(e, c, V(), null, 0, p.wanted.clone().applyQuaternion(p.R.clone().invert()))
        : null
    // Keep the braking envelope based on rated authority. Today's
    // surplus is useful for tracking, but may run out before reversal.
    const turn = torque ? Math.min(drive ? 0.58 : 1, length / (torque.alpha * e.ceiling)) : 0
    const cruise = drive ? 1 - turn : 0
    const request = e.ports.map(
      (b, i) => turn * (torque?.values[i] || 0) + cruise * (drive?.values[i] || 0),
    )
    if (!e.command(c, request)) {
      this.phase = 'blocked'
      return
    }
    e.throttle(e.ceiling)
    this.base = drive ? drive.values.map((x) => cruise * x * e.ceiling) : null
    this.phase = turn ? 'power' : 'coast'
  }
}

// Align a high-thrust burn without prescribing the final roll. Include
// the extra rotation from closing the limbs after the torque manoeuvre.
export function redirectPivot(p, end, normal, direction) {
  const expected = new Rehearsal(p, p.R)
  const turn = (axis) => {
    if (axis.dot(direction) < -1 + 1e-9) {
      const u = V().crossVectors(axis, Math.abs(axis.z) > 0.9 ? V(0, 1, 0) : V(0, 0, 1))
      return new Attitude().setFromAxisAngle(u.normalize(), Math.PI)
    }
    return new Attitude().setFromUnitVectors(axis, direction)
  }
  const current = normal.clone().applyQuaternion(expected.move(p.R.clone(), p.q, end, 18))
  const initial = turn(current).multiply(p.R)
  const pivot = pivotChoice(p, logarithm(p.R, initial), 0, true)
  if (!pivot) return null
  const pose = pivot.pose.q
  const R = expected.move(p.R.clone(), p.q, pose, 24)
  const result = expected.move(R.clone(), pose, end, 72)
  pivot.goal = turn(normal.clone().applyQuaternion(result)).multiply(R)
  return pivot
}
