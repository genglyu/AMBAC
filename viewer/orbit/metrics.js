// Read the COM acceleration and inertial velocity after each physics
// tick. Do not use key duration, planning time or valve light as a proxy.
import { logarithm } from './rotation.js'
import { loss } from './loss.js'
import { speedWithin, velocityLimits } from './deviation.js'
import { dt, rad } from './mechanics.js'

const threshold = 0.005
const confirmation = Math.round(0.1 / dt)
const windowTicks = Math.round(0.25 / dt)
// Prefer the most specific online operation. Predicting the cost of
// a known pose alone does not refit the path or recompute its clock.
export function motionSource(choice) {
  if (!choice) return null
  if (choice.retrieved) return choice.projected ? 'projected' : 'practiced'
  if (choice.resumed) return 'revalidated'
  if (choice.retimed) return 'retimed'
  if (choice.refit || choice.tuned) return 'refit'
  if (choice.task === 'swing' || choice.task === 'stroke') return 'generated'
  if (choice.source === 'forecast' || choice.task === 'limbs') return 'forecast'
  return 'catalogue'
}
function firstHeld(values, level, n) {
  let streak = 0
  for (let j = 0; j < values.length; j++) {
    streak = values[j] >= level ? streak + 1 : 0
    if (streak === n) return (j + 2 - n) * dt
  }
  return null
}

export class Response {
  constructor() {
    this.records = []
    this.segment = null
    this.last = null
  }
  begin(p, boost, tolerance) {
    const s = this.segment
    if (
      s &&
      (!p.motion ||
        p.preparing ||
        s.motion !== p.motion ||
        s.boost !== boost ||
        s.tolerance !== tolerance ||
        s.direction.dot(p.wanted) < 0.99939)
    ) {
      this.records.push(this.read())
      this.last = this.records.at(-1)
      this.segment = null
    }
    if (!this.segment && p.motion && !p.preparing) {
      this.segment = {
        start: p.counter * dt,
        motion: p.motion,
        direction: p.wanted.clone(),
        boost,
        tolerance,
        work: p.power.positiveJ,
        ve: p.src.propellant.effective_m_s,
        v0: p.velocity.clone(),
        a0: p.force.dot(p.wanted),
        impulse: p.impulse,
        series: [],
        prepare: null,
        planning: 0,
        swinging: 0,
        early: 0,
        compensation: 0,
        peak: 0,
        angle: 0,
        streak: 0,
        first: null,
        cross: null,
        gain: null,
        off: 0,
        along: 0,
        ratio: null,
      }
    }
  }
  sample(p) {
    const s = this.segment
    if (!s) return
    const u = s.direction
    const dv = p.velocity.clone().sub(s.v0)
    s.along = dv.dot(u)
    s.off = dv.addScaledVector(u, -s.along).length()
    s.ratio = s.along > 1e-8 ? s.off / s.along : null
    s.acceleration = p.force.dot(u)
    s.series.push(s.acceleration)
    s.streak = s.acceleration >= threshold ? s.streak + 1 : 0
    if (s.streak === confirmation) s.first ??= (s.series.length + 1 - confirmation) * dt
    const elapsed = s.series.length * dt
    if (s.along >= 1) s.gain ??= elapsed
    if (s.v0.dot(u) < -1e-6 && p.velocity.dot(u) >= 0) s.cross ??= elapsed
    s.peak = Math.max(s.peak, s.acceleration)
    s.angle = Math.max(s.angle, p.turnError / rad)
    const plan = p.burn || p.pair
    s.phase = plan?.phase ?? (p.steering ? 'steer' : 'direct')
    if (plan?.preparation && s.series.length === 1) s.prepare = plan.preparation
    if (s.phase === 'planning') s.planning++
    if (s.phase === 'swing') {
      s.swinging++
      if (s.acceleration >= threshold) s.early++
    }
    if (s.phase === 'compensating' && p.manifold.total > 0) s.compensation++
    s.chosen = plan?.sample ?? plan?.decision?.sample ?? null
    s.outside ||= !!plan?.fallback
    s.velocity = p.velocity.dot(u)
    s.used = p.impulse - s.impulse
    s.joules = p.power.positiveJ - s.work
    s.decision = plan?.decision || s.decision
    s.ranked = plan?.ranking || s.ranked
    s.drift = p.velocity.clone().addScaledVector(u, -s.velocity).length()
    s.speed = p.w.length() / rad
    s.deviation = p.force.length() > 1e-8 ? p.force.angleTo(u) / rad : null
  }
  read() {
    const s = this.segment
    if (!s) return this.last
    const tail = s.series.slice(-windowTicks)
    const mean = tail.reduce((a, b) => a + b, 0) / windowTicks
    const valid =
      tail.length === windowTicks &&
      mean >= threshold &&
      tail.every((a) => Math.abs(a - mean) < 0.05 * mean)
    return {
      start_s: s.start,
      duration_s: s.series.length * dt,
      direction: s.direction.toArray(),
      boost: s.boost,
      tolerance: s.tolerance,
      initial_velocity_m_s: s.v0.toArray(),
      initial_axial_m_s2: s.a0,
      onset_s: s.first,
      preparation: s.prepare,
      from_preparation_s:
        s.prepare && s.first != null ? s.start - s.prepare.start_s + s.first : null,
      planning_s: s.planning * dt,
      deployment_s: s.swinging * dt,
      early_thrust_s: s.early * dt,
      compensating_s: s.compensation * dt,
      t90_s: valid ? firstHeld(s.series, 0.9 * mean, windowTicks) : null,
      add_1m_s_s: s.gain,
      velocity_reversal_s: s.cross,
      along_m_s: s.velocity,
      lateral_m_s: s.drift,
      gain_m_s: s.along,
      added_lateral_m_s: s.off,
      drift_ratio: s.ratio,
      angle_deg: s.deviation,
      peak_axial_m_s2: s.peak,
      final_axial_m_s2: valid ? mean : null,
      max_attitude_deg: s.angle,
      last_spin_deg_s: s.speed,
      impulse_Ns: s.used,
      work_J: s.joules,
      equivalent_kg: s.used / s.ve,
      decision: s.decision || null,
      motion_source: motionSource(s.decision),
      candidates: s.ranked || [],
      phase: s.phase,
      candidate: s.chosen,
      boost_unavailable: s.outside,
    }
  }
  all() {
    return this.segment ? [...this.records, this.read()] : this.records.slice()
  }
}

// Angle outside the target arc is measured in rotation-vector space at
// the start pose, with the projection clipped to the requested segment.
// Use the same statistic in forecasts, the flight test and the mass probe.
export class TurnMeasure {
  constructor(p, goal, { calibrate = false } = {}) {
    this.basis = { motors: p.src.motors, propellant: p.src.propellant, weights: p.src.weights }
    this.from = p.R.clone()
    this.axis = logarithm(this.from, goal)
    this.goal = goal.clone()
    this.first = null
    this.angular = null
    this.calibration = calibrate ? [] : null
    this.off = 0
    this.travel = 0
    this.overlap = 0
    this.excess = 0
  }
  sample(p) {
    const delta = logarithm(this.from, p.R)
    const t = Math.max(0, Math.min(1, delta.dot(this.axis) / Math.max(1e-20, this.axis.lengthSq())))
    this.off = Math.max(this.off, delta.addScaledVector(this.axis, -t).length() / rad)
    this.travel += (p.w.length() * dt) / rad
    if (p.manifold.total > 1 && p.dq.some((x) => Math.abs(x) > 1e-5)) this.overlap += dt
    const [lo, hi] = p.src.motors.urdf_bounds_rad
    for (const [j, q] of p.q.entries()) this.excess = Math.max(this.excess, lo[j] - q, q - hi[j])
    // Only count the last uninterrupted interval. Being pointed correctly
    // while the braking pulse is still cancelling translation is not enough.
    if (logarithm(p.R, this.goal).length() > 0.5 * rad || p.w.length() > 0.5 * rad) {
      this.angular = null
      this.first = null
      if (this.calibration) this.calibration.length = 0
      return
    }
    this.angular ??= p.counter
    const d = p.deviation.active
    const speed = d ? d.dv.length() : Infinity
    this.calibration?.push(speed)
    if (d && speedWithin(speed, d.maxV)) this.first ??= p.counter
    else this.first = null
  }
  // Offline only. A replayed manoeuvre has the same work and deviation
  // at any admissible speed tolerance, but its arrival time may differ.
  price(work) {
    if (!this.first || !this.calibration) return null
    const price = [this.first * dt, work, this.off]
    const overrides = {}
    for (const v of velocityLimits) {
      if (v === 0) continue // powered candidates are excluded at zero tolerance
      const offset = this.calibration.findLastIndex((x) => !speedWithin(x, v)) + 1
      const tick = this.angular + offset
      if (tick !== this.first) overrides[v] = offset === this.calibration.length ? null : tick * dt
    }
    if (Object.keys(overrides).length) price.push(overrides)
    return price
  }
  read(p) {
    const d = p.deviation.all()
    const ok =
      this.first > 0 &&
      (p.counter - this.first) * dt >= 0.5 &&
      this.excess < 1e-7 &&
      !p.power.violations &&
      d.length > 0 &&
      d.every((x) => x.within_limits)
    const seconds = ok ? this.first * dt : null
    const cost = ok
      ? loss(this.basis, p.chain.mass, {
          angle: this.off,
          positive: p.power.positiveJ,
          impulse: p.impulse,
          seconds,
        })
      : null
    return {
      within: ok,
      angular_entry_s:
        this.angular > 0 && (p.counter - this.angular) * dt >= 0.5 ? this.angular * dt : null,
      settled_s: seconds,
      off_axis_deg: this.off,
      travel_deg: this.travel,
      concurrent_s: this.overlap,
      excess_deg: this.excess / rad,
      deviation: d,
      cost,
    }
  }
}
