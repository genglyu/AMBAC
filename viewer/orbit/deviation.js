// One vector budget per continuous manoeuvre. Changing a key, adding
// roll, looking about or changing Shift does not renew the allowance.
// The counterfactual coasts at entry velocity and receives the planned
// translation wrench, including any deliberately accepted off-axis gain.
import { Vector3 } from 'three'
import { rad } from './mechanics.js'

export const positionLimits = [0, 0.05, 0.1, 0.25, 0.5, 1, 2, 5]
export const velocityLimits = [0, 0.005, 0.01, 0.025, 0.05, 0.1, 0.2, 0.5]
export const defaultPosition = 0.5,
  defaultVelocity = 0.05
export const finiteHorizon = 18,
  freeHorizon = 60
// The same inertial momentum can imply more spin as limbs retract.
// Leave margin below the 0.5 deg/s acceptance band for that change.
export const spinRelease = 0.05 * rad,
  spinTracking = 0.2 * rad
const V = () => new Vector3()
const eps = 1e-10
export const speedWithin = (speed, limit) => speed <= limit + eps
function within(dx, dv, maxX, maxV) {
  return dx.length() <= maxX + eps && speedWithin(dv.length(), maxV)
}

export class Deviation {
  constructor() {
    this.history = []
    this.active = null
    this.reference = V()
  }
  close(reason) {
    if (this.active) {
      this.history.push({ ...this.read(), end: reason })
      this.active = null
    }
  }
  begin(p, control) {
    this.reference.setScalar(0)
    const excluded = p.station || p.stabilizing || p.chain.throw || p.chain.change
    const steering = !!(
      control.roll ||
      (!p.passive && !p.standard && (!p.motion || control.turning))
    )
    const enabled = !excluded && (steering || p.motion || p.pair?.fire)
    if (this.active && (excluded || p.chain.mass !== this.active.mass)) this.close('interrupted')
    if (!enabled && this.active) {
      if (p.time - this.active.last >= 0.5) this.close('released')
      return
    }
    if (!enabled) return
    const x = control.positionLimit ?? defaultPosition
    const v = control.velocityLimit ?? defaultVelocity
    if (!this.active)
      this.active = {
        start: p.time,
        last: p.time,
        duration: 0,
        mass: p.chain.mass,
        extra: V(),
        horizon: control.continuous ? freeHorizon : finiteHorizon,
        entry: p.velocity.clone(),
        peak: 0,
        peakSpeed: 0,
        dx: V(),
        dv: V(),
        ref: V(),
        maxX: x,
        maxV: v,
        turns: false,
        translation: false,
        limited: 0,
        boost: false,
        assisted: 0,
        largestAngle: 0,
      }
    const s = this.active
    s.last = p.time
    s.maxX = x
    s.maxV = v
    s.boost ||= !!control.boost
    s.turns ||= steering || p.preparing
    s.translation ||= !!p.motion && !p.preparing
  }
  // Intersect a line of possible adjustments with both Euclidean balls.
  // A future coast test reserves distance for the velocity already added.
  // Check the Shift cone against the *sum* of all outlets per tick, too.
  scale(extra, h, axis = null, tolerance = 0, brakePlanned = false) {
    const s = this.active
    if (!s) return extra.length() < eps ? 1 : 0
    const v = V(),
      x = V(),
      f = V()
    const coast = Math.max(2, s.horizon - s.duration - h)
    const valid = (k) => {
      v.copy(s.dv).addScaledVector(extra, k * h)
      x.copy(s.dx)
        .addScaledVector(s.dv, h)
        .addScaledVector(extra, 0.5 * k * h * h)
      if (!within(x, v, s.maxX, brakePlanned ? Infinity : s.maxV)) return false
      if (!brakePlanned && x.addScaledVector(v, coast).length() > s.maxX + eps) return false
      if (axis) {
        f.copy(this.reference).addScaledVector(extra, k)
        const along = f.dot(axis)
        if (along < 0 || f.addScaledVector(axis, -along).length() > tolerance * along + eps)
          return false
      }
      return true
    }
    if (valid(1)) return 1
    if (!valid(0)) return 0
    let lo = 0,
      hi = 1
    for (let i = 0; i < 24; i++) {
      const mid = 0.5 * (lo + hi)
      if (valid(mid)) lo = mid
      else hi = mid
    }
    return lo
  }
  sample(p, h) {
    const s = this.active
    if (!s) return
    if (s.mass !== p.chain.mass) {
      this.close('mass')
      return
    }
    // p.force is the delivered midpoint acceleration in world axes,
    // after the plume, power and supply checks. Integrate the difference
    // directly. Subtracting two large coasting positions can perturb the
    // small remaining budget enough to switch a later braking decision.
    const extra = s.extra.subVectors(p.force, this.reference)
    s.dx.addScaledVector(s.dv, h).addScaledVector(extra, 0.5 * h * h)
    s.dv.addScaledVector(extra, h)
    s.ref.addScaledVector(this.reference, h)
    s.duration = p.time - s.start
    s.peak = Math.max(s.peak, s.dx.length())
    s.peakSpeed = Math.max(s.peakSpeed, s.dv.length())
    s.largestAngle = Math.max(s.largestAngle, p.turnError / rad)
    if (p.manifold.moment.length() > 1e-4) s.assisted += h
  }
  read() {
    const s = this.active
    if (!s) return this.history.at(-1) || null
    return {
      start_s: s.start,
      duration_s: s.duration,
      horizon_s: s.horizon,
      mode: s.turns ? (s.translation ? 'mixed' : 'turn') : 'translate',
      initial_m_s: s.entry.toArray(),
      intended_gain_m_s: s.ref.toArray(),
      extra_m: s.dx.toArray(),
      extra_m_s: s.dv.toArray(),
      peak_m: s.peak,
      peak_m_s: s.peakSpeed,
      terminal_m_s: s.dv.length(),
      position_limit_m: s.maxX,
      velocity_limit_m_s: s.maxV,
      within_limits: s.peak <= s.maxX + eps && speedWithin(s.dv.length(), s.maxV),
      limited_ticks: s.limited,
      torque_s: s.assisted,
      boost: s.boost,
      peak_angle_deg: s.largestAngle,
    }
  }
  all() {
    return this.active ? [...this.history, this.read()] : this.history.slice()
  }
}
