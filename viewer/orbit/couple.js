// After a powered roll the momentum need not lie on the roll axis.
// Find an opposing *couple* at a new leg pose. A different body force
// cannot be silently reclassified as intended translation on release.
import { Vector3 } from 'three'
import { Roll } from './roll.js'
import { Engines } from './engines.js'
import { increment } from './rotation.js'
import { pathLimits } from './power.js'
import { loss } from './loss.js'
import { propose } from './translation.js'
import { EquipmentSweep } from './interference.js'
import { rad, dt } from './mechanics.js'
import { finiteHorizon } from './deviation.js'
import library from './couples.json' with { type: 'json' }

const norm = (a) => Math.max(...a.map(Math.abs))
const gap = (a, b) => norm(a.map((x, i) => x - b[i]))
const V = () => new Vector3()

// The inertial H is constant during deployment. Include both its body
// rate and the angular response of the moving limbs in the forecast.
function deployment(p, c, q, seconds) {
  const R = p.R.clone(),
    rate = V(),
    mid = p.q.slice()
  const steps = 8
  for (let i = 0; i < steps; i++) {
    for (let j = 0; j < q.length; j++) mid[j] = p.q[j] + ((q[j] - p.q[j]) * (i + 0.5)) / steps
    c.pose(mid)
    rate
      .copy(p.H)
      .applyQuaternion(R.clone().invert())
      .applyMatrix3(c.inverse)
      .multiplyScalar(seconds)
    for (let j = 0; j < q.length; j++) rate.addScaledVector(c.parts[j + 1].response, q[j] - p.q[j])
    increment(R, rate, 1 / steps)
  }
  return R
}

function couple(c, e, forces) {
  if (!e.command(c, forces)) return null
  e.sum(0)
  if (!e.total || e.net.length() > 1e-7 || e.moment.length() < 1) {
    e.close()
    return null
  }
  return e.moment.clone()
}

export class SpinBrake extends Roll {
  constructor(p) {
    super(p)
    const bank = library[p.src.name]
    if (bank?.urdf !== p.src.urdfHash) throw Error('消旋姿势与当前装配不符')
    this.bank = [this.poses[1], this.poses[-1], ...bank.poses]
    this.e = new Engines(p.calibration)
    this.sweep = new EquipmentSweep(this.e.clearance)
    this.goal = null
    this.attempts = 0
    this.phase = 'braking'
    this.cycle = 0
  }
  // After firing, the arm carrying the shield must still have a
  // corridor back to its mount before an equipment change can start.
  trapped(q) {
    return this.scratch.shield && q[0] < -40 * rad && q[1] < 20 * rad && q[9] > 35 * rad
  }
  *trim(p, initial) {
    const c = this.scratch,
      e = this.e
    const H = p.H.length(),
      axis = p.H.clone().normalize()
    const q = initial.slice(),
      [lo, hi] = p.src.motors.urdf_bounds_rad
    let seconds = 0
    // The opposing, equal sole banks have only two independent
    // alignment errors. Linearize them on the tangent plane. The
    // executor still rejects any nonzero 3D resultant before firing.
    const measure = () => {
      const R = deployment(p, c, q, seconds)
      c.pose(q)
      e.geometry(c)
      const net = V(),
        moment = V()
      for (const [j, f] of this.flows.entries())
        if (f) {
          net.addScaledVector(e.ports[j].f, f)
          moment.addScaledVector(e.ports[j].arm, f)
        }
      const nominal = H / Math.max(1, moment.length())
      const reserve = p.manifold.activeBurst
      const dur = reserve?.duration(nominal, seconds) ?? nominal
      const integral = V(),
        h = p.H.clone()
      const n = e.ports.find((b, j) => this.flows[j] > 0).f
      const a = V().set(0, 0, 1)
      if (Math.abs(n.z) > 0.85) a.set(1, 0, 0)
      a.cross(n).normalize()
      const tangent = [net.dot(a) / c.mass, net.dot(a.cross(n)) / c.mass]
      if (!direction) return tangent
      if (dur < 0.1) {
        const w = p.H.clone().applyQuaternion(R.clone().invert()).applyMatrix3(c.inverse)
        increment(R, w, dur / 3)
        return [...tangent, ...moment.normalize().applyQuaternion(R).add(axis).toArray()]
      }
      const steps = Math.max(3, Math.min(16, Math.ceil(nominal * 4)))
      let elapsed = 0
      for (let k = 0; k < steps; k++) {
        // Equal angular impulse slices have unequal durations whenever
        // the shared reserve runs out or rearms during this burn.
        const until = reserve?.duration((nominal * (k + 1)) / steps, seconds)
        const span = reserve ? until - elapsed : dur / steps
        elapsed += span
        const w = h.clone().applyQuaternion(R.clone().invert()).applyMatrix3(c.inverse)
        const mid = increment(R.clone(), w, 0.5 * span)
        const impulse = moment
          .clone()
          .applyQuaternion(mid)
          .multiplyScalar(nominal / steps)
        integral.add(impulse)
        h.addScaledVector(impulse, 0.5)
        w.copy(h).applyQuaternion(mid.clone().invert()).applyMatrix3(c.inverse)
        h.addScaledVector(impulse, 0.5)
        increment(R, w, span)
      }
      return [...tangent, ...integral.normalize().add(axis).toArray()]
    }
    let converged = false,
      best = Infinity,
      previous = q.slice(),
      direction = true
    for (let i = 0; i < 15; i++) {
      yield
      if (i === 0 || i === 3 || i === 6 || i === 9)
        seconds = pathLimits(p.calibration, c, p.q, q)?.timed(1, dt).time || 0
      if (i === 10) {
        if (best > 0.45) return null
        q.splice(0, q.length, ...previous)
        direction = false
      }
      const r = measure()
      const err = Math.hypot(...r)
      if (direction && err < best) {
        best = err
        previous = q.slice()
      }
      if (Math.hypot(...r.slice(0, 2)) < 8e-13 && Math.hypot(...r) < 1e-6 && i >= 3) {
        converged = true
        break
      }
      const gradient = []
      for (let j = 0; j < q.length; j++) {
        if (j >= 4 && j < 8 && p.src.name === 'zaku') continue
        const x = q[j]
        q[j] = x + 1e-5
        const d = measure().map((a, k) => (a - r[k]) / 1e-5)
        q[j] = x
        gradient.push({
          x,
          v: q,
          j,
          d,
          low: Math.max(lo[j], initial[j] - 0.98),
          high: Math.min(hi[j], initial[j] + 0.98),
        })
      }
      propose(gradient, r, [5, 5, 1, 1, 1], i < 3 ? 0.003 : i < 5 ? 0.0003 : 1e-7, 0.18)
    }
    if (!converged || this.trapped(q)) return null
    direction = true
    const error = Math.hypot(...measure())
    return error < 0.32 ? { q, error } : null
  }
  *choose(p) {
    const c = this.scratch,
      e = this.e,
      H = p.H.length(),
      choices = []
    this.ranking = []
    this.decision = null
    for (const [id, q] of [...this.bank, p.q].entries()) {
      if (id % 10 === 9) yield
      c.pose(q)
      e.position(
        c,
        this.flows.map(() => [0, 0]),
        1,
      )
      const m = couple(c, e, this.flows)
      if (!m) continue
      if (this.trapped(q)) continue
      const distance = gap(p.q, q)
      const R = deployment(p, c, q, 0.94 * Math.sqrt(distance))
      m.applyQuaternion(R)
      const cosine = Math.min(1, -m.dot(p.H) / (H * m.length()))
      if (cosine < 0.09) continue
      choices.push({ q, id, cosine, magnitude: m.length(), flow: e.total, distance })
    }
    const rank = (r) =>
      3 * Math.sqrt(1 - r.cosine * r.cosine) + 0.33 * r.distance + (0.1 * H) / r.magnitude
    choices.sort((x, y) => rank(x) - rank(y))
    for (const [i, pick] of choices.slice(0, 16).entries()) {
      // One occluded path must not veto every other braking posture.
      if (i >= 5 && this.goal && this.goal.cost.duration_s < 3) break
      let tuned = yield* this.trim(p, pick.q)
      if (tuned && !(yield* this.sweep.clearPath(c, p.q, [tuned.q], 5))) tuned = null
      yield
      const q = tuned?.q ?? pick.q
      c.pose(q)
      e.position(
        c,
        this.flows.map(() => [0, 0]),
        1,
      )
      const m = couple(c, e, this.flows)
      if (!m || !(yield* this.sweep.clearPath(c, p.q, [q], 5))) continue
      const limits = pathLimits(p.calibration, c, p.q, q)
      const path = limits?.timed(1, dt) || { time: 0, positive_J: 0 }
      const nominal = H / m.length()
      const duration = p.manifold.activeBurst?.duration(nominal, path.time) ?? nominal
      const predicted = deployment(p, c, q, path.time)
      const cosine = Math.max(0, -m.clone().normalize().applyQuaternion(predicted).dot(p.H) / H)
      const left = tuned ? tuned.error : Math.sqrt(Math.max(0, 1 - cosine * cosine)) + 0.035
      // Remaining momentum costs another deployment and burn. Charge
      // the residual fraction over the same 18 s turn observation window.
      const extra = left * (1.6 + H / pick.magnitude + finiteHorizon)
      const cost = loss(
        p.calibration,
        c.mass,
        {
          angle: ((path.time + duration * 0.5) * p.w.length()) / rad,
          impulse: pick.flow * nominal,
          positive: path.positive_J,
          seconds: path.time + duration + extra,
        },
        p.boost,
      )
      const score = cost.score
      this.ranking.push({ task: 'despin', sample: 'sole.' + pick.id, refit: !!tuned, ...cost })
      if (!this.goal || score < this.goal.score)
        this.goal = { ...pick, q, limits, score, cost, tuned: !!tuned, choice: this.ranking.at(-1) }
      if (tuned && left < 0.04 && duration < 1.15) break
    }
    if (!this.goal) return
    this.limits = this.goal.limits
    this.decision = { ...this.goal.choice, eligible: this.ranking.length, tested: choices.length }
  }
  // Deployment changes inertia. Use bounded work per physics tick
  // to re-aim the same couple before the first real valve command.
  *refine(p) {
    const change = yield* this.trim(p, p.q)
    if (!change || change.error >= 0.125 || gap(p.q, change.q) <= 0.0001) return
    const q = change.q
    if (!(yield* this.sweep.clearPath(this.scratch, p.q, [q], 5))) return
    this.scratch.pose(q)
    this.e.position(
      this.scratch,
      this.flows.map(() => [0, 0]),
      1,
    )
    if (!couple(this.scratch, this.e, this.flows)) return
    this.limits = pathLimits(p.calibration, this.scratch, p.q, q)
    this.goal.q = q
    this.goal.ready = false
  }
  next(p) {
    this.fire = false
    if (!p.despin || p.noPropellant) return null
    if (
      this.goal &&
      !this.search &&
      !this.goal.ready &&
      this.attempts < 5 &&
      gap(p.q, this.goal.q) < 1e-9 &&
      norm(p.dq) < 1e-7
    ) {
      this.goal.ready = true
      this.attempts++
      this.search = this.refine(p)
    }
    if (!this.goal || this.search) {
      if (norm(p.dq) > 1e-6) return p.q.slice()
      if (this.cycle >= 10 && !this.search) {
        this.phase = 'unavailable'
        return p.q.slice()
      }
      if (!this.search) {
        this.cycle++
        this.search = this.choose(p)
      }
      // Work in reproducible, small steps. Continue free integration
      // while searching, and discard this plan if the command changes.
      this.phase = 'planning'
      for (let i = 0; i < 4; i++) {
        if (this.search.next().done) {
          this.search = null
          break
        }
      }
      if (this.search) return p.q.slice()
      if (!this.goal) {
        this.cycle = 10
        this.phase = 'unavailable'
        return p.q.slice()
      }
    }
    this.phase = 'deploy'
    this.fire = gap(p.q, this.goal.q) < 1e-9 && norm(p.dq) < 1e-7
    return this.goal.q
  }
  allocate(p, h) {
    const e = p.manifold
    e.close()
    if (!this.fire) return
    const torque = couple(p.model, e, this.flows)
    if (torque) {
      torque.applyQuaternion(p.R)
      const duration = -p.H.dot(torque) / torque.lengthSq()
      if (duration > 1e-7 && p.H.dot(torque) < -0.025 * p.H.length() * torque.length()) {
        this.phase = 'brakingSpin'
        e.throttle(Math.min(e.ceiling, duration / h))
        return
      }
    }
    this.fire = false
    this.attempts = 0
    this.phase = 'braking'
    this.goal = null
    e.close()
  }
}
