// Piecewise-constant acceleration with continuous joint velocity. Use
// u=t/T, momenta multiplied by T and forces by T^2. Retiming keeps the
// path in configuration space and the integrated position unchanged.
import { Vector3 } from 'three'
import { Attitude, increment, logarithm } from './rotation.js'
import { Engines } from './engines.js'
import { Equipped } from './equipment.js'
import { Power } from './power.js'
import { dt, rad } from './mechanics.js'
import { guard, project } from './range_guards.js'
import { propose } from './translation.js'
import { cubeRoot } from './numbers.js'
import { EquipmentSweep } from './interference.js'
import { finiteHorizon } from './deviation.js'

function run(batches) {
  let r = batches.next()
  while (!r.done) r = batches.next()
  return r.value
}
const V = (...a) => new Vector3(...a)
const Q = () => new Attitude()
const max = (a) => Math.max(...a.map(Math.abs))
const zero = (a) => a.map(() => 0)
const sub = (a, b) => a.map((x, i) => x - b[i])
const clamp = (x, lo, hi) => Math.min(hi, Math.max(lo, x))
const add = (a, b, k) => a.map((x, i) => x + b[i] * k)

export function timing(points) {
  const v = points.slice(1).map((a, i) => sub(a, points[i]))
  const z = zero(points[0])
  return [z, ...v, z]
}

export class Predictor {
  constructor(src) {
    this.c = new Equipped(src)
    this.home = this.c.pose(src.q0).base.q0.slice()
    this.c.command(this.home)
    this.c.pose(this.home)
    this.e = new Engines(src)
    this.sweep = new EquipmentSweep(this.e.clearance)
    this.src = src
    this.power = new Power(src, this.c)
    const [lo, hi] = src.bounds.map((a) => a.slice())
    this.c.constraints = guard(this.c, lo, hi)
    if (src.name === 'zaku') for (let j = 4; j < 8; j++) lo[j] = hi[j] = this.home[j]
    this.lo = lo
    this.hi = hi
  }
  from(data) {
    const points = [this.home.slice()]
    for (const v of data.rates) {
      const q = add(points.at(-1), v, 1)
      points.push(project(this.c, q, this.lo, this.hi))
    }
    const forces = data.force.map((f) => f.map((x) => (x > 1e-5 ? x : 0)))
    const servo = data.servo?.some((t) => t[0] || t[1]) ? data.servo : null
    return data.transient ? { points, forces, servo, transient: true } : { points, forces, servo }
  }
  // Compute the angular impulse about the moving COM, not the hull.
  // Only the full pass also meters path, load, clearance and power.
  trace(...args) {
    return run(this.integrate(...args))
  }
  *integrate(flow, steps, target, full = false, record = null, start = null) {
    const { points, forces } = flow
    const { c, e, power, src } = this
    const n = points.length,
      h = 1 / (n * steps),
      rates = timing(points)
    if (flow.servo) {
      e.position(c, flow.servo, 10)
      e.position(c, flow.servo, 10)
    } else for (const b of e.ports) if (b.servo.lengthSq() > 0) b.slew({ x: 0, y: 0 }, 10)
    const q = (start?.q ?? points[0]).slice(),
      R = start ? start.R.clone() : Q(),
      H = start ? start.H.clone() : V(),
      X = V(),
      D = start ? start.D.clone() : V(),
      w = start ? start.w.clone() : V()
    const A = V(),
      M = V(),
      F = V(),
      pose = q.slice(),
      speed = q.slice(),
      dq = q.slice()
    const axis = logarithm(Q(), target),
      length = axis.lengthSq()
    const denied = new Set()
    let interference = null
    let work = 0,
      seconds = 0,
      powerScale = 0,
      impulse = 0,
      excess = 0,
      peakX = 0,
      peakV = 0
    const checkpoints = []
    for (let i = start?.i ?? 0; i < n; i++) {
      if (record)
        record.push({ i, q: q.slice(), R: R.clone(), H: H.clone(), D: D.clone(), w: w.clone() })
      const u = forces[i],
        a = rates[i].map((x, j) => (rates[i + 1][j] - x) * n * n)
      const burn = u.some((x) => x > 0)
      if (full && burn) {
        let hull = 0,
          aux = 0
        for (let k = 0; k < u.length; k++) {
          const port = e.ports[k],
            load = c.mass * u[k]
          powerScale = Math.max(powerScale, load / port.cap)
          if (load > 0 && port.speed && flow.servo) {
            if (!i) return { denied: new Set([k]) }
            seconds = Math.max(seconds, (port.servo.length() * n) / (i * port.speed * rad))
          }
          if (!port.feed.startsWith('hand_')) hull += load
          if (port.aux) aux += load
          impulse += load / n
        }
        powerScale = Math.max(powerScale, hull / (src.supply || 1), aux / (src.manifold || 1))
      }
      for (let k = 0; k < steps; k++) {
        const batch = full ? 28 : 122
        if ((i * steps + k) % batch === batch - 1) yield
        for (let j = 0; j < q.length; j++) {
          dq[j] = n * rates[i][j] + h * k * a[j]
          speed[j] = dq[j] + 0.5 * h * a[j]
          pose[j] = q[j] + 0.5 * h * dq[j] + 0.125 * h * h * a[j]
        }
        if (full) {
          // The previous substep already updated c at this exact q.
          // Equipment stays latched throughout a predictor trajectory.
          if (i === 0 && k === 0) c.pose(q, dq)
          e.geometry(c)
          power.setLimits(src, c)
          for (const [l, b] of e.ports.entries()) {
            b.force = c.mass * u[l]
            if (b.force && (b.blocked || e.clearance.blocker(b, c))) denied.add(i * u.length + l)
          }
          const tau = power.inverse.solve(c, w, dq, a, e.ports)
          let total = 0,
            high = 0
          for (let j = 0; j < q.length; j++) {
            const rate = Math.max(Math.abs(dq[j]), Math.abs(dq[j] + h * a[j]))
            seconds = Math.max(seconds, rate / power.maxRate[j])
            powerScale = Math.max(powerScale, Math.abs(a[j]) / power.maxAccel[j])
            const load = Math.max(0, tau[j] * dq[j], tau[j] * (dq[j] + h * a[j]))
            total += load
            high = Math.max(high, load)
            work += Math.max(0, tau[j] * speed[j]) * h
          }
          seconds = Math.max(
            seconds,
            cubeRoot(Math.max(total / src.motors.combined_W, high / src.motors.joint_W)),
          )
          if (burn) {
            // Keep power in reserve if an aperture is closed after the
            // solve. Only the commanded torque contributes to work above.
            const off = power.inverse.solve(c, w, dq, a, [])
            const end = dq.map((x, j) => x + h * a[j])
            seconds = Math.max(seconds, cubeRoot(power.evaluate(dq, end, off)))
          }
        }
        c.pose(pose, speed)
        const mid = increment(R.clone(), w, h / 2)
        if (burn) {
          F.setScalar(0)
          M.setScalar(0)
          for (let l = 0; l < u.length; l++)
            if (u[l] > 0) {
              const b = e.ports[l]
              b.geometry(c)
              M.addScaledVector(b.arm, c.mass * u[l])
              F.addScaledVector(b.f, u[l])
              if (full && e.clearance.blocker(b, c)) denied.add(i * u.length + l)
            }
          M.applyQuaternion(mid).multiplyScalar(h)
          H.addScaledVector(M, 0.5)
          F.applyQuaternion(mid)
          if (full) X.addScaledVector(F, 0.5 * h * h)
          if (!full && flow.trimVelocity) D.addScaledVector(F, h)
        }
        if (full) {
          X.addScaledVector(D, h)
          if (burn) D.addScaledVector(F, h)
          peakX = Math.max(peakX, X.length())
          peakV = Math.max(peakV, D.length())
          checkpoints.push([X.clone(), D.clone(), h * (i * steps + k + 1)])
        }
        A.copy(H).applyQuaternion(mid.invert())
        increment(R, c.spinFromMomentum(A, speed), h)
        if (burn) H.addScaledVector(M, 0.5)
        for (let j = 0; j < q.length; j++) {
          q[j] += speed[j] * h
          dq[j] += h * a[j]
        }
        // During an unpowered preview, with zero total momentum, the
        // next midpoint rate depends only on its own shape. The terminal
        // rate and all full-resolution checks remain independently sampled.
        const last = k === steps - 1
        if (
          full ||
          H.lengthSq() !== 0 ||
          (last && (i === n - 1 || forces[i + 1].some((x) => x > 0)))
        ) {
          c.pose(q, dq)
          w.copy(c.spinFromMomentum(A.copy(H).applyQuaternion(R.clone().invert()), dq))
        }
        if (full) {
          // A corrected rate curve can leave a previously clear path.
          // Test the reconstructed limb frames again at actuator rate.
          interference ||= this.sweep.contact(c)
          if (burn && k === steps - 1) {
            e.geometry(c)
            for (let j = 0; j < u.length; j++)
              if (u[j] > 0 && e.clearance.blocker(e.ports[j], c)) denied.add(i * u.length + j)
          }
          const d = logarithm(Q(), R)
          excess = Math.max(
            excess,
            d.addScaledVector(axis, -clamp(d.dot(axis) / length, 0, 1)).length() / rad,
          )
        }
      }
    }
    const residual = [...logarithm(R, target).toArray(), ...w.toArray()]
    if (flow.trimVelocity) residual.push(...D.toArray())
    if (!full) return residual
    seconds = Math.max(seconds, Math.sqrt(powerScale))
    return {
      residual,
      R,
      w,
      seconds,
      work,
      impulse,
      excess,
      peakX,
      peakV,
      denied,
      checkpoints,
      interference,
    }
  }
  // Six rows constrain finite-step attitude and spin. When adapting a
  // long powered path, include the three components of the additional
  // COM velocity. They guide the fit but never replace the inertial
  // peak displacement and terminal speed checks in required().
  coordinates(flow) {
    const { points, forces } = flow
    const columns = []
    for (let i = flow.fixed || 1; i < points.length; i++) {
      const v = points[i]
      for (let j = 0; j < v.length; j++) {
        if (this.hi[j] - this.lo[j] > 1e-7)
          columns.push({ v, j, low: this.lo[j], high: this.hi[j], scale: 1, begin: i - 1 })
      }
    }
    for (const [i, v] of forces.entries())
      for (let j = 0; j < v.length; j++)
        if (v[j] > 0)
          columns.push({
            v,
            j,
            begin: i,
            low: 0,
            high: v[j] * 1.2,
            scale: Math.min(0.9, Math.max(0.008, v[j] * 0.45)),
          })
    return columns
  }
  *columns(flow, target, slopes) {
    const columns = this.coordinates(flow)
    const reuse = slopes && slopes.length === columns.length
    // A finite difference of knot i first changes the rate on segment
    // i-1. A valve perturbation first changes segment i. Share the exact
    // unperturbed prefix within this Jacobian only, never for acceptance.
    const prefix = []
    const ref = reuse ? null : this.trace(flow, 3, target, false, prefix)
    const eps = 1e-5
    let j1 = 0
    for (const c of columns) {
      if (!reuse && j1 % 10 === 9) yield
      const { v, j, scale } = c
      c.x = v[j] / scale
      c.low /= scale
      c.high /= scale
      if (reuse) c.d = slopes[j1]
      else {
        const value = v[j]
        v[j] = value + eps * scale
        c.d = sub(this.trace(flow, 3, target, false, null, prefix[c.begin]), ref).map(
          (a) => a / eps,
        )
        v[j] = value
      }
      j1++
    }
    return columns
  }
  // Retain the local map from physical parameters to angle and terminal
  // spin, never an answer for a held-out target. Slopes are hints only.
  slopes(flow, target) {
    return run(this.columns(flow, target)).map((c) => c.d.map((x) => Number(x.toPrecision(6))))
  }
  *refine(flow, target, err, slopes) {
    const cols = yield* this.columns(flow, target, slopes)
    const jac = cols.map((c) => ({ ...c, v: [c.x], j: 0 }))
    const w = [1, 1, 1, 6, 6, 6]
    // D is the velocity scaled by total duration. Prefer zero terminal
    // impulse with soft regularisation while closing pose and spin.
    if (flow.trimVelocity) w.push(1e-6, 1e-6, 1e-6)
    propose(jac, err, w, 1e-10, 0.34)
    for (let k = 0; k < cols.length; k++) {
      const c = cols[k]
      c.v[c.j] = jac[k].v[0] * c.scale
    }
    for (const q of flow.points.slice(flow.fixed || 0)) project(this.c, q, this.lo, this.hi)
  }
  // Close most of a nearby change of aim on the cheap grid. Only
  // differences are taken there, retaining the fine-grid residual.
  // If a different jet becomes active the old partials are discarded.
  *adjust(flow, target, err, slopes) {
    if (!slopes || slopes.length !== this.coordinates(flow).length) {
      yield* this.refine(flow, target, err)
      return
    }
    let ref = this.trace(flow, 3, target)
    for (let j = 0; j < 5; j++) {
      if (j === 2) yield
      yield* this.refine(flow, target, err, slopes)
      const next = this.trace(flow, 3, target)
      err = add(err, sub(next, ref), 1)
      if (
        (max(err.slice(0, 3)) < 0.00002 && max(err.slice(3, 6)) < 3e-9) ||
        this.coordinates(flow).length !== slopes.length
      )
        break
      ref = next
    }
  }
  // Open-loop fragments must be able to coast after any tick. A full
  // compensated move has an explicit braking tail. For those, bound
  // peak displacement now and speed plus coast at the actual endpoint.
  // Retiming reduces DV in 1/T but does not shrink the flight path.
  required(trace, position, velocity, compensated = false, horizon = finiteHorizon) {
    const { peakX, peakV, seconds, checkpoints } = trace
    if (peakX > position + 1e-10 || (peakV > 0 && (!position || !velocity))) return Infinity
    let T = seconds * 1.025
    if (!peakV) return T
    T = Math.max(T, (compensated ? checkpoints.at(-1)[1].length() : peakV) / velocity)
    for (const [x, v, t] of compensated ? checkpoints.slice(-1) : checkpoints) {
      if (!v.lengthSq()) continue
      // |x+r v|=maxX, r>=0.
      const dot = x.dot(v)
      const r =
        (Math.sqrt(dot * dot + v.lengthSq() * (position * position - x.lengthSq())) - dot) /
        v.lengthSq()
      T = Math.max(T, horizon / (r + t), 2 / r)
    }
    return T
  }
  fit(...args) {
    return run(this.search(...args))
  }
  *search(
    flow,
    target,
    { position = 0.5, velocity = 0.05, loops = 10, slopes = null, horizon = finiteHorizon } = {},
  ) {
    const n = flow.points.length,
      m = flow.forces[0].length
    let ticks = 6,
      priced = false
    for (let i = 0; i < loops; i++) {
      // First reject mismatched endpoints without the expensive power
      // and plume tests. Only a full pass may certify the new candidate.
      if (slopes && priced && ticks > 8) {
        const probe = yield* this.integrate(flow, ticks, target)
        if (max(probe.slice(0, 3)) >= 0.001 || max(probe.slice(3, 6)) >= 3e-8) {
          yield* this.adjust(flow, target, probe, i < 3 ? slopes : null)
          continue
        }
      }
      const tr = yield* this.integrate(flow, ticks, target, true)
      if (tr.denied.size) {
        for (const id of tr.denied) flow.forces[Math.floor(id / m)][id % m] = 0
        ticks = 6
        priced = false
        slopes = null
        continue
      }
      const err = tr.residual
      const need = this.required(tr, position, velocity, flow.transient, horizon)
      const next = Math.ceil(need / dt / n)
      if (!(next > 0 && next * n * dt < (horizon > finiteHorizon ? 34 : 17))) {
        if (!flow.trimVelocity) return null
        // If coasting would fail, jointly adjust the shape and valve
        // schedule. Never truncate real thrust or clamp the actual COM.
        yield* this.adjust(flow, target, err, i < 3 ? slopes : null)
        if (tr.peakX > 0.96 * position) {
          for (const v of flow.forces) for (let j = 0; j < v.length; j++) v[j] *= 0.86
        }
        continue
      }
      if (priced && ticks >= next && max(err.slice(0, 3)) < 0.001 && max(err.slice(3, 6)) < 3e-8) {
        if (tr.interference) return null
        return { trace: tr, flow, ticks }
      }
      if (max(err.slice(0, 3)) > 0.00045 || max(err.slice(3, 6)) > 1e-8)
        yield* this.adjust(flow, target, err, i < 3 ? slopes : null)
      ticks = Math.max(next, priced ? ticks : 0)
      priced = true
    }
    return null
  }
}
