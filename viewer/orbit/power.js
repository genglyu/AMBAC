// Inverse dynamics of a free base, evaluated in the current body axes.
// All accelerations are inertial. First solve with the root fixed in
// acceleration, then solve six momentum equations about the total COM.
import { Quaternion, Vector3 } from 'three'
import { cubeRoot } from './numbers.js'
import { logarithm } from './rotation.js'

const V = () => new Vector3()
const limb = () => ({
  w: V(),
  alpha: V(),
  a: V(),
  r: V(),
  force: V(),
  moment: V(),
  center: V(),
  up: 0,
})

// The transfer trajectory prescribes both wrist orientation and arm
// coordinates. Its moving weapon is supported at the forearm, even
// while it has a prescribed pose relative to the torso.
function movingLoad(c, load, q, dq, h) {
  const state = c.progress(load.name, 0)
  // Take displacements relative to the actual docking point. A residual
  // registration error at the latch is a position offset, not h^-2 force.
  const now = c.path().arm
  const sample = (dt) => {
    const future = c.path(dt).arm
    return load.path(
      c.base,
      q.map((x, i) => (i >= 4 && i < 8 ? x + (future[i - 4] - now[i - 4]) : x + dt * dq[i])),
      state.position + dt * state.speed,
    )
  }
  const l = sample(-h),
    r = sample(h)
  const p = c.parts[load.index].p
  const accel = l.p
    .sub(p)
    .add(r.p.sub(p))
    .divideScalar(h * h)
  const left = logarithm(l.R, load.R).applyQuaternion(l.R)
  const right = logarithm(load.R, r.R).applyQuaternion(load.R)
  return { accel, alpha: right.sub(left).divideScalar(h * h), load }
}

export class Inverse {
  constructor(c) {
    this.links = c.parts.map(limb)
    this.joints = new Float64Array(c.base.q0.length)
    this.tmp = Array.from({ length: 8 }, V)
    this.back = new Quaternion()
    this.linear = V()
    this.angular = V()
  }
  refresh(c, q, dq) {
    this.transfer = null
    if (c.transferring)
      for (const x of c.items.values())
        if (!x.stowed && !x.held) this.transfer = movingLoad(c, x, q, dq, 1e-4)
  }
  solve(c, w, dq, ddq, ports, throttle = 1) {
    const { links, joints, tmp, transfer } = this
    const { parts, com } = c
    const [f, m, x, y, z, u, delta, v] = tmp
    f.setScalar(0)
    m.setScalar(0)
    for (let i = 0; i < parts.length; i++) {
      const b = parts[i],
        t = links[i]
      t.up = b.up
      if (!i) {
        t.w.copy(w)
        t.a.setScalar(0)
        t.alpha.setScalar(0)
      } else if (transfer && i === transfer.load.index) {
        const { load, accel, alpha } = transfer
        t.up = load.hand
        t.w.copy(w).add(load.spin)
        t.alpha.crossVectors(w, load.spin).add(alpha)
        t.a
          .crossVectors(w, x.crossVectors(w, b.p))
          .add(accel)
          .addScaledVector(x.crossVectors(w, load.velocity), 2)
      } else {
        const p = links[b.up]
        delta.subVectors(b.p, parts[b.up].p)
        t.a
          .copy(p.a)
          .add(x.crossVectors(p.alpha, delta))
          .add(y.crossVectors(p.w, x.crossVectors(p.w, delta)))
        t.w.copy(p.w)
        t.alpha.copy(p.alpha)
        if (i <= dq.length) {
          const axis = b.unit
          t.w.addScaledVector(axis, dq[i - 1])
          t.alpha
            .addScaledVector(axis, ddq[i - 1])
            .addScaledVector(x.crossVectors(p.w, axis), dq[i - 1])
        }
      }
      t.r.copy(b.offset).applyQuaternion(b.R)
      t.center.copy(t.r).add(b.p)
      t.force
        .copy(t.a)
        .add(x.crossVectors(t.alpha, t.r))
        .add(y.crossVectors(t.w, x.crossVectors(t.w, t.r)))
        .multiplyScalar(b.m)
      const inv = b.R
      // b.J is about the link COM and expressed in its local axes.
      u.copy(t.alpha)
      v.copy(t.w)
      const back = this.back.copy(inv).conjugate()
      u.applyQuaternion(back).applyMatrix3(b.J).applyQuaternion(inv)
      v.applyQuaternion(back).applyMatrix3(b.J).applyQuaternion(inv)
      t.moment.crossVectors(t.w, v).add(u)
      f.add(t.force)
      m.add(t.moment).add(x.crossVectors(y.subVectors(t.center, com), t.force))
    }
    for (const b of ports) {
      if (!b.force) continue
      x.copy(b.f).multiplyScalar(-b.force * throttle)
      const t = links[b.link]
      t.force.add(x)
      t.moment.add(y.crossVectors(z.subVectors(b.at, t.center), x))
      f.add(x)
      m.add(y.crossVectors(z.subVectors(b.at, com), x))
    }
    const a = this.linear.copy(f).divideScalar(-parts[0].total)
    const alpha = this.angular.copy(m).negate().applyMatrix3(c.inverse)
    for (let i = parts.length - 1; i > 0; i--) {
      const b = parts[i],
        t = links[i]
      t.force.addScaledVector(x.crossVectors(alpha, y.subVectors(t.center, com)).add(a), b.m)
      t.moment.add(
        x
          .copy(alpha)
          .applyQuaternion(this.back.copy(b.R).conjugate())
          .applyMatrix3(b.J)
          .applyQuaternion(b.R),
      )
      if (i <= joints.length)
        joints[i - 1] = t.moment.dot(b.unit) + x.crossVectors(t.r, t.force).dot(b.unit)
      const p = links[t.up]
      p.force.add(t.force)
      p.moment.add(t.moment).add(x.crossVectors(y.subVectors(t.center, p.center), t.force))
    }
    return joints
  }
}

// Diagonal of the joint mass matrix with root translation and rotation
// eliminated. K is taken about the body origin, H about the assembly COM.
export function reflected(c, j, t = V(), s = V()) {
  const b = c.parts[j + 1],
    e = b.unit,
    p = b.p
  if (!b.total) return 0
  const d = e.dot(p)
  const fixed =
    t.copy(e).applyMatrix3(b.K).dot(e) +
    b.total * (p.lengthSq() - d * d) -
    2 * (p.dot(b.S) - d * e.dot(b.S))
  const linear = t.copy(b.S).addScaledVector(p, -b.total)
  return fixed - s.crossVectors(e, linear).lengthSq() / c.parts[0].total + b.H.dot(b.response)
}

export function envelope(model, I, stroke) {
  const half = stroke / 2,
    ramp = Math.min(model.ramp_rad, half)
  const ratio = model.joint_W / I
  const base = cubeRoot(2 * ramp * ratio)
  return {
    rate: cubeRoot((3 * half - ramp) * ratio),
    acc: ratio / base,
    torque: model.joint_W / base,
  }
}

// For a straight segment q = q0 + d s, H = 0, the drive effort is
// M(q) d s'' + k(q,d) s'^2. Even braking the whole path can drive an
// individual joint. Reserve power for that load before starting to swing.
export function pathLimits(src, c, start, goal) {
  const distance = Math.max(...goal.map((x, j) => Math.abs(x - start[j])))
  if (distance < 1e-7) return null
  const power = new Power(src, c)
  const d = goal.map((x, j) => (x - start[j]) / distance)
  const zeros = d.map(() => 0)
  const zero = V()
  let speed = Infinity,
    acc = Infinity
  const slices = []
  for (let i = 0; i <= 12; i++) {
    const u = i / 12
    const q = start.map((x, j) => x + u * distance * d[j])
    c.pose(q)
    power.setLimits(src, c)
    for (let j = 0; j < q.length; j++)
      if (Math.abs(d[j]) > 1e-9) {
        speed = Math.min(speed, power.maxRate[j] / Math.abs(d[j]))
        acc = Math.min(acc, power.maxAccel[j] / Math.abs(d[j]))
      }
    const inertia = power.inverse.solve(c, zero, zeros, d, []).slice()
    const spin = c.spinFromMomentum(V(), d)
    const bias = power.inverse.solve(c, spin, d, zeros, []).slice()
    slices.push({ u, inertia, bias, spin: spin.length() })
  }
  if (!(acc > 0 && speed > 0)) return null
  const brake = 0.62 * acc
  let max = 0.87 * speed
  for (const { u, inertia, bias } of slices) {
    const distanceLeft = distance * (1 - u + 1 / 12)
    const check = (v) => {
      let total = 0
      for (let j = 0; j < d.length; j++) {
        const w =
          Math.max(0, d[j] * bias[j]) * v * v * v + Math.max(0, -d[j] * inertia[j]) * brake * v
        if (w > power.spec.joint_W * 0.88) return false
        total += w
      }
      return total <= power.spec.combined_W * 0.88
    }
    const top = Math.min(max, Math.sqrt(2 * brake * distanceLeft))
    if (check(top)) continue
    let lo = 0,
      hi = top
    for (let n = 0; n < 12; n++) {
      const mid = (lo + hi) / 2
      if (check(mid)) lo = mid
      else hi = mid
    }
    max = lo
  }
  return {
    speed: max,
    acc,
    estimate: () => effortEstimate(distance, d, slices, acc, max, power.spec),
    timed: (pace, h) =>
      timeStroke(distance, d, slices, acc * pace * pace, max * pace, power.spec, h),
  }
}

// A near tie between a single joint swing and a multi-phase thrust
// programme can be decided by a few servo ticks. Step the scalar path
// parameter at the flight rate, interpolating the two inverse-dynamics
// terms already measured along the line. No actual pilot state is used.
function timeStroke(distance, d, slices, acc, top, spec, h) {
  const n = slices.length - 1,
    mass = new Float64Array(d.length),
    bias = mass.slice()
  let x = 0,
    speed = 0,
    positive_J = 0,
    steps = 0,
    lastOutside = 0
  const b = 0.62 * acc * h
  while (x < distance - 1e-10 && steps < 18 / h) {
    const u = (x * n) / distance,
      i = Math.min(n - 1, Math.floor(u)),
      r = u - i
    const left = slices[i],
      right = slices[i + 1]
    for (let j = 0; j < d.length; j++) {
      mass[j] = (d[j] * (left.inertia[j] * (1 - r) + right.inertia[j] * r)) / h
      bias[j] = d[j] * (left.bias[j] * (1 - r) + right.bias[j] * r) * speed * speed
    }
    const budget = Math.max(0, (distance - x) / h - speed / 2)
    const k = Math.floor((Math.sqrt(1 + (8 * budget) / b) - 1) / 2)
    const stop = budget / (k + 1) + 0.5 * k * b
    let next = Math.min(stop, top, speed + 0.94 * acc * h)
    const ok = (v) => {
      let sum = 0
      for (let j = 0; j < d.length; j++) {
        const power = Math.max(0, bias[j] + mass[j] * (v - speed)) * Math.max(speed, v)
        if (power > spec.joint_W) return false
        sum += power
      }
      return sum <= spec.combined_W
    }
    if (!ok(next)) {
      let low = Math.min(next, speed),
        high = next
      if (!ok(low)) low = Math.min(low, Math.max(0, speed - acc * h))
      for (let t = 0; t < 15; t++) {
        const mid = (low + high) / 2
        if (ok(mid)) low = mid
        else high = mid
      }
      next = low
    }
    const ds = 0.5 * h * (speed + next)
    for (let j = 0; j < d.length; j++)
      positive_J += Math.max(0, bias[j] + mass[j] * (next - speed)) * ds
    speed = next
    x += ds
    steps++
    // Match the acceptance band on the terminal part of the stroke.
    // The residual angle is bounded using the remaining path length.
    const spin = left.spin * (1 - r) + right.spin * r
    const band = Math.PI / 360
    if (u < n - 1 || spin * speed > band || Math.max(left.spin, right.spin) * (distance - x) > band)
      lastOutside = steps
  }
  return { time: steps * h, settle: Math.min(steps, lastOutside + 1) * h, positive_J }
}

// Twelve intervals along a straight coordinated path. The drive effort
// is affine in scalar acceleration at a given speed. Integrate positive
// work over joint distance. This forecast only ranks new paths. We meter
// the actual movement separately in Power.record at the physics rate.
function effortEstimate(distance, d, slices, acc, top, spec) {
  const n = slices.length - 1,
    ds = distance / n
  let sq = 0,
    time = 0,
    positive_J = 0
  for (let i = 0; i < n; i++) {
    const { inertia, bias } = slices[i]
    const allowed = (a) => {
      let sum = 0
      const v = Math.sqrt(Math.max(0, sq + 2 * a * ds))
      for (let j = 0; j < d.length; j++) {
        const load = Math.max(0, d[j] * (inertia[j] * a + bias[j] * sq)) * v
        if (load > spec.joint_W) return false
        sum += load
      }
      return sum <= spec.combined_W
    }
    let a = 0.94 * acc
    if (!allowed(a)) {
      let lo = 0,
        hi = a
      for (let k = 0; k < 10; k++) {
        const mid = 0.5 * (hi + lo)
        if (allowed(mid)) lo = mid
        else hi = mid
      }
      a = lo
    }
    const next = Math.min(top * top, sq + 2 * a * ds, 1.24 * acc * ds * (n - i - 1))
    time += (2 * ds) / Math.max(1e-8, Math.sqrt(next) + Math.sqrt(sq))
    const alpha = (next - sq) / 2 / ds
    for (let j = 0; j < d.length; j++) {
      const tau = inertia[j] * alpha + bias[j] * (sq + next) * 0.5
      positive_J += Math.max(0, tau * d[j]) * ds
    }
    sq = next
  }
  return { time, positive_J }
}

export function pathEstimate(src, c, start, path, pace = 1) {
  let time = 0,
    positive_J = 0
  for (const q of path) {
    const segment = pathLimits(src, c, start, q)?.estimate()
    if (segment) {
      time += segment.time / pace
      positive_J += segment.positive_J * pace * pace
    }
    start = q
  }
  return { time, positive_J }
}

export class Power {
  constructor(src, c) {
    this.spec = src.motors
    const zeros = () => new Float64Array(src.q0.length)
    this.inverse = new Inverse(c)
    this.inertia = zeros()
    this.maxRate = zeros()
    this.maxAccel = zeros()
    this.launch = zeros()
    this.torque = zeros()
    this.watts = zeros()
    this.delta = zeros()
    this.baseline = zeros()
    this.baseTorque = zeros()
    this.targetTorque = zeros()
    this.jetTorque = zeros()
    this.offTorque = zeros()
    this.total = this.high = this.peak = this.jointPeak = this.positiveJ = 0
    this.limited = this.throttled = this.violations = 0
    this.reserveFaults = 0
    this.scale = 1
    this.speedPeak = 0
    this.torquePeak = 0
    this.setLimits(src, c)
  }
  setLimits(src, c) {
    const [x, y] = this.inverse.tmp
    for (let j = 0; j < src.q0.length; j++) {
      const I = reflected(c, j, x, y)
      this.inertia[j] = I
      if (!src.maxRate[j] || !(I > 1e-6)) {
        this.maxRate[j] = this.maxAccel[j] = this.launch[j] = 0
        continue
      }
      const e = envelope(this.spec, I, src.bounds[1][j] - src.bounds[0][j])
      this.maxRate[j] = e.rate
      this.maxAccel[j] = e.acc
      this.launch[j] = e.torque
    }
  }
  // The endpoint is included to guard a launch from zero speed. Negative
  // work does not buy another motor a larger share of the generator.
  evaluate(dq, rates, torque, write = false) {
    let total = 0,
      high = 0
    for (let j = 0; j < dq.length; j++) {
      const t = torque[j]
      const w = Math.max(0, t * dq[j], t * rates[j])
      total += w
      high = Math.max(high, w)
      if (write) {
        this.torque[j] = t
        this.watts[j] = w
      }
    }
    if (write) {
      this.total = total
      this.high = high
    }
    return Math.max(total / this.spec.combined_W, high / this.spec.joint_W)
  }
  // At a fixed configuration the drive efforts are affine in the commanded
  // accelerations and external thrust. Search a line to an admissible
  // braking command, keeping required docking and joint stops in the loop.
  limit(p, rates, h, lo, hi) {
    const { chain: c, q, dq, manifold: e } = p
    const { inverse, baseline, delta, baseTorque, targetTorque } = this
    inverse.refresh(c, q, dq)
    const effort = (v, scale) => {
      for (let j = 0; j < v.length; j++) delta[j] = (v[j] - dq[j]) / h
      return inverse.solve(c, p.w, dq, delta, e.ports, scale)
    }
    // At high limb speeds gyroscopic coupling alone can exceed the
    // supply with zero commanded acceleration. Leave time to brake
    // before that happens. Synchronous segments already reserve for
    // this load along the whole path in pathLimits().
    if (!p.coordinated && !c.transferring) {
      let busy = 0
      for (let j = 0; j < rates.length; j++) {
        const u = this.maxRate[j] ? Math.abs(dq[j]) / this.maxRate[j] : 0
        busy += u * u * u
      }
      if (busy > 0.24) {
        const bias = inverse.solve(c, p.w, dq, delta.fill(0), [])
        const cost = this.evaluate(dq, dq, bias)
        if (cost > 0.55) {
          const factor = cubeRoot(0.55 / cost)
          for (let j = 0; j < rates.length; j++)
            rates[j] = Math.min(hi[j], Math.max(lo[j], rates[j] * factor))
        }
      }
    }
    targetTorque.set(effort(rates, 1))
    // The drift limiter or a moving obstruction can still close a valve
    // after this solve. At fixed state the jet contribution to actuator
    // torque is independent of joint acceleration. Reserve enough power
    // to carry out the same rates with all valves closed. Positive joint
    // and total power are convex in throttle between these endpoints.
    const jets = e.ports.some((b) => b.force)
    const { jetTorque, offTorque } = this
    if (jets) {
      const off = effort(rates, 0)
      for (let j = 0; j < rates.length; j++) jetTorque[j] = targetTorque[j] - off[j]
    }
    const demand = (v, t, scale) => {
      const on = this.evaluate(dq, v, t)
      if (!jets || !scale) return on
      for (let j = 0; j < t.length; j++) offTorque[j] = t[j] - scale * jetTorque[j]
      return Math.max(on, this.evaluate(dq, v, offTorque))
    }
    this.scale = 1
    if (demand(rates, targetTorque, 1) <= 1) {
      this.evaluate(dq, rates, targetTorque, true)
      return
    }
    this.limited++
    let best = Infinity,
      throttle = 1
    const base = new Float64Array(q.length)
    // Preserve the exact wrist trajectory. A stowing hand cannot be
    // stopped midway and then reattached to a moving weapon.
    for (const scale of [1, 0.5, 0]) {
      for (const brake of [0, 2, 6, 14, 30, 60]) {
        for (let j = 0; j < q.length; j++) {
          const v = dq[j] * (1 - h * brake)
          base[j] =
            c.transferring && j >= 4 && j < 8 ? rates[j] : Math.min(hi[j], Math.max(lo[j], v))
        }
        const t = effort(base, scale)
        const cost = demand(base, t, scale)
        if (cost < best) {
          best = cost
          baseline.set(base)
          baseTorque.set(t)
          throttle = scale
        }
        if (cost <= 0.96) break
      }
      if (best <= 1) break
    }
    if (best > 1) {
      // Changing all joint rates by one factor can overload the joint
      // nearest a stop. At fixed pose the inverse map is affine, so try
      // differential braking within each joint's admissible interval.
      // The prescribed docking arm stays exactly on its trajectory.
      const trial = Float64Array.from(baseline)
      for (let sweep = 0; sweep < 4 && best > 1; sweep++) {
        let improved = false
        for (let n = 0; n < q.length && best > 1; n++) {
          const j = sweep % 2 ? q.length - 1 - n : n
          if ((c.transferring && j >= 4 && j < 8) || hi[j] - lo[j] < 1e-11) continue
          for (const v of [lo[j], hi[j], (lo[j] + hi[j]) * 0.5]) {
            trial[j] = v
            const t = effort(trial, throttle)
            const cost = demand(trial, t, throttle)
            if (cost + 1e-10 < best) {
              best = cost
              improved = true
              baseline[j] = v
              baseTorque.set(t)
              if (cost <= 0.98) break
            }
          }
          trial[j] = baseline[j]
        }
        if (!improved) break
      }
    }
    const interp = (a, write) => {
      let total = 0,
        high = 0,
        unloaded = 0
      const scale = throttle + a * (1 - throttle)
      for (let j = 0; j < q.length; j++) {
        const t = baseTorque[j] + a * (targetTorque[j] - baseTorque[j])
        const v = baseline[j] + a * (rates[j] - baseline[j])
        const w = Math.max(0, t * dq[j], t * v)
        if (jets && !write) {
          const off = t - scale * jetTorque[j]
          const load = Math.max(0, off * dq[j], off * v)
          if (load > this.spec.joint_W) return false
          unloaded += load
        }
        total += w
        high = Math.max(high, w)
        if (write) {
          rates[j] = v
          this.torque[j] = t
          this.watts[j] = w
        }
      }
      if (write) {
        this.total = total
        this.high = high
      }
      return (
        total <= this.spec.combined_W &&
        unloaded <= this.spec.combined_W &&
        high <= this.spec.joint_W
      )
    }
    let a = 0,
      b = 1
    for (let i = 0; i < 15; i++) {
      const mid = (a + b) / 2
      if (interp(mid, false)) a = mid
      else b = mid
    }
    interp(a, true)
    if (jets && best > 1 && !a) this.reserveFaults++
    this.scale = throttle + a * (1 - throttle)
    if (this.scale < 1) {
      for (const jet of e.ports) jet.force *= this.scale
      this.throttled++
    }
  }
  // Re-evaluate late valve vetoes and optional burns once the joint
  // accelerations are fixed. Use the same beginning-of-step inverse
  // dynamics as limit(). At fixed acceleration the load is affine in
  // throttle. No power is borrowed from braking or another time step.
  retest(p, rates, h) {
    const { chain: c, w, dq, manifold: e } = p
    const { inverse, delta } = this
    for (let j = 0; j < rates.length; j++) delta[j] = (rates[j] - dq[j]) / h
    const check = (s, write = false) =>
      this.evaluate(dq, rates, inverse.solve(c, w, dq, delta, e.ports, s), write)
    if (check(1, true) <= 1) return 1
    let lo = 0,
      hi = 1
    for (let k = 0; k < 16; k++) {
      const mid = (lo + hi) / 2
      if (check(mid) <= 1) lo = mid
      else hi = mid
    }
    check(lo, true)
    this.throttled++
    for (const b of e.ports) b.force *= lo
    return lo
  }
  record(before, rates, h) {
    if (this.high > this.spec.joint_W + 1e-5 || this.total > this.spec.combined_W + 1e-5)
      this.violations++
    this.peak = Math.max(this.total, this.peak)
    this.jointPeak = Math.max(this.high, this.jointPeak)
    for (let j = 0; j < rates.length; j++) {
      const torque = this.torque[j]
      this.speedPeak = Math.max(this.speedPeak, Math.abs(rates[j]))
      this.torquePeak = Math.max(this.torquePeak, Math.abs(torque))
      this.positiveJ += Math.max(0, torque * (0.5 * (rates[j] + before[j]))) * h
    }
  }
}
