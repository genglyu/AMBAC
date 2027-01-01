// A valve may change both linear and angular momentum. Forecast the
// *actual* body rotation on the way to each trim, then remeasure the
// installed wrench before committing any flow.
import { Vector3 } from 'three'
import { dt, rad } from './mechanics.js'
import { pathLimits, pathEstimate } from './power.js'
import { criteria, profile, translationCost } from './loss.js'
import { authority } from './wrench.js'
import { anticipate, reserve } from './horizon.js'
import { brakeTrim } from './braking.js'
import { spinTracking } from './deviation.js'
import { redirectPivot } from './pivot.js'
import { facingRoutes, redirect } from './redirect.js'
import { Trim } from './translation.js'
import { nearby, recall } from './actions.js'
import { project } from './range_guards.js'
import { EquipmentSweep } from './interference.js'
import library from './recipes.json' with { type: 'json' }

const V = (...a) => new Vector3(...a)
const norm = (a) => Math.max(...a.map(Math.abs))
const axes = {
  W: V(1, 0, 0),
  S: V(-1, 0, 0),
  A: V(0, 1, 0),
  D: V(0, -1, 0),
  U: V(0, 0, 1),
  N: V(0, 0, -1),
}
const stopped = (p, q) => norm(p.q.map((x, j) => x - q[j])) < 1e-9 && norm(p.dq) < 1e-7
const distance = (a, b) => norm(a.map((x, j) => x - b[j]))
const ratio = (f, n) => f.clone().cross(n).length() / Math.max(1e-12, f.dot(n))
function best(a, f) {
  return a.reduce((x, y) => (!x || f(y) < f(x) ? y : x), null)
}

export class Burn {
  constructor(p, aim, world, boost, tolerance, brake = false) {
    this.brake = brake
    this.entry = world.clone()
    this.aim = aim.clone()
    this.boost = boost
    this.tolerance = tolerance
    this.phase = 'braking'
    this.elapsed = 0
    this.start = p.time
    this.index = 0
    this.sample = ''
    this.fallback = false
    this.limits = null
    this.ready = false
    this.available = false
    this.fired = false
  }
  // An existing inertial velocity is never charged to this input.
  compatible(world, boost, tolerance) {
    const cosine = this.ready ? 0.987 : this.phase === 'planning' ? 0.92 : 0.73
    return this.entry.dot(world) > cosine && this.boost === boost && this.tolerance === tolerance
  }
  // Keep applying the last measured, balanced wrench while refitting a
  // nearby sight direction. An in-flight solve starts from the actual
  // trim, including its servo angles and current joint stops. It cannot
  // open valves or change the kinetic state by itself.
  track(p, control) {
    if (
      !this.ready ||
      !this.fired ||
      this.phase === 'blocked' ||
      this.phase === 'unavailable' ||
      p.freeSpin() > spinTracking ||
      (this.recover && p.H.length() / p.chain.mass >= 1e-7)
    )
      return null
    const alignment = this.entry.dot(p.wanted)
    if (this.successor) {
      const next = this.successor
      next.next(p, dt)
      if (next.phase === 'planning' && alignment > 0.65) return this
      this.successor = null
      if (next.available && next.entry.dot(p.wanted) > 0.75) return next
      return null
    }
    if (alignment < 0.55) return null
    if (!this.tracking) {
      if (alignment >= (control.mouse ? 0.998 : 0.99999)) return this
      const beam = this.normal.clone().applyQuaternion(p.R)
      const goal = control.mouse
        ? beam
            .lerp(p.wanted, Math.min(1, 0.16 / Math.max(1e-6, beam.angleTo(p.wanted))))
            .normalize()
        : p.wanted
      const next = new Burn(p, control.target, goal, this.boost, this.tolerance)
      const path = [p.q.slice()]
      const trial = new Trim(p, next.aim, next.entry)
        .load({
          path,
          force: p.model.mass,
          valves: this.forces.map((x) => x / p.model.mass),
          servo: this.servo,
        })
        .steer()
      const g = { pace: 1, sample: this.sample }
      const search = trial.balance(
        control.mouse ? 9 : 15,
        true,
        control.mouse ? 0 : Math.min(0.45, 0.76 * trial.eval.along),
      )
      this.tracking = { next, trial, search, seed: { path, g, time: dt } }
    }
    const { next, trial, search, seed } = this.tracking
    for (let k = 0; k < 4; k++) {
      if (!search.next().done) continue
      this.tracking = null
      const result = next.fitted(p, seed, trial, trial.local.x < -0.58)
      if (
        result &&
        result.along > 0.025 &&
        result.drift < 0.02 &&
        next.entry.dot(p.wanted) > alignment
      ) {
        next.scratch = trial.chain
        next.adopt(next.rank(p, [result], false))
        next.guided = true
        next.available = true
        next.phase = 'swing'
        next.trackingFrom = this.servo
        next.origin = trial.q
        return next
      }
      this.successor = new Burn(p, control.target, p.wanted, this.boost, this.tolerance)
      this.successor.guided = true
      this.successor.live = control.mouse
      return this
    }
    return this
  }
  // An unchanged, already balanced pose is itself a candidate. Keep no
  // residual throttle in the cache. A new input rechecks the measured
  // wrench, clearances and servo positions before the valves may reopen.
  resume(p, t) {
    const last = p.readyTrim
    if (
      !last ||
      this.brake ||
      last.mass !== p.model.mass ||
      last.hand !== p.chain.hand ||
      last.boost !== this.boost ||
      last.tolerance !== this.tolerance ||
      last.weights !== p.calibration.weights ||
      distance(last.q, p.q) > 1e-7 ||
      last.R.angleTo(p.R) > 1e-5 ||
      last.direction.dot(this.entry) < 1 - 1e-8 ||
      norm(p.dq) > 1e-7 ||
      p.freeSpin() > spinTracking ||
      p.manifold.ports.some((b, i) => b.servo.distanceToSquared(last.servo[i]) > 1e-14)
    )
      return false
    const e = t.valves,
      c = t.chain.pose(p.q)
    const servo = last.servo.map((b) => b.toArray())
    e.position(c, servo, 4)
    e.position(c, servo, 4)
    if (!e.command(c, last.forces)) return false
    e.sum(0)
    const f = e.net.clone().applyQuaternion(p.R)
    const along = f.dot(this.entry) / c.mass
    const drift = ratio(f, this.entry)
    if (along <= 0.002 || e.moment.length() > f.length() * 1e-6 || drift > last.drift + 1e-5)
      return false
    this.terminal = p.R.clone()
    this.normal = e.net.clone().normalize()
    this.forecast = drift
    this.forces = last.forces
    this.servo = servo
    this.sample = last.sample
    this.pace = 1
    this.path = []
    this.available = true
    const angle = this.aim.angleTo(p.R) / rad
    this.rank(
      p,
      [
        {
          g: { sample: this.sample, pace: 1 },
          estimated: true,
          time: dt,
          positive_J: 0,
          along,
          drift,
          moment: 0,
          peak: angle,
          angle,
          total_N: e.total,
        },
      ],
      false,
    )
    this.decision.resumed = true
    this.preparation = last.preparation || null
    last.preparation = null
    return true
  }
  rank(p, choices, fromLibrary) {
    const forward = choices.filter((x) => x.along > 0.002 && x.moment < 1e-5)
    if (!forward.length) return null
    const least = best(forward, (x) => x.drift).drift
    const allowed = forward.filter((x) => x.drift <= this.tolerance)
    this.fallback = this.boost && !allowed.length
    const comparable =
      this.boost && !this.fallback
        ? allowed
        : forward.filter((x) => x.drift <= Math.max(0.015, 1.16 * least))
    for (const x of comparable) {
      if (!fromLibrary && !x.estimated) {
        const path = pathEstimate(
          p.calibration,
          this.scratch,
          p.q,
          x.path,
          this.brake ? 1 : x.g.pace,
        )
        x.time = Math.max(0.01, path.time)
        x.positive_J = path.positive_J
        x.estimated = true
      }
      const value =
        fromLibrary && this.reusable
          ? x.g.measured?.[this.boost && !this.fallback ? this.tolerance : 0]
          : null
      x.cost = translationCost(
        p.calibration,
        p.model.mass,
        x,
        this.boost,
        value,
        x.drift <= this.tolerance ? p.manifold.activeBurst : null,
      )
    }
    const winner = best(comparable, (x) => x.cost.score)
    this.lateCost = translationCost(
      p.calibration,
      p.model.mass,
      winner,
      this.boost,
      null,
      winner.drift <= this.tolerance ? p.manifold.activeBurst : null,
    )
    this.decision = {
      task: 'translate',
      sample: winner.g.sample,
      pace: winner.g.pace,
      refit: !!winner.refit,
      ...(winner.valvesOnly ? { valvesOnly: true } : {}),
      drift: winner.drift,
      limit: this.tolerance,
      fallback: this.fallback,
      eligible: comparable.length,
      tested: choices.length,
      ...winner.cost,
    }
    this.ranking = comparable.map((x) => ({
      candidate: x.g.sample,
      refit: !!x.refit,
      drift: x.drift,
      ...x.cost,
    }))
    return winner
  }
  choose(p) {
    const { entry: world, aim, boost, tolerance } = this
    const src = p.calibration
    const bank = library[src.name]
    if (bank.urdf !== src.urdfHash) throw Error('平移动作库与机体不符')
    const t = new Trim(p, aim, world)
    const c = t.chain,
      e = t.valves
    this.scratch = c
    if (this.resume(p, t)) return true
    if (recall(p, this, bank)) return true
    const body = world.clone().applyQuaternion(p.R.clone().invert())
    const local = world.clone().applyQuaternion(aim.clone().invert())
    const code = best(Object.keys(axes), (k) => -axes[k].dot(body))
    const front = !this.brake && local.x < -0.58
    const choices = []
    const ready = src.q0.slice()
    if (src.equipment?.items.launcher)
      ready.splice(4, 4, ...src.equipment.items.launcher.arm_deg.map((x) => x * rad))
    const atStart =
      distance(ready, p.q) < 0.00001 &&
      p.R.angleTo(aim) < (this.guided ? 0.04 : 0.0001) &&
      !c.loose &&
      (!c.kit || c.hand === c.kit.order[0])
    const aligned = body.dot(axes[code]) > (this.guided ? 0.9992 : 0.99999) && atStart
    this.launch =
      aligned &&
      !this.brake &&
      code === 'W' &&
      p.H.length() / c.mass < 1e-7 &&
      p.model === p.chain &&
      !src.absentLinks?.length &&
      !src.loads?.length
    this.reusable =
      (boost || !src.weights || src.weights === criteria.weights) &&
      aligned &&
      body.dot(axes[code]) > 1 - 1e-12 &&
      p.manifold.ports.every((b) => b.servo.lengthSq() < 1e-14) &&
      p.H.length() < 1e-6 &&
      norm(p.dq) < 1e-8
    const candidates = Object.keys(axes).map((k) => [k, bank.poses[k]])
    if (this.guided && !this.live && !front && !aligned)
      candidates.unshift(['practiced', nearby(p, this, body)])
    for (const [k, seeds] of candidates) {
      if (!this.brake && k !== code && aligned) continue
      for (const [order, seed] of seeds.entries()) {
        // Seeds, accepted paths and saved trims always carry nominal
        // newtons. A short burst is scheduled from live credit only.
        let g = seed
        if (this.excluded?.has(g.sample)) continue
        if (!order && code === k) this.primary = g
        const path = g.path.map((q) => project(c, q.slice(), t.lo, t.hi))
        let a = p.q
        const R = p.R.clone()
        let peak = R.angleTo(aim) / rad
        for (const q of path) {
          t.move(R, a, q, 6)
          a = q
          peak = Math.max(peak, R.angleTo(aim) / rad)
        }
        const angle = R.angleTo(aim) / rad
        if (front && angle > Math.max(32, p.R.angleTo(aim) / rad + 4)) continue
        c.pose(a)
        e.position(c, g.servo, 4)
        e.position(c, g.servo, 4)
        const available = e.command(c, g.forces)
        if (!available && !this.brake) continue
        e.sum(0)
        if (this.brake && (!available || e.moment.length() > e.net.length() * 1e-6)) {
          // The equipment may have shifted the centre or masked a ray.
          // Reconstruct a balanced bank now, then align *its* direction.
          const guess = available
            ? e.net.clone().normalize()
            : world.clone().applyQuaternion(R.clone().invert())
          const bank = authority(e, c, V(), null, 0, guess, 1.5)
          if (bank && e.command(c, bank.values)) {
            e.sum(0)
            g = { ...seed, forces: e.ports.map((b) => b.force) }
          } else if (available) {
            // The original bank is useful as a seed even when there is
            // no zero-moment combination at exactly this joint pose.
            if (!e.command(c, g.forces)) continue
            e.sum(0)
          } else continue
        }
        const F = e.net.clone().applyQuaternion(R).divideScalar(c.mass)
        const along = F.dot(world)
        if (F.length() < 0.002) continue
        const drift = ratio(F, world),
          skew = F.angleTo(world)
        const move = distance(p.q, path[0]) / (distance(ready, g.path[0]) + 1e-6)
        const time = Math.max(
          0.01,
          g.time + (atStart ? 0 : Math.min(1.4, (Math.sqrt(move) - 1) * 0.65)),
        )
        choices.push({
          k,
          order,
          g,
          path,
          angle,
          drift,
          along,
          time,
          skew,
          positive_J: g.positive_J,
          total_N: e.total,
          peak: atStart ? g.peak : peak,
          acc: F.length(),
          normal: e.net.clone().normalize(),
          moment: e.moment.length() / e.net.length(),
          R,
        })
      }
    }
    const min = best(
      choices.filter((x) => x.along > 0.002),
      (x) => x.drift,
    )
    if (!choices.length) return false
    let picked = !this.brake && this.rank(p, choices, atStart)
    if (this.brake && choices.length) {
      const worthRefitting = choices.filter(
        (x) => x.moment < 1e-5 || (x.skew < 0.22 && x.moment < 1),
      )
      picked = best(
        worthRefitting,
        (x) =>
          x.time +
          p.velocity.length() / x.acc +
          (x.skew < 0.08 ? 0 : 1.2) +
          x.skew * 13 +
          x.moment * 4,
      )
    }
    if (!picked) picked = min || best(choices, (x) => x.skew + 0.01 * x.time)
    const { g, path, drift, moment } = picked
    this.normal = picked.normal
    this.sample = g.sample
    this.forecast = drift
    this.pace = this.brake ? 1 : g.pace
    this.path = path
    this.servo = g.servo
    this.forces = g.forces
    this.scratch = c
    this.terminal = picked.R
    this.elapsed = 0
    // Refit a changed payload or a direction between learned axes.
    if (
      !this.brake &&
      (moment > 1e-5 ||
        !min ||
        (!aligned &&
          (this.guided || drift > (boost ? tolerance : 0.015) || boost || picked.time > 2.4)))
    ) {
      this.selection = this.adapt(p, picked, choices, front)
      this.phase = 'planning'
    } else if (
      moment > 1e-5 ||
      (!aligned && drift > (boost ? tolerance : 0.015) && (!this.brake || picked.skew < 0.22))
    ) {
      const job = new Trim(p, aim, world, path.length).load({
        path,
        force: c.mass,
        valves: g.forces.map((x) => x / c.mass),
        servo: g.servo,
      })
      this.replan = job
      if (this.brake) job.steer()
      this.fit = job.balance(12, drift < 0.8)
      this.phase = 'planning'
    }
    if (
      this.brake &&
      (this.dock ? this.dock.canRoute(p, this.entry) : p.automatic) &&
      !this.excluded?.size
    ) {
      this.selection = this.refitBrake(p, choices, picked)
      this.phase = 'planning'
    } else if (this.brake && !this.fit && picked.skew > 0.008) {
      this.startTurn(p)
    }
    this.available = true
    return true
  }
  *refitBrake(p, choices, picked) {
    if (yield* brakeTrim(p, this, choices)) {
      this.fit = this.replan = null
      return true
    }
    if (!this.fit && picked.skew > 0.008) this.startTurn(p)
    return true
  }
  // The fitted direction is an optimizer target. Always meter the
  // re-projected valves in the original command frame before ranking.
  fitted(p, x, job, front) {
    const { aim, entry: world } = this,
      { g, path } = x,
      mass = job.chain.mass
    const { M, R } = job.eval
    const angle = R.angleTo(aim) / rad
    if (front && angle > Math.max(32, p.R.angleTo(aim) / rad + 3)) return null
    const e = job.valves
    const force = job.f.map((v) => v * job.force)
    const scale = Math.min(...force.map((f, j) => (f > 1e-7 ? e.ports[j].cap / f : Infinity)))
    if (
      !Number.isFinite(scale) ||
      M.length() > job.eval.F.length() * 1e-6 ||
      !e.command(
        job.chain,
        force.map((f) => f * scale),
      )
    )
      return null
    e.sum(0)
    const F = e.net.clone().applyQuaternion(R).divideScalar(mass)
    const drift = ratio(F, world),
      along = F.dot(world)
    if (along <= 0.002 || e.moment.length() > e.net.length() * 1e-6) return null
    const time =
      x.time + 0.55 * (Math.sqrt(distance(p.q, job.path[0])) - Math.sqrt(distance(p.q, path[0])))
    return {
      g: {
        ...g,
        forces: e.ports.map((b) => b.force),
        servo: e.ports.map((b) => b.servo.toArray()),
      },
      path: job.path,
      R,
      normal: e.net.clone().normalize(),
      drift,
      along,
      time,
      angle,
      total_N: e.total,
      peak: Math.max(angle, p.R.angleTo(aim) / rad),
      moment: e.moment.length() / e.net.length(),
      refit: true,
    }
  }
  compound(p) {
    const { src, chain, motion } = p
    return (
      motion &&
      !this.guided &&
      !this.brake &&
      p.model === chain &&
      !src.loads?.length &&
      !src.absentLinks?.length &&
      p.H.length() / chain.mass <= 1e-8 &&
      norm(p.dq) <= 1e-5 &&
      motion.input.toArray().filter(Boolean).length >= 2
    )
  }
  // Keep both the path and the physical gimbal targets. With redundant
  // outlets a different non-negative allocation may suffice on its own.
  *reallocate(p, choices) {
    const { aim, entry: world, boost, tolerance } = this
    const job = new Trim(p, aim, world)
    const e = job.valves,
      offers = []
    for (const x of choices) {
      if (!x.path.length || x.along < 1e-4 || (p.motion.input.x < 0 && x.angle > 32)) continue
      const c = job.chain.pose(x.path.at(-1))
      e.position(c, x.g.servo, 4)
      const d = world.clone().applyQuaternion(x.R.clone().invert())
      let fit = !boost && authority(e, c, V(), null, 0, d, 0)
      if (!fit || fit.alpha < 0.05)
        fit = authority(e, c, V(), null, 0, d, Math.min(0.5, tolerance * 0.92))
      yield
      if (!fit || fit.alpha < 0.05 || !e.command(c, fit.values)) continue
      e.sum(0)
      const a = e.net.clone().applyQuaternion(x.R).divideScalar(c.mass)
      const along = a.dot(world),
        moment = e.moment.length() / e.net.length()
      const drift = ratio(a, world)
      if (along < 0.05 || moment > 1e-6 || drift > tolerance) continue
      const travel = pathEstimate(p.calibration, c, p.q, x.path)
      if (travel.time >= 2.8) continue
      offers.push({
        ...x,
        g: { ...x.g, pace: 1, forces: e.ports.map((b) => b.force) },
        total_N: e.total,
        normal: e.net.clone().normalize(),
        drift,
        along,
        acc: a.length(),
        moment,
        refit: true,
        valvesOnly: true,
        estimated: true,
        positive_J: travel.positive_J,
        time: Math.max(0.01, travel.time),
      })
    }
    return offers
  }
  *diagonal(p, choices) {
    const { aim, entry: world, boost, tolerance } = this
    const { chain, motion } = p
    const front = motion.input.x < 0
    const priority = (x) =>
      x.skew + Math.min(1, x.moment) * 0.22 + 0.12 * Math.min(2, 1 / x.acc) + 0.03 * x.time
    const starts = choices.filter((x) => x.along > 0.002).sort((a, b) => priority(a) - priority(b))
    const sweep = chain.kit ? new EquipmentSweep(p.manifold.clearance) : null
    const used = [],
      offers = []
    for (const x of starts) {
      const { path, g } = x,
        end = path.at(-1)
      if (used.some((q) => distance(q, end) < 0.15)) continue
      if (used.length === 8 || offers.length === 2) break
      used.push(end)
      const desired = world.clone()
      // Try both the exact axis and a direction inside its drift cone.
      if (used.length % 3 && tolerance) {
        const side = x.normal.clone().applyQuaternion(x.R)
        desired
          .add(side.addScaledVector(world, -side.dot(world)).setLength(0.86 * tolerance))
          .normalize()
      }
      const job = new Trim(p, aim, desired, path.length)
      const force = chain.mass * Math.max(0.06, Math.min(x.along * 0.78, 0.7))
      job.load({ path, force, valves: g.forces.map((f) => f / force), servo: g.servo }).steer()
      yield* job.balance(15, true, 0, 1)
      const fit = this.fitted(p, x, job, front)
      if (!fit || fit.drift > Math.max(tolerance, boost ? 1e-5 : 0.01) || (front && fit.angle > 32))
        continue
      const travel = pathEstimate(p.calibration, job.chain, p.q, job.path, g.pace)
      if (travel.time + 0.05 / fit.along > 12) continue
      if (sweep && !(yield* sweep.clearPath(job.chain, p.q, job.path))) continue
      offers.push({
        ...fit,
        estimated: true,
        time: Math.max(0.01, travel.time),
        positive_J: travel.positive_J,
        diagonal: true,
      })
    }
    return offers
  }
  *adapt(p, picked, choices, front) {
    // Only the requested velocity increment is constrained. Preserve
    // the inertial velocity that was already present at this input.
    const { entry: world, aim, boost, tolerance } = this
    const accepted = choices.filter((x) => x.moment < 1e-5 && x.along > 0.002)
    const compound = this.compound(p)
    if (compound && !p.chain.kit && !accepted.some((x) => x.drift <= tolerance)) {
      const offers = yield* this.reallocate(p, choices)
      if (offers.length) return this.adopt(this.rank(p, offers, false))
    }
    const priority = (x) => x.skew + (x.time + 0.9 / x.acc) * 0.09 + Math.min(1, x.moment) * 0.12
    const upcoming = Array.from(
      new Set([picked, ...choices.slice().sort((a, b) => priority(a) - priority(b))]),
    ).slice(0, 5)
    const guided = []
    if (this.guided && !this.live) {
      // Direction alone can be correct while the pilot is facing away.
      // Try two detours through shape space, then two direct fits which
      // also include body attitude. Keep the original force-only fits.
      const near = best(
        choices.filter((x) => x.k === (front ? 'S' : 'W') && x.along > 0.04 && x.drift < 2),
        (x) => x.angle,
      )
      for (const [i, x] of [near || upcoming[0], upcoming[0]].entries()) {
        const end = x.path.at(-1)
        const extent = (i ? 1 : -1) * (end.length > 6 ? 0.58 : 1.03)
        const via = end.map((v, j) => 0.45 * v + 0.55 * p.q[j] + extent * Math.cos(j * 5.6 + i * 2))
        guided.push({ ...x, path: [via, end] })
      }
      guided.push(...upcoming.slice(0, 2))
    }
    for (const [index, x] of [...guided, ...upcoming.slice(0, this.live ? 3 : 5)].entries()) {
      const { path, g } = x
      const desired = world.clone()
      if (boost && x.drift > tolerance && x.along > 0) {
        const side = x.normal.clone().applyQuaternion(x.R)
        desired
          .add(side.addScaledVector(world, -side.dot(world)).setLength(0.91 * tolerance))
          .normalize()
      }
      const job = new Trim(p, aim, desired, path.length)
      job.live = this.live
      const mass = job.chain.pose(p.q).mass
      job.load({ path, force: mass, valves: g.forces.map((x) => x / mass), servo: g.servo }).steer()
      const sight = index < guided.length && x.along > 0.002
      yield* job.balance(
        sight ? 21 : 11,
        x.along > 0 && (x.drift < 2 || x.moment < 1e-5),
        sight ? Math.min(x.along * 0.74, 0.45) : 0,
      )
      const fit = this.fitted(p, x, job, front)
      if (fit) accepted.push(fit)
    }
    if (compound && !accepted.some((x) => x.drift <= tolerance)) {
      const extra = yield* this.diagonal(p, choices)
      accepted.push(...extra)
    }
    if (front && !accepted.length) accepted.push(...(yield* facingRoutes(p, aim, world, choices)))
    const nearest = best(accepted, (x) => x.drift)
    if (!nearest || (!front && nearest.drift > Math.max(2, boost ? tolerance : 0))) {
      // A nearly perpendicular burn can spend more than twice as much
      // impulse on drift as on the request. Try reorienting before
      // accepting that solution. Preserve the facing constraint on S.
      if (front) return null
      const rotations = []
      const legal = choices.filter((x) => x.moment < 1e-5).sort((a, b) => a.skew - b.skew)
      const used = []
      for (const x of legal) {
        const q = x.path.at(-1)
        if (used.some((u) => distance(q, u) < 0.1)) continue
        used.push(q)
        const path = yield* redirect(p, q, x.normal, world, used.length === 1 ? 7 : 6)
        const r = new Trim(p, aim, world)
        const R = r.predict(path)
        const a = x.normal.clone().applyQuaternion(R).multiplyScalar(x.acc)
        const along = a.dot(world)
        if (along > 0.002) {
          const angle = R.angleTo(aim) / rad
          rotations.push({
            ...x,
            g: { ...x.g, pace: 1 },
            refit: true,
            drift: ratio(a, world),
            path,
            R,
            along,
            angle,
            peak: angle,
          })
        }
        if (used.length === 3) break
      }
      if (!rotations.length && !nearest) return null
      accepted.push(...rotations)
    }
    let offered = accepted
    if (this.guided && !boost) {
      const onAxis = accepted.filter((x) => x.along > 0.08 && x.moment < 1e-5 && x.drift < 0.015)
      const nearest = best(onAxis, (x) => x.angle)
      if (nearest) offered = onAxis.filter((x) => x.angle < nearest.angle + 8)
    }
    return this.adopt(this.rank(p, offered, false))
  }
  adopt(winner) {
    if (!winner) return null
    this.pace = winner.g.pace
    this.sample = winner.g.sample
    this.path = winner.path
    this.servo = winner.g.servo
    this.forces = winner.g.forces
    this.normal = winner.normal
    this.forecast = winner.drift
    this.fallback = this.boost && winner.drift > this.tolerance
    this.terminal = winner.R
    return winner
  }
  startTurn(p) {
    const end = this.path.at(-1)
    const guess = this.normal.clone().applyQuaternion(p.R)
    if (this.brake && p.src.name === 'zeong' && !this.cycles && guess.angleTo(this.entry) > 0.4)
      this.pivot = redirectPivot(p, end, this.normal, this.entry)
    if (this.pivot) {
      this.path = [end]
      this.index = 0
    } else this.turn = redirect(p, end, this.normal, this.entry)
    this.cycles = (this.cycles || 0) + 1
    this.limits = null
    this.phase = 'planning'
  }
  next(p, h) {
    this.elapsed += h
    if (this.phase === 'braking') {
      if (norm(p.dq) > 0.00001) return p.q.slice()
      if (!this.choose(p)) this.phase = 'unavailable'
    }
    if (!this.available) return p.q.slice()
    if (this.selection) {
      let step
      for (let k = 0; k < (this.guided ? 4 : 6); k++) {
        step = this.selection.next()
        if (step.done) break
      }
      if (!step.done) return p.q.slice()
      this.selection = null
      if (this.turn) return p.q.slice()
      if (!step.value) {
        this.phase = 'unavailable'
        this.available = false
        return p.q.slice()
      }
    }
    if (this.approach) {
      if (this.approachTick < this.approach.length) {
        this.phase = 'swing'
        this.approachRate = this.approach.rate(++this.approachTick)
        return p.q.slice()
      }
      // The live stop, pointing and valve checks below still apply.
      this.approach = this.approachRate = null
    }
    if (this.pivot) {
      const q = this.pivot.next(p, 0, {})
      if (
        !this.pivot.fire ||
        this.pivot.error.length() > 2e-6 ||
        p.H.length() / p.chain.mass > 5e-6
      ) {
        this.phase = 'aim'
        this.limits = this.pivot.limits
        return q
      }
      this.pivot = this.limits = null
    }
    if (this.turn) {
      let step
      for (let i = 0; i < 5; i++) {
        step = this.turn.next()
        if (step.done) break
      }
      if (!step.done) return p.q.slice()
      this.path = step.value
      this.index = 0
      this.turn = null
    }
    if (this.fit) {
      let step
      for (let k = 0; k < 6; k++) {
        step = this.fit.next()
        if (step.done) break
      }
      if (!step.done) return p.q.slice()
      const { along, drift, M, R } = step.value
      const job = this.replan
      if (
        along > 0.003 &&
        M.length() < 1e-6 * along &&
        (this.brake || drift.length() / along < this.forecast + 0.01) &&
        (this.brake || job.local.x > -0.58 || R.angleTo(this.aim) < 32 * rad)
      ) {
        this.path = job.path
        this.terminal = R
        this.normal = job.eval.F.clone().normalize()
        this.forces = job.f.map((x) => x * job.force)
        this.servo = job.valves.ports.map((b) => b.servo.toArray())
        this.forecast = drift.length() / along
        this.fallback = this.boost && this.forecast > this.tolerance
      }
      this.fit = this.replan = null
    }
    // A refitted approach may pass through a stowed weapon even if
    // both endpoints clear it. Check each new path in the actual loadout
    // before starting the swing, including subsequent C corrections.
    const c = this.scratch
    if (
      c.kit &&
      (c.hand !== c.kit.order[0] ||
        c.loose ||
        (this.brake && !this.decision) ||
        (!this.brake && !this.decision?.retrieved && !this.reusable)) &&
      this.checked !== this.path
    ) {
      this.sweep ??= new EquipmentSweep(p.manifold.clearance)
      this.screen ??= this.sweep.clearPath(c, p.q, this.path)
      const result = this.screen.next()
      if (!result.done) {
        this.phase = 'planning'
        return p.q.slice()
      }
      this.screen = null
      if (!result.value) {
        this.phase = 'blocked'
        this.available = false
        if (!this.brake && this.sample) {
          this.excluded ??= new Set()
          this.excluded.add(this.sample)
          this.phase = 'braking'
        }
        return p.q.slice()
      }
      this.checked = this.path
    }
    while (this.index < this.path.length) {
      const q = this.path[this.index]
      if (!stopped(p, q)) {
        this.phase = 'swing'
        if (!this.limits)
          this.limits = profile(pathLimits(p.calibration, this.scratch, p.q, q), this.pace)
        return q
      }
      this.limits = null
      this.index++
    }
    if (
      this.brake &&
      !this.ready &&
      (this.cycles || 0) < 15 &&
      p.H.length() / p.chain.mass < 0.001 &&
      this.normal.clone().applyQuaternion(p.R).angleTo(this.entry) >
        (this.dock
          ? Math.max(2e-6, 0.00014 / Math.max(0.25, p.velocity.length()))
          : p.automatic
            ? Math.min(0.008, 0.003 / p.velocity.length())
            : Math.max(0.001, 0.00035 / p.velocity.length()))
    ) {
      this.startTurn(p)
      return p.q.slice()
    }
    this.ready = true
    return p.q.slice()
  }
  // Compare a moment-free burn with a small, recoverable angular
  // impulse. The power arbiter checks the actual midpoint load again.
  early(p, midR) {
    if (this.waitForTrim && !this.live && this.entry.dot(p.wanted) > 1 - 1e-10) return false
    const e = p.manifold,
      c = p.chain
    if (
      this.brake ||
      !this.available ||
      this.phase !== 'swing' ||
      this.turn ||
      this.selection ||
      !this.forces
    )
      return false
    const n = p.wanted.clone().applyQuaternion(midR.clone().invert())
    const cone =
      this.boost || this.trackingFrom || this.live
        ? this.tolerance
        : Math.min(0.015, Math.max(0.001, this.forecast))
    const direct = authority(e, c, V(), null, 0, n, cone)
    let a = direct
    if (this.launch && !this.fallback && this.entry.dot(p.wanted) > 1 - 1e-8) {
      this.reserve ??= reserve(p, this)
      const pulse = anticipate(p, this, midR)
      if (pulse && pulse.alpha > Math.max(this.boost ? 0.01 : 0.04, direct?.alpha || 0)) {
        a = pulse
      }
    }
    if (!a || a.alpha < 0.01) return false
    if (!this.boost) {
      // Compare extra impulse per unit gain with the time saved by
      // delivering this part now. The joint-power check follows.
      const unit = a.values.reduce((t, x) => t + x, 0) / a.alpha
      const later = this.lateCost
      if (later) {
        const weights = p.calibration.weights || criteria.weights
        const fuel = (weights.fuel * (unit - later.impulse_Ns)) / c.mass
        const time =
          (weights.time * (1 - criteria.responseShare) * (later.duration_s - later.response_s)) /
          criteria.time_s
        if (fuel > time) return false
      }
    }
    if (!e.command(c, a.values)) return false
    // Anticipatory pulses have a matched compensating impulse. Only a
    // zero-moment bank can be accelerated without changing that contract.
    if (a === direct && !this.fallback) e.throttle(e.ceiling)
    if (a !== direct) {
      this.recover = true
      this.earlyTicks = (this.earlyTicks || 0) + 1
    }
    return true
  }
  allocate(p, h) {
    const e = p.manifold
    e.close()
    if (this.pivot) {
      this.pivot.allocate(p, h)
      return
    }
    if (!this.servo) return
    let servo = this.servo
    if (this.trackingFrom && !this.ready) {
      const end = this.path[0]
      const u = Math.min(1, distance(p.q, this.origin) / Math.max(1e-8, distance(end, this.origin)))
      servo = servo.map((v, i) => v.map((x, j) => u * x + (1 - u) * this.trackingFrom[i][j]))
    }
    e.position(p.model, servo, h)
    if (!this.ready) return
    if (
      e.ports.some(
        (b, j) =>
          this.forces[j] > 0 && (b.blocked === 'slewing' || b.servo.distanceTo(b.demand) > 1e-9),
      )
    ) {
      this.phase = 'slew'
      return
    }
    if (!e.command(p.model, this.forces)) {
      this.phase = 'blocked'
      return
    }
    const net = V(),
      moment = V()
    for (const b of e.ports) {
      net.addScaledVector(b.f, b.force)
      moment.addScaledVector(b.arm, b.force)
    }
    net.applyQuaternion(p.R)
    const along = net.dot(p.wanted)
    if (
      along <= 0 ||
      moment.length() > net.length() * 1e-5 ||
      (this.brake &&
        ratio(net, p.wanted) > 0.01 &&
        !(p.automatic && net.clone().cross(p.velocity).length() < 0.0045 * net.length()))
    ) {
      e.close()
      this.phase = 'unavailable'
      return
    }
    const off = ratio(net, p.wanted)
    this.forecast = off
    this.fallback = this.boost && off > this.tolerance
    if (this.recover && !p.preparing && p.H.length() / p.chain.mass >= 1e-7) {
      const brake = anticipate(p, this, p.R, true)
      if (brake && e.command(p.chain, brake.values)) {
        this.phase = 'compensating'
        this.fired = true
        return
      }
    }
    if (
      !this.brake &&
      !this.remembered &&
      !p.chain.change &&
      !p.chain.throw &&
      p.freeSpin() <= spinTracking
    ) {
      p.readyTrim = {
        direction: p.wanted.clone(),
        mass: p.model.mass,
        q: p.q.slice(),
        R: p.R.clone(),
        hand: p.chain.hand,
        weights: p.calibration.weights,
        sample: this.sample,
        boost: this.boost,
        tolerance: this.tolerance,
        drift: off,
        forces: e.ports.map((b) => b.force),
        servo: e.ports.map((b) => b.servo.clone()),
      }
      this.remembered = true
    }
    if (p.preparing) {
      e.close()
      this.phase = 'primed'
      return
    }
    this.phase = this.fallback ? 'outside' : off > 0.025 ? 'closest' : 'burn'
    const limit = this.brake || off <= this.tolerance ? e.ceiling : 1
    const level = this.dock
      ? this.dock.scale(p, net, h, limit)
      : this.brake
        ? Math.min(limit, Math.max(0, (-net.dot(p.velocity) * p.chain.mass) / (h * net.lengthSq())))
        : limit
    e.throttle(level)
    this.fired = true
  }
}
