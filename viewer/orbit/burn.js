// A valve may change both linear and angular momentum. Forecast the
// *actual* body rotation on the way to each trim, then remeasure the
// installed wrench before committing any flow.
import { Vector3 } from 'three'
import { rad } from './mechanics.js'
import { pathLimits, pathEstimate } from './power.js'
import { criteria, profile, translationCost } from './loss.js'
import { authority } from './wrench.js'
import { redirectPivot } from './pivot.js'
import { redirect } from './redirect.js'
import { Trim } from './translation.js'
import { project } from './range_guards.js'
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
      x.cost = translationCost(p.calibration, p.model.mass, x, this.boost, value)
    }
    const winner = best(comparable, (x) => x.cost.score)
    this.lateCost = translationCost(p.calibration, p.model.mass, winner, this.boost)
    this.decision = {
      task: 'translate',
      sample: winner.g.sample,
      pace: winner.g.pace,
      refit: !!winner.refit,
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
      p.R.angleTo(aim) < 0.0001 &&
      !c.loose &&
      (!c.kit || c.hand === c.kit.order[0])
    const aligned = body.dot(axes[code]) > 0.99999 && atStart
    this.reusable =
      (boost || !src.weights || src.weights === criteria.weights) &&
      aligned &&
      body.dot(axes[code]) > 1 - 1e-12 &&
      p.manifold.ports.every((b) => b.servo.lengthSq() < 1e-14) &&
      p.H.length() < 1e-6 &&
      norm(p.dq) < 1e-8
    for (const k of Object.keys(axes)) {
      if (!this.brake && k !== code && aligned) continue
      for (const [order, seed] of bank.poses[k].entries()) {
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
            if (!e.command(c, seed.forces)) continue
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
        (!aligned && (drift > (boost ? tolerance : 0.015) || boost || picked.time > 2.4)))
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
    if (this.brake && !this.fit && picked.skew > 0.008) {
      this.startTurn(p)
    }
    this.available = true
    return true
  }
  *adapt(p, picked, choices, front) {
    // Only the requested velocity increment is constrained. Preserve
    // the inertial velocity that was already present at this input.
    const { entry: world, aim, boost, tolerance } = this
    const accepted = choices.filter((x) => x.moment < 1e-5 && x.along > 0.002)
    const priority = (x) => x.skew + (x.time + 0.9 / x.acc) * 0.09 + Math.min(1, x.moment) * 0.12
    const upcoming = Array.from(
      new Set([picked, ...choices.slice().sort((a, b) => priority(a) - priority(b))]),
    ).slice(0, 5)
    for (const x of upcoming) {
      const { path, g } = x
      const desired = world.clone()
      if (boost && x.drift > tolerance && x.along > 0) {
        const side = x.normal.clone().applyQuaternion(x.R)
        desired
          .add(side.addScaledVector(world, -side.dot(world)).setLength(0.91 * tolerance))
          .normalize()
      }
      const job = new Trim(p, aim, desired, path.length)
      const mass = job.chain.pose(p.q).mass
      job.load({ path, force: mass, valves: g.forces.map((x) => x / mass), servo: g.servo }).steer()
      yield* job.balance(11, x.along > 0 && (x.drift < 2 || x.moment < 1e-5))
      const { M, R } = job.eval
      const angle = R.angleTo(aim) / rad
      if (front && angle > Math.max(32, p.R.angleTo(aim) / rad + 3)) continue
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
        continue
      e.sum(0)
      const F = e.net.clone().applyQuaternion(R).divideScalar(mass)
      const drift = ratio(F, world),
        along = F.dot(world)
      if (along <= 0.002 || e.moment.length() > e.net.length() * 1e-6) continue
      const time =
        x.time + 0.55 * (Math.sqrt(distance(p.q, job.path[0])) - Math.sqrt(distance(p.q, path[0])))
      accepted.push({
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
      })
    }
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
    const winner = this.rank(p, accepted, false)
    this.pace = winner.g.pace
    this.path = winner.path
    this.servo = winner.g.servo
    this.forces = winner.g.forces
    this.sample = winner.g.sample
    this.normal = winner.normal
    this.forecast = winner.drift
    this.fallback = boost && winner.drift > tolerance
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
      for (let k = 0; k < 6; k++) {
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
          : Math.max(0.001, 0.00035 / p.velocity.length()))
    ) {
      this.startTurn(p)
      return p.q.slice()
    }
    this.ready = true
    return p.q.slice()
  }
  // While limbs are moving, use any moment-free acceleration already
  // available at the actual midpoint. Angular impulse cannot be hidden
  // in this early burn. The power arbiter checks the extra load again.
  early(p, midR) {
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
    const cone = this.boost ? this.tolerance : Math.min(0.015, Math.max(0.001, this.forecast))
    const a = authority(e, c, V(), null, 0, n, cone)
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
    e.position(p.model, this.servo, h)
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
      (this.brake && ratio(net, p.wanted) > 0.01)
    ) {
      e.close()
      this.phase = 'unavailable'
      return
    }
    const off = ratio(net, p.wanted)
    this.forecast = off
    this.fallback = this.boost && off > this.tolerance
    this.phase = this.fallback ? 'outside' : off > 0.025 ? 'closest' : 'burn'
    const level = this.dock
      ? this.dock.scale(p, net, h)
      : this.brake
        ? Math.min(1, Math.max(0, (-net.dot(p.velocity) * p.chain.mass) / (h * net.lengthSq())))
        : 1
    for (const b of e.ports) b.force *= level
    this.fired = true
  }
}
