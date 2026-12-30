// Joint motion and measured valve commands are selected as a single action.
// An interpolated turn is corrected and checked in a separate mechanical
// model. The real flight always integrates its own forces and angular momentum.
import { Vector3 } from 'three'
import { dt, rad } from './mechanics.js'
import { loss, criteria } from './loss.js'
import { Predictor, timing } from './pulse_model.js'
import { swingOptions, applySwing } from './swing.js'
import { pivotChoice } from './pivot.js'
import { freeHorizon } from './deviation.js'
import library from './pulses.json' with { type: 'json' }
import locked from './locked.json' with { type: 'json' }

const max = (a) => Math.max(...a.map(Math.abs))
const matches = (a, b) => a.every((x, j) => Math.abs(x - b[j]) < 1e-10)

function entries(p, error) {
  const c = p.chain,
    src = p.src
  const loaded = library[src.name]
  if (
    !loaded ||
    loaded.urdf !== src.urdfHash ||
    loaded.watts !== src.motors.generator_W ||
    p.model !== c ||
    src.absentLinks?.length ||
    src.loads?.length ||
    !!c.kit !== !!src.equipment ||
    c.loose ||
    c.tuck ||
    c.hand !== c.kit?.order[0] ||
    p.H.length() > 1e-7 ||
    max(p.dq) > 1e-9 ||
    !matches(p.q, loaded.poses[0].flow.points[0])
  )
    return []
  const s = p.deviation.active
  const atRest = s && s.dx.length() < 1e-8 && s.dv.length() < 1e-9
  const near = []
  const angle = error.length()
  const radius = angle <= 0.2 ? 0.2 : angle < 0.83 ? 0.36 : Math.min(0.82, 0.51 * angle + 0.08)
  const unit = error.clone().normalize()
  const reference = locked[src.name]
  if (reference && reference.urdf !== src.urdfHash) throw Error('锁定关节的对照动作与机体不匹配')
  for (const item of (p.articulated ? loaded.poses : []).concat(reference?.poses || [])) {
    if (item.impulse && (p.noPropellant || !atRest || s.maxX === 0 || s.maxV === 0)) continue
    if (item.flow.servo && p.manifold.ports.some((b) => b.servo.lengthSq() > 1e-14)) continue
    const distance = new Vector3(...item.axis).multiplyScalar(item.angle * rad).distanceTo(error)
    if (
      distance < (item.flow.locked ? 1e-7 : radius) &&
      (distance < 0.2 || unit.dot(new Vector3(...item.axis).normalize()) > 0.85)
    )
      near.push({ item, distance })
  }
  return near.sort((a, b) => a.distance - b.distance)
}
function option(p, item, pace) {
  const { work, impulse, excess, flow, ticks, sample } = item
  if (flow.locked && pace !== 1) return null
  const count = Math.ceil(ticks / pace)
  const seconds = count * flow.points.length * dt
  const state = p.deviation.active
  const peak = state.horizon === freeHorizon && !item.tuned ? item.freeX : item.peakX
  if (impulse && ((item.endV ?? item.peakV) / seconds > state.maxV || !(peak <= state.maxX)))
    return null
  // A replayed price is only valid for the intact pose, pace and axis
  // checked by entries(). An online refit must use its own rehearsal.
  const [nominal, positive, angle, alternatives] = item.price?.[pace] || [
    seconds,
    work / (seconds * seconds),
    excess,
  ]
  const entry =
    alternatives && Object.hasOwn(alternatives, state.maxV) ? alternatives[state.maxV] : nominal
  if (entry === null) return null
  // A slow brake tail cannot extend beyond the observation window,
  // even if the body first enters the quiet band partway through it.
  if (Math.max(entry, seconds) + 0.5 > state.horizon) return null
  const cost = loss(
    p.calibration,
    p.chain.mass,
    {
      positive,
      impulse: impulse / seconds,
      seconds: entry,
      angle,
    },
    p.boost,
  )
  return {
    flow,
    ticks: count,
    decision: {
      compensated: !!flow.transient,
      path_s: seconds,
      source: item.price ? 'replay' : 'forecast',
      peak_m_s: item.peakV / seconds,
      end_m_s: item.endV == null ? null : item.endV / seconds,
      localMap: !!item.localMap,
      trial_s: item.trial_s || null,
      task: flow.locked ? 'fixed' : impulse ? 'pulse' : 'curve',
      sample,
      pace,
      tuned: !!item.tuned,
      ...cost,
    },
  }
}
// For larger requests, estimate how well each nearby start can be
// refitted before spending the full actuator-rate integration on one.
function* preview(solver, entries, target, state, minimum) {
  let winner = null
  const first = entries[0]
  for (const opt of entries.slice(0, 8)) {
    const item = opt.item
    if (!item.slopes) continue
    const flow = structuredClone(item.flow)
    if (item.slopes[0]?.length === 9) flow.trimVelocity = true
    const e = solver.trace(flow, 3, target)
    yield* solver.adjust(flow, target, e, item.slopes)
    const r = solver.trace(flow, 3, target)
    if (max(r.slice(0, 3)) > 0.065 || max(r.slice(3, 6)) > 0.015) continue
    const trace = yield* solver.integrate(flow, 5, target, true)
    if (trace.denied.size || trace.interference) continue
    const need = solver.required(trace, state.maxX, state.maxV, flow.transient, state.horizon)
    // Small residuals may still require one final Newton correction.
    const seconds = Math.max(
      trace.seconds,
      Math.min(need, flow.trimVelocity ? trace.seconds * 1.85 : Infinity),
    )
    if (!(seconds < minimum && seconds + 0.5 <= state.horizon)) continue
    if (!winner || seconds < winner.guess) winner = { ...opt, guess: seconds, flow }
  }
  // This pass orders proposals. Only the full pass below may admit one.
  return { sample: (winner || first).item.sample, flow: winner?.flow }
}

// Only the first target of a stationary, same-installation comparison can
// share identical calculations. Cache purely mechanical predictions,
// never observations, losses, choices or commands from a different pilot.
// Keep the same yields on a cache hit so planning time is still charged.
function* forecast(cache, key, create) {
  if (!cache) return yield* create()
  const id = JSON.stringify(key)
  let job = cache.get(id)
  if (!job) {
    job = { iter: create(), steps: 0 }
    cache.set(id, job)
  }
  let n = 0
  for (;;) {
    if (n === job.steps) {
      if (job.iter) {
        const step = job.iter.next()
        if (step.done) {
          job.iter = null
          job.value = step.value
        } else job.steps++
      }
      if (!job.iter) return structuredClone(job.value)
    }
    n++
    yield
  }
}

function* retarget(solver, input, target, state, entry) {
  const { item } = entry
  const flow = structuredClone(input)
  if (item.slopes?.[0]?.length === 9) flow.trimVelocity = true
  const fit = yield* solver.search(flow, target, {
    position: state.maxX,
    velocity: state.maxV,
    horizon: state.horizon,
    loops: entry.distance > 0.2 ? 10 : 6,
    slopes: item.slopes,
  })
  if (!fit) return null
  const { ticks, trace } = fit
  return {
    sample: item.sample,
    trial_s: item.trial_s,
    ticks,
    flow,
    work: trace.work,
    impulse: trace.impulse,
    localMap: !!item.slopes,
    excess: trace.excess,
    peakV: trace.peakV,
    peakX: trace.peakX,
    tuned: true,
    endV: flow.transient ? trace.checkpoints.at(-1)[1].length() : undefined,
  }
}

function* search(pilot, directory, error) {
  const target = pilot.R.clone().invert().multiply(pilot.commanded)
  const { maxX, maxV, horizon } = pilot.deviation.active
  const state = { maxX, maxV, horizon }
  const choices = pilot.articulated
    ? swingOptions(pilot).map((swing) => ({ swing, decision: swing.decision }))
    : []
  // From the first yield on this search refers only to its initial
  // bounds, mass and prices. Never stage a command on the live pilot.
  const p = {
    src: pilot.src,
    calibration: { ...pilot.calibration },
    boost: pilot.boost,
    chain: { mass: pilot.chain.mass },
    deviation: { active: state },
  }
  const minimum = (key) => Math.min(Infinity, ...choices.map((c) => c.decision[key]))
  const add = (item) => {
    for (const pace of [1, 0.8, 0.6]) {
      const opt = option(p, item, pace)
      if (opt) {
        choices.push(opt)
        if (p.boost) break
      }
    }
  }
  const matches = directory.filter((t) => t.distance < 0.001)
  if (matches.length) {
    for (const { item } of matches) add(item)
  } else {
    // Never substitute a nearby trajectory for the requested turn. Solve
    // the endpoint again and recertify the path at full integration rate.
    const cache = pilot.counter === 0 ? pilot.firstTarget : null
    const identity = [target.toArray(), maxX, maxV, horizon]
    for (const external of [false, true]) {
      // Prefer low-cost starts among the nearest examples. Charging the
      // additional search time matters when a complete swing is ready.
      // This is a heuristic shortlist, never a proof of dominance.
      const near = directory.filter((r) => !!r.item.impulse === external)
      if (!near.length || (near[0].distance >= 0.2 && choices.some((c) => c.swing))) continue
      const options = near
        .filter((r) => r.distance <= near[0].distance + (error.length() > 0.83 ? 0.22 : 0.018))
        .map((r) => {
          const prior = option(p, r.item, 1)
          return {
            ...r,
            forecast: prior?.decision?.score ?? Infinity,
            seconds: prior?.decision?.duration_s ?? Infinity,
          }
        })
        .sort((a, b) => a.seconds - b.seconds)
      const large = error.length() > 0.83 && !choices.some((c) => c.swing)
      let entry = options[0]
      let start = null
      if (large && options.length > 1) {
        const cap = minimum('duration_s') * 1.1
        const guess = yield* forecast(
          cache,
          ['preview', identity, cap, options.slice(0, 8).map((r) => r.item.sample)],
          () => preview(new Predictor(p.src), options, target, state, cap),
        )
        entry = options.find((r) => r.item.sample === guess.sample)
        start = guess.flow
      }
      const w = p.calibration.weights || criteria.weights
      const delay = dt * Math.ceil((entry.item.ticks * entry.item.flow.points.length) / 140)
      const bound = 1 - Math.min(0.16, entry.distance)
      if (
        choices.length &&
        entry.seconds * bound + delay >= minimum('duration_s') &&
        (p.boost || entry.forecast * bound + (delay * w.time) / criteria.time_s >= minimum('score'))
      )
        continue
      const { item } = entry
      const fit = yield* forecast(
        cache,
        ['fit', identity, item.sample, entry.distance > 0.2, start],
        () => retarget(new Predictor(p.src), start || item.flow, target, state, entry),
      )
      if (!fit) continue
      const { ticks, flow } = fit
      if (large) {
        // Retiming a poor seed to bleed off velocity can take much
        // longer than the earlier closed-loop attempts. Discard such
        // starts and leave the independent stroke planner available.
        const attempts = directory.filter((x) => x.item.trial_s && !x.item.impulse).slice(0, 5)
        const sum = attempts.reduce((s, c) => s + c.item.trial_s, 0)
        if (attempts.length && ticks * flow.points.length * dt > (1.25 * sum) / attempts.length)
          continue
      }
      add(fit)
    }
  }
  return { choices, error }
}

function accept(p, { choices, error }) {
  if (!choices.length) return null
  const pivot = pivotChoice(p, error, 0, true)
  if (pivot) {
    for (const v of pivot.ranking) choices.push({ pivot, decision: v })
  }
  const winner = choices.reduce((a, b) => (b.decision.score < a.decision.score ? b : a))
  p.turnRanking = choices.map((r) => r.decision)
  p.turnChoice = { ...winner.decision, eligible: choices.length }
  if (winner.pivot) {
    pivot.decision = p.turnChoice
    pivot.ranking = p.turnRanking
    p.pair = pivot
    return null
  }
  if (winner.swing) {
    applySwing(p, winner.swing)
    return null
  }
  return new Pulse(winner)
}
export class Pulse {
  constructor({ flow, ticks }) {
    this.ticks = ticks
    this.flow = flow
    this.v = timing(flow.points)
    this.length = ticks * flow.points.length
    this.compensated = !!flow.transient
    this.tick = 0
    this.time = this.length * dt
  }
  step(p) {
    const { ticks, flow, v } = this
    const i = Math.floor(this.tick / ticks),
      u = ((this.tick % ticks) + 1) / ticks
    const rates = v[i].map((a, j) => (a + (v[i + 1][j] - a) * u) / (ticks * dt))
    const e = p.manifold
    e.close()
    if (flow.servo) e.position(p.chain, flow.servo, dt)
    const force = flow.forces[i]
    if (force.some((x) => x > 0)) {
      if (p.noPropellant) throw Error('纯肢体动作包含喷口请求')
      if (
        !e.command(
          p.chain,
          force.map((x) => (x * p.chain.mass) / (this.time * this.time)),
        )
      )
        this.stopped = true
    }
    this.tick++
    if (this.tick === this.length) this.stopped = true
    return rates
  }
}
// A physics tick gets five search iterations. The browser can stage
// *at most* these iterations between frames; offline drivers drain
// them synchronously. Nothing is applied before pulseStep rechecks the
// current target, steering input, mode and braking state.
export function prepareTurn(request, deadline = Infinity) {
  if (!request?.plan || request.answer) return true
  while (request.prepared < 5) {
    if (deadline !== Infinity && performance.now() >= deadline) return false
    const result = request.plan.next()
    request.prepared++
    if (result.done) {
      request.answer = result.value
      break
    }
  }
  return true
}

export function pulseStep(p, error, active, canBrake) {
  const previous = p.pulse
  // A new target can supersede a swing straight away. A thrust pulse
  // may already have delivered angular impulse. Preserve its braking
  // tail until the external angular momentum is discharged. Never do
  // this on free coast, explicit isolation or a changed load.
  const running = previous?.current && !previous.current.stopped
  p.finishingPulse = !!(
    running &&
    (!active || previous.target.angleTo(p.commanded) > 0.06) &&
    canBrake &&
    !p.noPropellant &&
    (p.H.length() / p.chain.mass > 1e-6 || previous.current.compensated)
  )
  if (p.finishingPulse) return previous.current.step(p)
  if (!active) {
    p.pulse = null
    return null
  }
  if (
    previous?.current?.stopped &&
    previous.current.flow.locked &&
    previous.target.angleTo(p.commanded) < 1e-7 &&
    p.deviation.active?.duration < 18
  ) {
    // This reference explicitly includes the coast to the end of the
    // observation window. Continue integrating the remaining momentum.
    p.manifold.close()
    return p.q.map(() => 0)
  }
  if (running) {
    if (previous.target.angleTo(p.commanded) > 0.06) {
      p.pulse = null
      return null
    }
    return previous.current.step(p)
  }
  if (error.length() < 0.1 || p.strokes.path || p.strokes.search) {
    p.pulse = null
    return null
  }
  const s = p.deviation.active
  if (!s) return null
  if (previous?.plan && previous.target.angleTo(p.commanded) > 0.002) {
    // A moving reticle must not repeatedly restart a multi-tick
    // rehearsal and keep the entire vehicle waiting at rest.
    p.pulse = null
    return null
  }
  const stale =
    previous?.plan &&
    (previous.weights !== p.calibration.weights ||
      previous.maxX !== s.maxX ||
      previous.maxV !== s.maxV ||
      previous.horizon !== s.horizon)
  if (
    !previous ||
    stale ||
    previous.fast !== p.boost ||
    previous.target.angleTo(p.commanded) > 0.002
  ) {
    const directory = entries(p, error)
    p.pulse = {
      target: p.commanded.clone(),
      fast: p.boost,
      plan: directory.length ? search(p, directory, error) : null,
      prepared: 0,
      maxX: s.maxX,
      maxV: s.maxV,
      horizon: s.horizon,
      weights: p.calibration.weights,
    }
  }
  const request = p.pulse
  if (!request.plan) return null
  prepareTurn(request)
  request.prepared = 0
  if (!request.answer) {
    p.manifold.close()
    return p.q.map(() => 0)
  }
  request.plan = null
  request.current = accept(p, request.answer)
  request.answer = null
  return request.current?.step(p) || null
}
