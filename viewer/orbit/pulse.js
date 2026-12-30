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
  const reference = locked[src.name]
  if (reference && reference.urdf !== src.urdfHash) throw Error('锁定关节的对照动作与机体不匹配')
  for (const item of (p.articulated ? loaded.poses : []).concat(reference?.poses || [])) {
    if (item.impulse && (p.noPropellant || !atRest || s.maxX === 0 || s.maxV === 0)) continue
    if (item.flow.servo && p.manifold.ports.some((b) => b.servo.lengthSq() > 1e-14)) continue
    const distance = new Vector3(...item.axis).multiplyScalar(item.angle * rad).distanceTo(error)
    if (distance < (item.flow.locked ? 1e-7 : 0.2)) near.push({ item, distance })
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
  const [entry, positive, angle] = item.price?.[pace] || [
    item.settled ?? seconds,
    work / (seconds * seconds),
    excess,
  ]
  if (entry + 0.5 > state.horizon) return null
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
      source: item.price || item.settled ? 'replay' : 'forecast',
      peak_m_s: item.peakV / seconds,
      end_m_s: item.endV == null ? null : item.endV / seconds,
      localMap: !!item.localMap,
      task: flow.locked ? 'fixed' : impulse ? 'pulse' : 'curve',
      sample,
      pace,
      tuned: !!item.tuned,
      ...cost,
    },
  }
}
function* search(p, directory, error) {
  const target = p.R.clone().invert().multiply(p.commanded)
  const state = p.deviation.active
  const choices = p.articulated
    ? swingOptions(p).map((swing) => ({ swing, decision: swing.decision }))
    : []
  const minimum = (key) => Math.min(Infinity, ...choices.map((c) => c.decision[key]))
  const add = (item) => {
    for (const pace of p.boost ? [1] : [1, 0.8, 0.6]) {
      const opt = option(p, item, pace)
      if (opt) choices.push(opt)
    }
  }
  const matches = directory.filter((t) => t.distance < 0.001)
  if (matches.length) {
    for (const { item } of matches) add(item)
  } else {
    // Never substitute a nearby trajectory for the requested turn. Solve
    // the endpoint again and recertify the path at full integration rate.
    const solver = new Predictor(p.src)
    for (const external of [false, true]) {
      // Prefer low-cost starts among the nearest examples. Charging the
      // additional search time matters when a complete swing is ready.
      // This is a heuristic shortlist, never a proof of dominance.
      const near = directory.filter((r) => !!r.item.impulse === external)
      if (!near.length) continue
      const options = near
        .filter((r) => r.distance <= near[0].distance + 0.018)
        .map((r) => {
          const prior = option(p, r.item, 1)
          return {
            ...r,
            forecast: prior?.decision?.score ?? Infinity,
            seconds: prior?.decision?.duration_s ?? Infinity,
          }
        })
        .sort((a, b) => a.seconds - b.seconds)
      const entry = options[0]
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
      const flow = structuredClone(item.flow)
      const fit = yield* solver.search(flow, target, {
        position: state.maxX,
        velocity: state.maxV,
        horizon: state.horizon,
        loops: 5,
        slopes: item.slopes,
      })
      if (!fit) continue
      const { ticks, trace } = fit
      add({
        sample: item.sample,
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
      })
    }
  }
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
  if (!previous || previous.fast !== p.boost || previous.target.angleTo(p.commanded) > 0.002) {
    const directory = entries(p, error)
    p.pulse = {
      target: p.commanded.clone(),
      fast: p.boost,
      plan: directory.length ? search(p, directory, error) : null,
    }
  }
  const request = p.pulse
  if (!request.plan) return null
  let result
  for (let i = 0; i < 5; i++) {
    result = request.plan.next()
    if (result.done) break
  }
  if (!result.done) {
    p.manifold.close()
    return p.q.map(() => 0)
  }
  request.plan = null
  request.current = result.value
  return result.value?.step(p) || null
}
