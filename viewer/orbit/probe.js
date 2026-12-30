// Reuse the four symmetric wheel probes and the original fitted review prior.
// Each rehearsal and each observed flight uses the installed vehicle and
// physically separate controller/plant inertias. The probe is unarmed.
import { Vector3 } from 'three'
import { dt, rad } from './mechanics.js'
import { Attitude as Quaternion, logarithm } from './rotation.js'
import { Pilot } from './pilot.js'
import {
  Sweep,
  surveyTicks,
  altered,
  condition,
  generator,
  identify,
  impactRadius,
} from './survey.js'
import { studyTicks, ramps, trials, reference } from './response.js'
import { review, choose } from './review.js'

const V = (...a) => new Vector3(...a)
const Q = () => new Quaternion()
const origin = V()
export const probeVersion = 'ambac.orbit.survey.2'

// The legacy estimator accepts a *locked*, wheel-only experiment. Its arm
// hypothesis looks for a side suffix. Name only the arm channels that way
// in this projection. Never remove the hip, leg or a hull-mounted bell.
function calibration(src) {
  const arms = new Set()
  for (const side of ['l', 'r']) {
    let i = src.visual.joints.findIndex((j) => j.link === 'fore_' + side) + 1
    if (!i) throw Error('Missing forearm in sensor calibration')
    while (i) {
      arms.add(i)
      i = src.parent[i]
    }
  }
  const joints = src.visual.joints.map((j, i) =>
    arms.has(i + 1) ? j : { ...j, name: j.name + '_fixed' },
  )
  return { ...src, visual: { ...src.visual, joints }, moving: false, ports: [], installation: null }
}

export function changed(src, choice) {
  const m = altered(calibration(src), choice)
  const absentLinks = []
  if (m.removed)
    for (const [i, j] of m.visual.joints.entries()) {
      if (j.name.endsWith('_' + m.removed)) absentLinks.push(i + 1)
    }
  const loads = m.loads.map((load) => ({ ...load, radius: impactRadius }))
  return {
    ...m,
    absentLinks,
    loads,
    visual: src.visual,
    ports: src.ports,
    moving: src.moving,
    installation: src.installation,
  }
}
export function infer(src, rows) {
  return identify(calibration(src), rows)
}

function uncorrected(src, choice) {
  const kind = ['left', 'right'].includes(choice.kind) ? choice.kind : 'intact'
  return changed(src, { kind, kg: 0 })
}

class Run {
  constructor(model, controller, articulated, goal, ramp, sensor) {
    this.goal = goal
    this.ramp = ramp
    const p = (this.plant = new Pilot(model, articulated, { armed: false, controller }))
    // Preserve the small terminal motion of the final probe. Its four
    // counterstrokes leave the total world momentum at the initial zero.
    p.R.copy(sensor.R)
    p.w.copy(sensor.w)
    p.wheel.copy(sensor.h)
    this.command = { target: Q(), local: origin }
    this.start = null
    this.distance = 0
    this.angle = logarithm(p.R, goal).length() / rad
    this.spin = p.w.length() / rad
    p.turnError = this.angle * rad
  }
  step() {
    const p = this.plant
    const u = this.ramp ? Math.min(1, ((p.counter + 1) * dt) / this.ramp) : 1
    this.command.target.identity().slerp(this.goal, u * u * (3 - 2 * u))
    const q = p.q.slice()
    p.step(this.command)
    for (const [j, x] of p.q.entries()) this.distance += Math.abs(x - q[j])
    // Always measure against the final target, never the ramp's first point.
    this.angle = logarithm(p.R, this.goal).length() / rad
    this.spin = p.w.length() / rad
    p.turnError = this.angle * rad
    if (!Number.isFinite(this.angle + this.spin)) throw Error('Invalid trajectory')
    if (Math.max(this.angle, this.spin) > 0.5) this.start = null
    else this.start ??= p.counter
  }
  result() {
    const p = this.plant
    const within = this.start !== null && p.counter - this.start >= 0.5 / dt
    return {
      ramp: this.ramp,
      within,
      settled_s: within ? this.start * dt : null,
      angle: this.angle,
      spin: this.spin,
      reserve: 1 - p.wheelUse,
      impulse_Ns: p.impulse,
      drift_m: p.xyz.length(),
      speed_m_s: p.velocity.length(),
    }
  }
  sample() {
    const p = this.plant
    return {
      rotation_xyzw: p.R.toArray(),
      angle_deg: this.angle,
      spin_deg_s: this.spin,
      impulse_Ns: p.impulse,
      q_rad: p.q.slice(),
      wheel_Nms: p.wheel.toArray(),
      xyz_m: p.xyz.toArray(),
      v_m_s: p.velocity.toArray(),
      valve_N: p.manifold.ports.map((port) => port.force),
      axes: p.manifold.ports.map((port) => port.f.toArray()),
    }
  }
}

class Branch {
  constructor(key, actual, belief, goal, observation, proposals, deadline) {
    const candidates = proposals.filter((x) => x.within && x.settled_s <= deadline)
    candidates.sort((x, y) => x.impulse_Ns - y.impulse_Ns || x.settled_s - y.settled_s)
    this.key = key
    this.plan = { proposals, selected: candidates[0] || null }
    this.deadline = deadline
    if (!this.plan.selected) return
    this.run = new Run(
      actual,
      belief,
      key !== 'conventional',
      goal,
      this.plan.selected.ramp,
      observation,
    )
    this.plant = this.run.plant
  }
  outcome() {
    if (!this.run) return { ...this.plan, measured: null }
    const p = this.plant,
      m = this.run.result()
    return {
      ...this.plan,
      measured: {
        ...m,
        on_time: m.within && m.settled_s <= this.deadline,
        peak_N: p.manifold.peakForce,
        peak_wheel: p.peakWheel,
        travel_rad: this.run.distance,
        blocked_events: p.manifold.occluded,
        valve_Ns: [...p.manifold.delivered],
      },
    }
  }
}

// Suspend the planning loop periodically to keep the orbit camera and
// pause/leave controls responsive even during a multi-second rehearsal.
function* rehearse(plant, belief, active, goal, ramp, observation) {
  const run = new Run(plant, belief, active, goal, ramp, observation)
  for (let i = 1; i <= studyTicks; i++) {
    run.step()
    if (i % 16 === 0) yield
  }
  return run.result()
}

export class Probe {
  constructor(
    src,
    { seed, kind = 'random', axis = reference, angle = 30, deadline = 18 },
    network,
  ) {
    if (
      ![6, 10, 18].includes(deadline) ||
      !Number.isFinite(angle) ||
      angle < 10 ||
      angle > 60 ||
      axis.length !== 3 ||
      !axis.every(Number.isFinite) ||
      V(...axis).length() < 1e-6
    )
      throw Error('Invalid target')
    this.request = { seed, kind, axis, angle, deadline }
    this.src = src
    this.network = network
    this.goal = Q().setFromAxisAngle(V(...axis).normalize(), angle * rad)
    this.truth = condition(calibration(src), seed, kind)
    this.plant = changed(src, this.truth)
    this.sweep = new Sweep(this.plant, generator((seed ^ 0x171bc296) >>> 0))
    this.tick = 0
    this.selection = this.recheck = this.estimate = null
    this.trace = []
    this.branches = []
    this.proposals = 0
    this.planning = this.forecast()
  }
  get done() {
    return (
      this.tick >= studyTicks ||
      !!this.estimate?.reason ||
      (this.branches.length === trials.length && this.branches.every((b) => !b.run))
    )
  }
  *forecast() {
    const choice = this.estimate.choice
    const estimated = changed(this.src, choice)
    const nominal = uncorrected(this.src, choice)
    const observation = {
      R: this.sweep.R.clone(),
      w: this.sweep.w.clone(),
      h: this.sweep.h.clone(),
    }
    const branches = []
    for (const key of trials) {
      const belief = key === 'nominal' ? nominal : estimated
      const proposals = []
      for (const ramp of ramps) {
        proposals.push(
          yield* rehearse(belief, belief, key !== 'conventional', this.goal, ramp, observation),
        )
        this.proposals++
      }
      branches.push(
        new Branch(
          key,
          this.plant,
          belief,
          this.goal,
          observation,
          proposals,
          this.request.deadline,
        ),
      )
    }
    const options = branches.slice(0, 2).filter((b) => b.plan.selected)
    options.sort((a, b) => a.plan.selected.impulse_Ns - b.plan.selected.impulse_Ns)
    const baseline = options[0]?.key ?? null
    const proposals = Object.fromEntries(branches.map((b) => [b.key, b.plan.selected]))
    const q = review(this.network, this.src, this.request, choice, baseline, proposals)
    const check = q.ask
      ? yield* rehearse(estimated, nominal, true, this.goal, proposals.nominal.ramp, observation)
      : null
    this.recheck = { baseline, ...q, check }
    this.selection = q.ask ? choose(baseline, proposals, check, this.request.deadline) : baseline
    this.branches = branches
  }
  advance() {
    if (this.done) return
    if (this.sweep.n < surveyTicks) this.sweep.step()
    else if (!this.estimate) this.estimate = infer(this.src, this.sweep.rows)
    else if (!this.branches.length) this.planning.next()
    else {
      this.tick++
      for (const b of this.branches) b.run?.step()
      if (this.tick % 6 === 0)
        this.trace.push([this.tick, ...this.branches.map((b) => b.run?.sample() ?? null)])
    }
  }
  report() {
    if (!this.done) throw Error('Incomplete trial')
    return {
      version: probeVersion,
      vehicle: this.src.name,
      urdf: this.src.urdfHash,
      survey: this.src.survey,
      request: this.request,
      dt_s: dt,
      probe_ticks: this.sweep.n,
      ticks: this.tick,
      sensors: this.sweep.rows,
      estimate: this.estimate,
      selection: this.selection,
      branches: Object.fromEntries(this.branches.map((b) => [b.key, b.outcome()])),
      model: this.network.id,
      review: this.recheck,
      trace_20Hz: this.trace,
      valve_names: this.src.ports.map((p) => p.name),
      truth: {
        ...this.truth,
        total_kg: this.plant.mass,
        com: this.sweep.body.com.toArray(),
        absent_links: this.plant.absentLinks,
      },
      basis:
        'Unarmed installed vehicle. Four symmetric wheel probes. Tracking uses ideal attitude and joint observations. No terminal joint or wheel reset. A frozen prior can only request a new rehearsal.',
    }
  }
}
