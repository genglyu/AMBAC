// A matched flight at fixed observation horizon, distinct from the return-to-rest
// experiments in MuJoCo. Here the wheel speeds and final joint angles may change.
import { Quaternion, Vector3 } from 'three'
import { Chain, dt, Flight, logarithm, increment, clamp, rad } from './mechanics.js'
import { Manifold } from './valves.js'
import { Sweep, surveyTicks, generator, condition, altered, identify } from './survey.js'

const V = (...a) => new Vector3(...a)
const duration = 18
export const studyTicks = Math.round(duration / dt)
export const ramps = [0, 6, 12]
export const trials = ['conventional', 'active', 'nominal']
export const names = { conventional: '锁定关节', active: '辨识协同', nominal: '未校正质量' }
export const reference = [-1, 1, 1]

function errors(R, w, goal) {
  const angle = logarithm(R, goal).length() / rad
  const spin = w.length() / rad
  if (!Number.isFinite(angle + spin)) throw Error('Invalid flight')
  return { angle, spin }
}
const saturation = (wheel, src) =>
  Math.max(...wheel.toArray().map((v, i) => Math.abs(v) / src.wheel[i]))
const issue = (goal, time, ramp) => {
  if (!ramp) return goal
  const u = clamp(time / ramp, 0, 1)
  return new Quaternion().slerp(goal, u * u * (3 - 2 * u))
}

// Reconstruct body angular momentum from measured pose and rates on the
// ESTIMATED model. Neither external angular impulse nor COM truth is a sensor.
class Tracker {
  constructor(belief, articulated, goal, ramp) {
    this.p = new Flight(belief, articulated)
    this.goal = goal
    this.ramp = ramp
  }
  act({ R, w, q, dq, wheel }, at) {
    const p = this.p
    p.q = q.slice()
    p.dq = dq.slice()
    p.R.copy(R)
    p.w.copy(w)
    p.wheel.copy(wheel)
    const chain = p.chain.pose(q)
    p.H.copy(w).applyMatrix3(chain.locked).add(wheel)
    for (const [i, v] of dq.entries()) p.H.addScaledVector(chain.parts[i + 1].H, v)
    p.H.applyQuaternion(p.R)
    p.step({ local: V(), target: issue(this.goal, at, this.ramp) })
    return { dq: p.dq.slice(), wheel: p.wheel.clone(), ports: p.manifold.ports.map((x) => x.force) }
  }
}

const sensor = (p) => ({
  R: p.R.clone(),
  w: p.w.clone(),
  q: p.q.slice(),
  dq: p.dq.slice(),
  wheel: p.wheel.clone(),
})
const initial = (model, scan) => ({
  R: scan.R.clone(),
  w: scan.w.clone(),
  q: model.q0.slice(),
  dq: model.q0.map(() => 0),
  wheel: scan.h.clone(),
})
// Reapply only the actuator requests. The true body recomputes lever arms,
// impulse and attitude from its own mass distribution. No controller state
// is copied to the true body.
export class Subject {
  constructor(src, observed) {
    this.src = src
    Object.assign(this, sensor(observed))
    this.chain = new Chain(src).pose(this.q)
    this.H = V()
    this.velocity = V()
    this.xyz = V()
    this.time = 0
    this.turnError = 0
    this.attitudeNs = 0
    this.manifold = new Manifold(src)
    this.manifold.geometry(this.chain)
    this.peak = 0
    this.peakWheel = 0
    this.jointDistance = 0
    this.rateCommand = 0
  }
  execute({ dq, wheel, ports }) {
    const { src, R, H, w, q, chain, manifold } = this
    if (
      dq.length !== q.length ||
      ports.length !== src.ports.length ||
      ![...dq, ...ports, ...wheel.toArray()].every(Number.isFinite)
    )
      throw Error('Invalid actuator request')
    for (let i = 0; i < 3; i++) {
      if (
        Math.abs(wheel.getComponent(i)) > src.wheel[i] + 1e-7 ||
        Math.abs(wheel.getComponent(i) - this.wheel.getComponent(i)) >
          src.wheelTorque[i] * dt + 1e-7
      )
        throw Error('Wheel boundary')
    }
    const vm = dq.map((v, i) => {
      if (
        Math.abs(v) > src.maxRate[i] + 1e-7 ||
        Math.abs(v - this.dq[i]) > src.maxAccel[i] * dt + 1e-7
      )
        throw Error('Rate boundary')
      return 0.5 * (v + this.dq[i])
    })
    manifold.geometry(chain)
    const impulse = V(),
      force = V()
    let total = 0,
      aux = 0
    for (const [j, f] of ports.entries()) {
      const port = manifold.ports[j]
      if (f < 0 || f > port.cap * 1.000001) throw Error('Valve boundary')
      port.force = f
      total += f
      if (port.aux) aux += f
      impulse.addScaledVector(port.arm, dt * f)
      force.addScaledVector(port.f, f)
    }
    this.peak = Math.max(this.peak, force.length())
    if (total > src.supply || aux > src.manifold || this.peak > 2e-6)
      throw Error('Invalid flight wrench')
    this.attitudeNs += dt * total
    this.peakWheel = Math.max(this.peakWheel, saturation(wheel, src))
    const middle = increment(R.clone(), w, 0.5 * dt)
    impulse.applyQuaternion(middle)
    const inner = H.clone().addScaledVector(impulse, 0.5).applyQuaternion(middle.clone().invert())
    chain.pose(q.map((v, i) => v + 0.5 * dt * vm[i]))
    const mid = chain.omega(inner, this.wheel.clone().lerp(wheel, 0.5), vm)
    increment(R, mid, dt)
    H.add(impulse)
    this.wheel.copy(wheel)
    for (let i = 0; i < q.length; i++) {
      q[i] += dt * vm[i]
      this.jointDistance += dt * Math.abs(vm[i])
      if (q[i] < src.bounds[0][i] - 1e-7 || q[i] > src.bounds[1][i] + 1e-7)
        throw Error('Joint outside range')
    }
    this.dq = dq
    chain.pose(q)
    this.w.copy(chain.omega(H.clone().applyQuaternion(R.clone().invert()), wheel, dq))
    this.time += dt
  }
}

class Record {
  constructor(goal, ramp) {
    this.goal = goal
    this.ramp = ramp
    this.start = null
    this.n = 0
  }
  add(p) {
    this.n++
    const { angle, spin } = errors(p.R, p.w, this.goal)
    if (Math.max(angle, spin) > 0.5) this.start = null
    else if (this.start === null) this.start = this.n
    p.turnError = angle * rad
  }
  result(p) {
    const valid = this.start !== null && this.n - this.start >= 0.5 / dt
    return {
      ramp: this.ramp,
      within: valid,
      settled_s: valid ? this.start * dt : null,
      impulse_Ns: p.attitudeNs,
      reserve: 1 - saturation(p.wheel, p.src),
      ...errors(p.R, p.w, this.goal),
    }
  }
}

function forecast(model, articulated, goal, ramp, observation) {
  const p = new Flight(model, articulated)
  p.R.copy(observation.R)
  p.w.copy(observation.w)
  p.wheel.copy(observation.wheel)
  const recorder = new Record(goal, ramp)
  const local = V()
  for (let i = 0; i < studyTicks; i++) {
    p.step({ local, target: issue(goal, (i + 1) * dt, ramp) })
    recorder.add(p)
  }
  return recorder.result(p)
}

export function plan(belief, articulated, goal, observation, deadline) {
  const proposals = ramps.map((ramp) => forecast(belief, articulated, goal, ramp, observation))
  const valid = proposals.filter((p) => p.within && p.settled_s <= deadline)
  valid.sort((a, b) => a.impulse_Ns - b.impulse_Ns || a.settled_s - b.settled_s)
  return { proposals, selected: valid[0] || null }
}

function controllerModel(src, choice, key) {
  if (key !== 'nominal') return altered(src, choice)
  // Match the detected available DOFs even for the nominal-mass baseline.
  const kind = ['left', 'right'].includes(choice.kind) ? choice.kind : 'intact'
  return altered(src, { kind, kg: 0 })
}

export class PathTrial {
  constructor(plant, belief, key, goal, observation, deadline) {
    const articulated = key !== 'conventional'
    this.key = key
    this.plan = plan(belief, articulated, goal, observation, deadline)
    this.deadline = deadline
    this.plant = new Subject(plant, observation)
    if (!this.plan.selected) return
    const ramp = this.plan.selected.ramp
    this.servo = new Tracker(belief, articulated, goal, ramp)
    this.record = new Record(goal, ramp)
  }
  step(i) {
    if (!this.servo) return
    const action = this.servo.act(sensor(this.plant), i * dt)
    this.plant.execute(action)
    this.record.add(this.plant)
  }
  outcome() {
    const result = this.record?.result(this.plant)
    return {
      ...this.plan,
      measured: this.record
        ? {
            ...result,
            on_time: result.within && result.settled_s <= this.deadline,
            peak_N: this.plant.peak,
            peak_wheel: this.plant.peakWheel,
            travel_rad: this.plant.jointDistance,
            failed_allocations: this.servo.p.manifold.misses,
          }
        : null,
    }
  }
}

export class Challenge {
  constructor(src, { seed, kind = 'random', axis = reference, angle = 30, deadline = 18 }) {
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
    this.goal = new Quaternion().setFromAxisAngle(V(...axis).normalize(), angle * rad)
    this.truth = condition(src, seed, kind)
    this.plant = altered(src, this.truth)
    this.sweep = new Sweep(this.plant, generator((seed ^ 0x171bc296) >>> 0))
    this.tick = 0
    this.selection = null
    this.trace = []
    this.branches = []
    this.estimate = null
  }
  get done() {
    return (
      this.tick >= studyTicks ||
      !!this.estimate?.reason ||
      (this.branches.length === trials.length && this.branches.every((p) => !p.plan.selected))
    )
  }
  advance() {
    if (this.done) return
    if (this.sweep.n < surveyTicks) {
      this.sweep.step()
    } else if (!this.estimate) {
      this.estimate = identify(this.src, this.sweep.rows)
    } else if (this.branches.length < trials.length) {
      const key = trials[this.branches.length]
      const belief = controllerModel(this.src, this.estimate.choice, key)
      const observed = initial(this.src, this.sweep)
      this.branches.push(
        new PathTrial(this.plant, belief, key, this.goal, observed, this.request.deadline),
      )
      if (this.branches.length === trials.length) {
        const options = this.branches.slice(0, 2).filter((b) => b.plan.selected)
        options.sort((a, b) => a.plan.selected.impulse_Ns - b.plan.selected.impulse_Ns)
        this.selection = options[0]?.key ?? null
      }
    } else {
      this.tick++
      for (const branch of this.branches) branch.step(this.tick)
      if (this.tick % 6 === 0)
        this.trace.push([
          this.tick,
          ...this.branches.map((b) =>
            b.record
              ? {
                  rotation_xyzw: b.plant.R.toArray(),
                  angle_deg: b.plant.turnError / rad,
                  spin_deg_s: b.plant.w.length() / rad,
                  impulse_Ns: b.plant.attitudeNs,
                  q_rad: b.plant.q.slice(),
                  wheel_Nms: b.plant.wheel.toArray(),
                }
              : null,
          ),
        ])
    }
  }
  report() {
    if (!this.done) throw Error('Incomplete trial')
    return {
      version: 'ambac.orbit.survey.1',
      vehicle: this.src.name,
      request: this.request,
      dt_s: dt,
      probe_ticks: this.sweep.n,
      ticks: this.tick,
      sensors: this.sweep.rows,
      estimate: this.estimate,
      selection: this.selection,
      branches: Object.fromEntries(this.branches.map((b) => [b.key, b.outcome()])),
      trace_20Hz: this.trace,
      truth: {
        ...this.truth,
        total_kg: this.plant.mass,
        com: new Chain(this.plant).pose(this.src.q0).com.toArray(),
      },
      basis:
        'Zero initial angular momentum. 4 wheel probes. Ideal measured joint and body state during tracking. No terminal joint or wheel reset.',
    }
  }
}

// Rehearse a nominal-mass controller on an independently estimated plant.
// Only public requests, the fitted model and proposed clock cross this boundary.
export function confirm(src, estimate, target, observation, selected) {
  const predicted = altered(src, estimate)
  const plant = new Subject(predicted, observation)
  const servo = new Tracker(controllerModel(src, estimate, 'nominal'), true, target, selected.ramp)
  const record = new Record(target, selected.ramp)
  for (let i = 1; i <= studyTicks; i++) {
    plant.execute(servo.act(sensor(plant), i * dt))
    record.add(plant)
  }
  return record.result(plant)
}

export { initial }
