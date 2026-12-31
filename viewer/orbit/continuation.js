// Change the destination of a moving, impulse-free stroke. Replay the
// untouched prefix while solving. A stale or late result is discarded.
import { Vector3 } from 'three'
import { Predictor } from './pulse_model.js'
import { dt, rad } from './mechanics.js'
import { increment, logarithm } from './rotation.js'
import { retime, schedule } from './tempo.js'
import { loss } from './loss.js'

// Integrate at the actual servo rate from the measured in-flight state.
// No clearance, torque or pointing check is inherited from the parent.
// A continuation has a moving prefix and a fixed terminal attitude.
// A braking stroke starts at rest and constrains only the thrust axis,
// so its caller needs the actual terminal attitude instead.
export function* checkProfile(p, solver, timed, goal = null, reference = p.R) {
  const { c, power, sweep, src } = solver
  const R = p.R.clone(),
    q = p.q.slice(),
    start = reference.clone(),
    axis = goal && logarithm(start, goal)
  const [lower, upper] = src.motors.urdf_bounds_rad
  const zero = new Vector3()
  let dq = p.dq.slice(),
    angle = 0
  const track = goal && p.sweep
  const begin = track ? track.current.tick : 0
  timed.seek(begin)
  const gate = []
  for (let k = begin + 1; k <= timed.length; k++) {
    const end = timed.rate(k)
    const a = end.map((v, j) => (v - dq[j]) / dt)
    c.pose(q, dq)
    power.setLimits(src, c)
    const tau = power.inverse.solve(c, c.spinFromMomentum(zero, dq), dq, a, [])
    if (!(power.evaluate(dq, end, tau, true) <= 1)) return null
    power.record(dq, end, dt)
    const v = end.map((x, j) => (x + dq[j]) * 0.5)
    const mid = q.map((x, j) => x + ((3 * dq[j] + end[j]) * dt) / 8)
    c.pose(mid, v)
    increment(R, c.spinFromMomentum(zero, v), dt)
    const moved = logarithm(start, R)
    if (axis && axis.lengthSq() > 0) {
      const u = Math.max(0, Math.min(1, moved.dot(axis) / axis.lengthSq()))
      moved.addScaledVector(axis, -u)
    }
    angle = Math.max(angle, moved.length() / rad)
    for (let j = 0; j < q.length; j++) {
      q[j] += v[j] * dt
      if (!(
        q[j] <= upper[j] + 1e-8 &&
        q[j] >= lower[j] - 1e-8 &&
        Math.abs(end[j]) <= power.maxRate[j] + 1e-8 &&
        Math.abs(a[j]) <= power.maxAccel[j] + 1e-8
      ))
        return null
    }
    dq = end
    if (track && k <= track.deadline) gate.push({ R: R.clone(), q: q.slice(), dq })
    if (sweep.contact(c.pose(q, dq))) return null
    if (k % 18 === 0) yield
  }
  if ((goal && !(R.angleTo(goal) < 0.3 * rad)) || dq.some((x) => x !== 0)) return null
  // Do not attach even a checked tail if the last few physical samples
  // changed while it was being rehearsed.
  const tick = track ? track.current.tick : 0
  if (tick > begin) {
    const expected = gate[tick - begin - 1]
    if (
      !expected ||
      expected.R.angleTo(p.R) > 1e-6 ||
      p.q.some(
        (x, j) => Math.abs(expected.q[j] - x) > 1e-8 || Math.abs(expected.dq[j] - p.dq[j]) > 1e-8,
      )
    )
      return null
  }
  return {
    R,
    q,
    angle,
    positive: power.positiveJ,
    seconds: (timed.length - begin) * dt,
    impulse: 0,
  }
}

export function* continuation(p, track, goal) {
  const current = track.current,
    seed = track.seed
  const split = current.timed.junction(track.deadline * dt)
  if (!split || split.fixed > seed.flow.points.length - 2) return null
  const target = track.start.clone().invert().multiply(goal)
  const flow = structuredClone(seed.flow)
  flow.fixed = split.fixed
  const solver = new Predictor(p.calibration)
  const n = solver.coordinates(flow).length
  const slopes = seed.slopes?.slice(-n)
  for (let j = 0; j < 6; j++) {
    const err = solver.trace(flow, 10, target)
    if (Math.hypot(...err.slice(0, 3)) < 0.0015) break
    if (j === 5) return null
    yield* solver.adjust(flow, target, err, j < 3 ? slopes : null)
    yield
  }
  const profile = yield* retime(p.calibration, flow, split)
  if (!profile) return null
  const timed = schedule(profile, track.choice.pace)
  if (timed.length * dt + 0.5 > p.deviation.active.horizon) return null
  const result = yield* checkProfile(p, solver, timed, goal)
  if (!result) return null
  const decision = {
    task: 'curve',
    sample: seed.sample,
    pace: track.choice.pace,
    source: 'forecast',
    path_s: result.seconds,
    refit: true,
    continuation: true,
    ...loss(p.calibration, p.chain.mass, result, p.boost),
  }
  return { flow, timed: schedule(profile, track.choice.pace), decision }
}
