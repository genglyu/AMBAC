// Time parameterisation of an unpowered geometric path from zero
// angular momentum. Uses the same free-base inverse dynamics as Pilot.
// A jet pulse or a nonzero initial momentum would break the scaling.
import { Vector3 } from 'three'
import { Power } from './power.js'
import { Equipped } from './equipment.js'
import { timing } from './pulse_model.js'
import { dt } from './mechanics.js'

const subdivisions = 8
const step = 1 / subdivisions
const reserve = 0.94
const zero = () => new Vector3()

// The path is piecewise quadratic with a continuous tangent. The stored
// points are control points, not equally spaced samples of the pose.
function position(points, slopes, i, u) {
  return points[i].map(
    (q, j) => q + (u - 0.5) * slopes[i][j] + 0.5 * u * u * (slopes[i + 1][j] - slopes[i][j]),
  )
}

// Write y = (ds/dt)^2 and a = d²s/dt². For zero external wrench,
// joint acceleration = q' a + q'' y and torque = inertia a + bias y.
function sample(src, chain, power, points, slopes, i, u) {
  const curvature = slopes[i].map((v, j) => slopes[i + 1][j] - v)
  const tangent = slopes[i].map((v, j) => v + u * curvature[j])
  const q = position(points, slopes, i, u)
  chain.pose(q, tangent)
  power.setLimits(src, chain)
  const spin = chain.spinFromMomentum(zero(), tangent)
  const inertia = power.inverse.solve(chain, zero(), slopes[0], tangent, []).slice()
  const bias = power.inverse.solve(chain, spin, tangent, curvature, []).slice()
  const cap = Math.min(500, ...tangent.map((x, j) => (x ? (power.maxRate[j] / x) ** 2 : Infinity)))
  return { tangent, curvature, inertia, bias, cap, limits: power.maxAccel.slice() }
}

function coefficients({ curvature, tangent, inertia, bias, limits }, offset) {
  // At the far end of a cell y has increased by 2 Δs a.
  return {
    curvature,
    limits,
    acceleration: tangent.map((x, j) => x + offset * curvature[j]),
    drive: tangent.map((x, j) => x * (inertia[j] + offset * bias[j])),
    load: tangent.map((x, j) => x * bias[j]),
  }
}

// Intersect the admissible path accelerations for this cell. A bound on
// positive power includes all motoring joints. Braking earns no credit.
function reach(spec, cell, y, next, guard = 0) {
  let lo = -y / (2 * step),
    hi = (next - y) / (2 * step)
  const speed = Math.sqrt(Math.max(1e-8, y, guard))
  function limit(a, b) {
    if (a > 1e-12) hi = Math.min(hi, b / a)
    else if (a < -1e-12) lo = Math.max(lo, b / a)
    else if (b < -1e-8) hi = -Infinity
  }
  for (const { curvature, limits, acceleration, drive, load } of cell.ends) {
    for (let j = 0; j < drive.length; j++) {
      limit(acceleration[j], limits[j] - curvature[j] * y)
      limit(-acceleration[j], limits[j] + curvature[j] * y)
      limit(drive[j], spec.joint_W / speed - load[j] * y)
    }
  }
  // The sum of positive parts is convex and piecewise linear in a.
  // Cut the active line at either endpoint until both meet the budget.
  const cap = spec.combined_W / speed
  for (let pass = 0; pass <= 2 * cell.ends[0].drive.length + 2 && hi >= lo - 1e-8; pass++) {
    let feasible = true
    for (const { drive, load } of cell.ends) {
      let constant = 0,
        slope = 0
      for (let j = 0; j < drive.length; j++)
        if (drive[j] * hi + load[j] * y > 0) {
          constant += load[j] * y
          slope += drive[j]
        }
      if (slope * hi + constant <= cap + 1e-5) continue
      if (slope < 1e-9) return -Infinity
      hi = (cap - constant) / slope
      feasible = false
    }
    if (feasible) return Math.max(0, y + 2 * step * hi)
  }
  return -Infinity
}

// A backward pass computes the squared speeds from which the terminal
// rest is reachable. The forward pass spends only that braking reserve.
// Split the work into deterministic batches for the browser scheduler.
export function* retime(src, flow, join = null) {
  if (flow.forces.some((row) => row.some((x) => x !== 0)) || flow.locked) return null
  const { points } = flow
  const chain = new Equipped(src).pose(points[0])
  const power = new Power(src, chain)
  const slopes = timing(points),
    cells = []
  for (let i = 0; i < points.length; i++) {
    let start = sample(src, chain, power, points, slopes, i, 0)
    for (let j = 0; j < subdivisions; j++) {
      const end = sample(src, chain, power, points, slopes, i, (j + 1) * step)
      const ends = [coefficients(start, 0), coefficients(end, 2 * step)]
      cells.push({ ends, cap: start.cap })
      start = end
    }
    if (i % 3 === 2) yield
  }
  let next = 0
  for (let i = cells.length - 1; i >= 0; i--) {
    const cell = cells[i]
    let lo = 0,
      hi = cell.cap
    cell.to = next
    for (let j = 0; j < 19; j++) {
      const y = (lo + hi) / 2
      if (reach(src.motors, cell, y, next) >= 0) lo = y
      else hi = y
    }
    next = lo
    if (i % 40 === 39) yield
  }
  const profile = join?.prefix.slice() || []
  const first = profile.length
  let y = join ? join.speed ** 2 : 0,
    time = join?.time || 0,
    work = 0
  if (join && y > cells[first - 1].to + 1e-7) return null
  for (const [i, cell] of cells.entries()) {
    if (i < first) continue
    let end = reach(src.motors, cell, y, cell.to)
    if (end > y) {
      const adjusted = reach(src.motors, cell, y, cell.to, end)
      if (adjusted >= 0) end = adjusted
    }
    if (!Number.isFinite(end) || end + y < 1e-10) return null
    const speed = Math.sqrt(y),
      exit = Math.sqrt(end),
      duration = (2 * step) / (speed + exit)
    const acceleration = (exit - speed) / duration
    profile.push({ time, speed, acceleration })
    for (const { drive, load } of cell.ends)
      for (let j = 0; j < drive.length; j++)
        work += Math.max(0, drive[j] * acceleration + load[j] * y) * step * 0.5
    time += duration
    y = end
    if (i % 80 === 79) yield
  }
  return { profile, slopes, time, work, points, joined: !!join }
}

export function schedule({ profile, slopes, time, work, points, joined }, pace = 1) {
  const ticks = Math.ceil(time / (dt * reserve * pace))
  // A continuation must keep the prefix at exactly the same physical
  // times. Round only the final sample, where the path speed is zero.
  const scale = joined ? reserve * pace : time / (ticks * dt)
  function junction(after) {
    const i = profile.findIndex((c) => c.time >= after * scale)
    if (i <= 0) return null
    const ratio = scale / (reserve * pace)
    return {
      fixed: Math.ceil(i * step) + 1,
      prefix: profile.slice(0, i).map((c) => ({
        time: c.time / ratio,
        speed: c.speed * ratio,
        acceleration: c.acceleration * ratio * ratio,
      })),
      time: profile[i].time / ratio,
      speed: profile[i].speed * ratio,
    }
  }
  let index = 0,
    previous = points[0]
  function poseAt(k) {
    const t = joined ? Math.min(k * dt * scale, time) : (k * time) / ticks
    while (index < profile.length - 1 && t >= profile[index + 1].time) index++
    const cell = profile[index]
    const elapsed = t - cell.time
    const s = index * step + (cell.speed + 0.5 * elapsed * cell.acceleration) * elapsed
    const i = Math.min(points.length - 1, Math.floor(s))
    return position(points, slopes, i, Math.min(1, s - i))
  }
  function rate(k) {
    if (k > ticks) return slopes[0].slice()
    const q = poseAt(k)
    // Average path velocity over a full tick. Trapezoidal integration
    // then places each joint at the midpoint of two admissible poses,
    // and the extra zero-speed tick ends exactly at the intended pose.
    const delta = q.map((a, j) => (a - previous[j]) / dt)
    previous = q
    return delta
  }
  return {
    length: ticks + 1,
    rate,
    positive: work * scale ** 2,
    junction,
    seek(k) {
      index = 0
      previous = poseAt(k)
    },
  }
}
