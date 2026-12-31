// Offline only. Retime a geometric guess, redistribute angular impulse,
// then refit the six-axis end conditions. The unpowered time law cannot
// be executed on a powered trajectory. Replay the final uniform command
// schedule at every selectable pace before it can enter the catalogue.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { Predictor } from './pulse_model.js'
import { retime } from './tempo.js'
import { Attitude } from './rotation.js'
import { rad, dt } from './mechanics.js'
import { project } from './range_guards.js'
import { validate } from './check_pulses.mjs'
import { finiteHorizon, freeHorizon } from './deviation.js'
import library from './pulses.json' with { type: 'json' }

const [file, key, output, part = '0', parts = '1'] = process.argv.slice(2)
// Each shard goes to <vehicle>-<part>.json in a working directory.
// To join: node refit_powered.mjs installed.json --merge out.json dir parts
if (key === '--merge') {
  const vehicles = JSON.parse(readFileSync(file)).vehicles
  for (const [name, data] of Object.entries(library)) {
    assert.equal(vehicles[name].urdfHash, data.urdf)
    assert.equal(vehicles[name].motors.generator_W, data.watts)
    const original = data.poses.filter((x) => !x.from)
    const active = original.filter((x) => x.impulse)
    if (!active.length) continue
    const found = new Map()
    let proposed = 0,
      passed = 0
    for (let i = 0; i < Number(parts); i++) {
      const result = JSON.parse(readFileSync(join(part, name + '-' + i + '.json')))
      assert.equal(result.urdf, data.urdf)
      const group = active.filter((_, j) => j % Number(parts) === i)
      assert.equal(result.trials, 3 * group.length)
      proposed += result.trials
      passed += result.valid
      for (const pose of result.poses) {
        const seed = group.find((x) => x.sample === pose.from)
        assert(seed && !found.has(pose.from) && pose.impulse > 0)
        assert.equal(pose.angle, seed.angle)
        assert.deepEqual(pose.axis, seed.axis)
        assert(pose.price[1][0] > 0 && pose.price[1][0] < seed.price[1][0])
        found.set(pose.from, pose)
      }
    }
    assert.equal(proposed, active.length * 3)
    data.poses = original.concat(active.flatMap((s) => found.get(s.sample) || []))
    assert.equal(new Set(data.poses.map((p) => p.sample)).size, data.poses.length)
    data.stats.retimed = { proposed, passed, retained: found.size }
    console.log(name, data.stats.retimed)
  }
  writeFileSync(output, JSON.stringify(library) + '\n')
  process.exit(0)
}
const src = JSON.parse(readFileSync(file)).vehicles[key]
const bank = library[key]
assert.equal(src.urdfHash, bank.urdf)
const model = new Predictor(src)

function guess(flow, n) {
  const calculation = retime(src, { points: flow.points, forces: [] })
  let result
  do result = calculation.next()
  while (!result.done)
  if (!result.value) return null
  const { slopes, points, time, profile } = result.value
  function curve(t) {
    const index = profile.findLastIndex((x) => x.time <= t)
    const cell = profile[index],
      d = t - cell.time
    const s =
      (index * points.length) / profile.length + (cell.speed + 0.5 * d * cell.acceleration) * d
    const i = Math.min(points.length - 1, Math.floor(s)),
      u = s - i
    return [
      s,
      points[i].map(
        (q, j) => q + (u - 0.5) * slopes[i][j] + 0.5 * u * u * (slopes[i + 1][j] - slopes[i][j]),
      ),
    ]
  }
  const forces = [],
    knots = []
  for (let i = 0; i < n; i++) {
    const [a, q] = curve((time * i) / n),
      [b, p] = curve((time * (i + 1)) / n)
    const via = curve((time * (i + 0.5)) / n)[1]
    knots.push(i === 0 ? q : i === n - 1 ? p : project(model.c, via, model.lo, model.hi))
    const f = flow.forces[0].map(() => 0)
    for (let j = 0; j < flow.forces.length; j++) {
      const fraction = (Math.max(0, Math.min(b, j + 1) - Math.max(a, j)) * n) / flow.forces.length
      if (fraction) for (let l = 0; l < f.length; l++) f[l] += fraction * flow.forces[j][l]
    }
    forces.push(f)
  }
  return { ...flow, forces, points: knots, trimVelocity: !!flow.transient }
}

function variant(seed, ratio) {
  const window = seed.window || finiteHorizon
  const target = new Attitude().setFromAxisAngle(new Vector3(...seed.axis), seed.angle * rad)
  const initial = guess(seed.flow, Math.round(seed.flow.points.length * ratio))
  if (!initial) return null
  const fit = model.fit(initial, target, { horizon: window })
  if (!fit) return null
  const { trace, flow, ticks } = fit
  if (!trace.impulse) return null
  const duration = ticks * flow.points.length * dt
  if (duration >= seed.price[1][0]) return null
  const check = flow.transient ? trace.checkpoints.slice(-1) : trace.checkpoints
  const coast = (horizon) =>
    Math.max(
      trace.peakX,
      ...check.map(([x, v, u]) =>
        x
          .clone()
          .addScaledVector(v, Math.max(2, horizon - u * duration) / duration)
          .length(),
      ),
    )
  const pose = {
    sample: seed.sample + '.pace' + ratio,
    from: seed.sample,
    angle: seed.angle,
    axis: seed.axis,
    window: seed.window,
    trial_s: seed.trial_s,
    ticks,
    flow,
    work: trace.work,
    excess: trace.excess,
    impulse: trace.impulse,
    peakV: trace.peakV,
    endV: flow.transient ? trace.checkpoints.at(-1)[1].length() : undefined,
    peakX: coast(finiteHorizon),
    freeX: coast(freeHorizon),
    price: {},
  }
  for (const pace of [1, 0.8, 0.6]) {
    const test = validate(src, pose, pace)
    if (!test.ok) return null
    pose.price[pace] = test.price
  }
  return pose
}

const poses = [],
  seeds = bank.poses.filter((x) => !x.from && x.impulse)
let trials = 0,
  valid = 0
for (const [i, seed] of seeds.entries()) {
  if (i % Number(parts) !== Number(part)) continue
  let best = null
  for (const ratio of [1, 1.5, 2]) {
    trials++
    const candidate = variant(seed, ratio)
    if (!candidate) continue
    valid++
    if (!best || candidate.price[1][0] < best.price[1][0]) best = candidate
  }
  if (best) poses.push(best)
}
writeFileSync(output, JSON.stringify({ urdf: src.urdfHash, trials, valid, poses }) + '\n')
console.log(key, part, trials, valid, poses.length)
