// Offline screening of trained turn primitives with the exported geometry.
// Save actuator commands and predicted costs only, never body state updates.
import { readFileSync, writeFileSync, readdirSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { Predictor } from './pulse_model.js'
import { Attitude } from './rotation.js'
import { dt, rad } from './mechanics.js'
import { finiteHorizon, freeHorizon } from './deviation.js'
import { validate } from './check_pulses.mjs'

const [model, key, dest, ...dirs] = process.argv.slice(2)
const src = JSON.parse(readFileSync(model)).vehicles[key],
  solver = new Predictor(src)
const stats = {}
const poses = []
for (const folder of dirs) {
  const files = readdirSync(folder)
    .filter((s) => s.startsWith(key + '-') && s.endsWith('.json'))
    .sort()
  for (const file of files) {
    const m = file.split('-')[1]
    const trials = JSON.parse(readFileSync(join(folder, file)))
    const stat = (stats[m] ??= { proposed: 0, passed: 0 })
    for (const t of trials) {
      if (t.urdf !== src.urdfHash) throw Error('机体不匹配')
      stat.proposed++
      const target = new Attitude().setFromAxisAngle(new Vector3(...t.axis), t.angle * rad)
      const tested = solver.fit(solver.from(t), target, {
        horizon: t.long ? freeHorizon : finiteHorizon,
      })
      if (!tested) continue
      const { flow, ticks, trace } = tested
      const { work, excess, impulse, peakV, peakX } = trace
      const duration = ticks * flow.points.length * dt
      const check = flow.transient ? trace.checkpoints.slice(-1) : trace.checkpoints
      const coast = (horizon) =>
        Math.max(
          peakX,
          ...check.map(([x, v, u]) =>
            x
              .clone()
              .addScaledVector(v, Math.max(2, horizon - u * duration) / duration)
              .length(),
          ),
        )
      const endV = flow.transient ? trace.checkpoints.at(-1)[1].length() : undefined
      const sample = [key, t.angle, m, t.seed].join('-')
      if (poses.some((r) => r.sample === sample)) throw Error(sample)
      if (!impulse) flow.servo = null
      const pose = {
        sample,
        ...(t.trial_s > 0 ? { trial_s: t.trial_s } : {}),
        angle: t.angle,
        ...(t.long ? { window: freeHorizon } : {}),
        axis: t.axis,
        ticks,
        flow,
        work,
        excess,
        impulse,
        peakV,
        endV,
        peakX: coast(finiteHorizon),
        freeX: coast(freeHorizon),
        slopes: solver.slopes(t.long && impulse ? { ...flow, trimVelocity: true } : flow, target),
        price: {},
      }
      // The last control tick and the first tick of the final quiet
      // interval need not coincide. Meter each pace independently.
      let passed = true
      for (const pace of [1, 0.8, 0.6]) {
        const r = validate(src, pose, pace)
        if (!r.ok) {
          if (!t.long) throw Error('Rejected by installed flight: ' + sample + ' at ' + pace)
          console.log('recheck failed', sample, pace, JSON.stringify(r))
          passed = false
          break
        }
        pose.price[pace] = r.price
      }
      if (!passed) continue
      poses.push(pose)
      stat.passed++
    }
  }
}
console.log(key, stats)
writeFileSync(
  dest,
  JSON.stringify({ urdf: src.urdfHash, watts: src.motors.generator_W, stats, poses }) + '\n',
)
