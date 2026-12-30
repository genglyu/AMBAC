// Calibrate both preview policies independently. Store only scalar costs
// for a verified deployment, never a solved trajectory or a body attitude.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { pivotChoice } from './pivot.js'
import { Attitude, logarithm } from './rotation.js'
import { turnAxes } from './mission.js'
import { TurnMeasure } from './metrics.js'
import { finiteHorizon, freeHorizon } from './deviation.js'
import { dt, rad } from './mechanics.js'
import library from './pivots.json' with { type: 'json' }

const [input, action, dest, file] = process.argv.slice(2)
const src = JSON.parse(readFileSync(input)).vehicles.zeong
assert.equal(library.urdf, src.urdfHash)
const poses = [...library.poses, ...library.fixed]
assert.equal(new Set(poses.map((r) => r.trialSeed)).size, poses.length)

const cases = [finiteHorizon, freeHorizon].flatMap((window) =>
  [30, 60, 90].flatMap((angle) => turnAxes.map((axis) => ({ axis, angle, window }))),
)
function check({ axis, angle, window }, pose, quick) {
  const fixed = library.fixed.includes(pose)
  const p = new Pilot(src, !fixed)
  const target = new Attitude().setFromAxisAngle(new Vector3(...axis).normalize(), angle * rad)
  const control = {
    target,
    local: new Vector3(),
    track: true,
    turning: true,
    boost: quick,
    continuous: window === freeHorizon,
  }
  p.commanded.copy(target)
  p.boost = quick
  p.pair = pivotChoice(p, logarithm(p.R, target), 0, true, pose)
  if (!p.pair) return null
  const m = new TurnMeasure(p, target)
  for (let i = 0; i < Math.round(window / dt); i++) {
    p.step(control)
    assert.equal(p.pair?.pose, pose)
    m.sample(p)
  }
  if (fixed) assert.equal(p.power.positiveJ, 0)
  const row = m.read(p)
  if (!row.within) return null
  return [quick, row.settled_s, row.off_axis_deg, p.power.positiveJ, p.impulse]
}
if (action === 'book') {
  const prices = cases.map(({ axis, angle, window }, i) => {
    const price = JSON.parse(readFileSync(join(dest, i + '.json')))
    assert.deepEqual(price.axis, axis)
    assert.equal(price.angle, angle)
    assert.equal(price.window, window)
    if (window === freeHorizon || angle === 30) {
      for (const set of [library.poses, library.fixed])
        assert(set.some((pose) => price.actions[pose.trialSeed]?.length))
    }
    return price
  })
  writeFileSync(file, JSON.stringify({ ...library, prices }) + '\n')
} else {
  const { axis, angle, window } = cases[Number(action)]
  // Keep the uncorrected time / path / work / impulse beside each
  // independently measured motion. Estimate at the same initial state,
  // with no active deviation window or fitted residuals.
  const base = new Pilot(src)
  const target = new Attitude().setFromAxisAngle(new Vector3(...axis).normalize(), angle * rad)
  base.commanded.copy(target)
  const estimates = pivotChoice(base, logarithm(base.R, target), 0, true).ranking
  const forecasts = Object.fromEntries(
    estimates.map((c) => [c.sample, [c.duration_s, c.angle_deg, c.positive_J, c.impulse_Ns]]),
  )
  const actions = {}
  for (const pose of poses) {
    const accepted = [false, true]
      .map((quick) => check({ axis, angle, window }, pose, quick))
      .filter(Boolean)
    if (accepted.length) actions[pose.trialSeed] = accepted
  }
  console.log(axis, Object.keys(actions).length, Object.values(actions).flat().length)
  writeFileSync(dest, JSON.stringify({ axis, angle, window, actions, forecasts }) + '\n')
}
