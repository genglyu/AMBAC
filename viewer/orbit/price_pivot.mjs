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
import { finiteHorizon } from './deviation.js'
import { dt, rad } from './mechanics.js'
import library from './pivots.json' with { type: 'json' }

const [input, action, dest, file] = process.argv.slice(2)
const src = JSON.parse(readFileSync(input)).vehicles.zeong
assert.equal(library.urdf, src.urdfHash)
const poses = [...library.poses, ...library.fixed]
assert.equal(new Set(poses.map((r) => r.trialSeed)).size, poses.length)

function check(axis, pose, quick) {
  const fixed = library.fixed.includes(pose)
  const p = new Pilot(src, !fixed)
  const target = new Attitude().setFromAxisAngle(new Vector3(...axis).normalize(), 30 * rad)
  const control = { target, local: new Vector3(), track: true, turning: true, boost: quick }
  p.commanded.copy(target)
  p.boost = quick
  p.pair = pivotChoice(p, logarithm(p.R, target), 0, true, pose)
  if (!p.pair) return null
  const m = new TurnMeasure(p, target)
  for (let i = 0; i < Math.round(finiteHorizon / dt); i++) {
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
  const prices = turnAxes.map((axis, i) => {
    const price = JSON.parse(readFileSync(join(dest, i + '.json')))
    assert.deepEqual(price.axis, axis)
    for (const poses of [library.poses, library.fixed])
      assert(poses.some((pose) => price.actions[pose.trialSeed]?.length))
    return price
  })
  writeFileSync(file, JSON.stringify({ ...library, prices }) + '\n')
} else {
  const axis = turnAxes[Number(action)]
  const actions = {}
  for (const pose of poses) {
    const accepted = [false, true].map((quick) => check(axis, pose, quick)).filter(Boolean)
    if (accepted.length) actions[pose.trialSeed] = accepted
  }
  console.log(axis, Object.keys(actions).length, Object.values(actions).flat().length)
  writeFileSync(dest, JSON.stringify({ axis, actions }) + '\n')
}
