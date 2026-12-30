// Match the two signs and the pure-stroke timings on the same equipped
// installation. These are warm starts, never a table of applied forces.
import { readFileSync as read, writeFileSync, readdirSync } from 'node:fs'
import { join } from 'node:path'
const [path, folder, calibration, out, stationary] = process.argv.slice(2)
const src = JSON.parse(read(path)).vehicles.zeong
function data(dir, prefix = '') {
  return readdirSync(dir)
    .sort()
    .filter((name) => name.startsWith(prefix) && name.endsWith('.json'))
    .map((name) => JSON.parse(read(join(dir, name))))
}
function bestPoses(dir) {
  const candidates = data(dir)
  const poses = new Map()
  for (let i = 0; i < 26; i++) {
    const best = candidates
      .map((a) => a[i])
      .filter(Boolean)
      .sort((x, y) => x.score - y.score)[0]
    const { q, servo, a, trialSeed } = best
    poses.set(trialSeed, { q, servo, a, trialSeed })
  }
  return [...poses.values()]
}
const poses = bestPoses(folder),
  fixed = bestPoses(stationary)
const reference = data(calibration, 'zeong-').map((r) => {
  if (r.urdf !== src.urdfHash || r.trials.length !== 26) throw Error('基线不匹配')
  const rows = r.trials.map((t) => [t.axis, t.settled_s, t.positive_J, t.off_axis_deg])
  return { mode: r.mode, degrees: r.degrees, rows }
})
writeFileSync(out, JSON.stringify({ urdf: src.urdfHash, poses, fixed, reference }) + '\n')
console.log(poses.length, fixed.length, reference.length)
