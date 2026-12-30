// Verify a common powered-roll posture, including both signs, with the
// actual armament, flight servo and all late-stage clearance checks.
import { readFileSync, readdirSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { Equipped } from './equipment.js'
import { pathLimits } from './power.js'
import { rad } from './mechanics.js'
import { Attitude } from './rotation.js'
import { loss } from './loss.js'
import { record } from './check_exchange.mjs'

const [path, out, audit, ...folders] = process.argv.slice(2)
const exportPaths = out === 'preflight'
const paths = exportPaths ? null : JSON.parse(readFileSync(join(audit, 'audit.json')))
const fleet = JSON.parse(readFileSync(path)).vehicles
const V = (...a) => new Vector3(...a)
const norm = (a) => Math.max(...a.map(Math.abs))
const sum = (a) => a.reduce((s, v) => s + v, 0)
function check(r) {
  const src = fleet[r.key],
    p = new Pilot(src)
  const c = p.chain,
    e = p.manifold
  const fit = new Equipped(src)
  const frames = exportPaths ? [record(p)] : null
  const zero = { target: new Attitude(), local: V() }
  p.setPure(true)
  let peak = 0
  for (const q of r.path) {
    p.strokes.limits = pathLimits(src, fit, p.q, q)
    p.strokes.next = () => q
    const before = p.time
    while (norm(p.q.map((x, j) => x - q[j])) > 1e-9 || norm(p.dq) > 1e-7) {
      p.step(zero)
      if (frames) frames.push(record(p))
      if (p.time - before > 5 || p.power.violations) return
      peak = Math.max(peak, p.turnError / rad)
    }
  }
  p.setPure(false)
  const axis = V(...r.axis)
  const skew =
    axis
      .clone()
      .applyQuaternion(p.R)
      .angleTo(V(1, 0, 0)) / rad
  if (skew > 1.5 || p.time > 5.9) return
  for (const f of r.flows) for (let i = 0; i < f.length; i++) if (f[i] < 0.01) f[i] = 0
  e.position(c, r.servo, 5)
  e.position(c, r.servo, 5)
  for (const [i, flow] of r.flows.entries()) {
    if (!e.command(c, flow)) return
    e.sum(0)
    const spin = e.moment.clone().applyMatrix3(c.inverse)
    const a = e.net.clone().divideScalar(c.mass)
    if (
      spin.distanceTo(axis.clone().multiplyScalar(r.alpha * (i ? -1 : 1))) > 1e-6 ||
      a.distanceTo(axis.clone().multiplyScalar(r.acc)) > 1e-6
    )
      return
  }
  if (frames) writeFileSync(join(audit, r.sample + '.json'), JSON.stringify(frames))
  else if (Object.keys(paths[r.sample].collisions).length) return
  const seconds = Math.max(1 / r.acc, Math.sqrt((2 * 45 * rad) / r.alpha))
  const mean = 0.5 * (sum(r.flows[0]) + sum(r.flows[1]))
  const cost = loss(src, c.mass, {
    angle: peak,
    positive: p.power.positiveJ,
    impulse: seconds * mean,
    seconds: p.time + seconds,
    onset: p.time,
  })
  return { ...r, skew, time: p.time, peak, positive_J: p.power.positiveJ, cost: cost.score }
}
const library = {}
for (const key of ['rx78', 'zaku']) {
  const rows = folders.flatMap((dir) =>
    readdirSync(dir)
      .sort()
      .filter((f) => f.startsWith(key + '-') && f.endsWith('.json'))
      .flatMap((f) => JSON.parse(readFileSync(join(dir, f)))),
  )
  const verified = rows.map(check).filter(Boolean)
  if (exportPaths) continue
  const best = (score) => verified.reduce((a, b) => (score(a) < score(b) ? a : b))
  if (!verified.length) throw Error('没有可复现的组合姿势 ' + key)
  const mass = new Pilot(fleet[key]).chain.mass
  const selected = [
    ...new Set([
      best((r) => r.cost),
      ...[0, 1].map((i) =>
        best(
          (r) =>
            loss(fleet[key], mass, {
              angle: r.peak,
              positive: r.positive_J,
              impulse: sum(r.flows[i]) * Math.max(1 / r.acc, Math.sqrt((2 * 45 * rad) / r.alpha)),
              seconds: r.time + Math.max(1 / r.acc, Math.sqrt((2 * 45 * rad) / r.alpha)),
              onset: r.time,
            }).score,
        ),
      ),
      best((r) => r.acc * (r.time - 6)),
      best((r) => r.positive_J),
      ...[0, 1].map((i) =>
        best((r) => sum(r.flows[i]) * Math.max(1 / r.acc, Math.sqrt((2 * 45 * rad) / r.alpha))),
      ),
      best((r) => r.peak),
      best((r) => r.time),
      best((r) => r.time + Math.sqrt((2 * 45 * rad) / r.alpha)),
    ]),
  ]
  library[key] = { urdf: fleet[key].urdfHash, poses: selected }
  console.log(key, verified.length, rows.length)
  for (const r of selected)
    console.log(
      r.seed,
      r.depth,
      ...[r.skew, r.angle, r.time, r.alpha / rad, r.acc, r.cost].map((x) => x.toFixed(3)),
    )
}
if (!exportPaths) writeFileSync(out, JSON.stringify(library) + '\n')
