// Training-time ranking uses the actual integrator for each candidate.
// The foreground pilot must re-check motion, power, and plume clearance.
import { readFileSync, writeFileSync, readdirSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { dt, rad } from './mechanics.js'
import { Trim } from './translation.js'
import { profile } from './loss.js'
import { pathLimits } from './power.js'

const [input, key, out, ...folders] = process.argv.slice(2)
const src = JSON.parse(readFileSync(input)).vehicles[key]
const vectors = {
  W: [1, 0, 0],
  S: [-1, 0, 0],
  A: [0, 1, 0],
  D: [0, -1, 0],
  U: [0, 0, 1],
  N: [0, 0, -1],
}
const V = (...a) => new Vector3(...a)
const norm = (a) => Math.max(...a.map(Math.abs))
const records = []
function check(guess, pace) {
  const p = new Pilot(src),
    c = p.chain,
    e = p.manifold
  const world = V(...vectors[guess.code])
  const t = new Trim(p, p.R, guess.direction ? V(...guess.direction) : world, guess.stops).load(
    guess,
  )
  t.residual(true)
  t.test()
  t.residual(true)
  const viable = () => t.eval.along > 0.01 && t.eval.drift.length() < t.eval.along * 0.23
  if (t.eval.along <= 0) return
  if (!guess.partial) {
    if (t.eval.M.length() > t.eval.along * 4) return
    const it = t.balance(15, !guess.direction)
    while (!it.next().done) {}
  }
  if (!viable() || t.eval.M.length() > t.eval.along * 1e-6) return
  const cfg = {
    direction: t.world.toArray(),
    path: t.path,
    servo: t.valves.ports.map((b) => b.servo.toArray()),
    forces: t.f.map((x) => x * t.force),
  }
  let peak = 0,
    entry = 0
  const zero = { target: p.R.clone(), local: V() }
  p.setPure(true)
  for (const q of cfg.path) {
    p.strokes.limits = profile(pathLimits(p.calibration, t.chain, p.q, q), pace)
    p.strokes.next = () => q
    const begin = p.time
    while (norm(p.q.map((x, j) => x - q[j])) > 1e-9 || norm(p.dq) > 1e-7) {
      p.step(zero)
      if (p.time - begin > 4.5 / pace || p.power.violations) return
      peak = Math.max(peak, p.R.angleTo(zero.target) / rad)
    }
  }
  p.setPure(false)
  for (let i = 0; i < 300; i++) {
    e.position(c, cfg.servo, dt)
    if (
      e.ports.every(
        (b, i) => cfg.forces[i] < 1e-9 || (!b.blocked && b.servo.distanceTo(b.demand) < 1e-9),
      )
    ) {
      entry = (i + 1) * dt
      break
    }
  }
  if (!entry || !e.command(c, cfg.forces)) return
  e.sum(dt)
  const force = e.net.clone().applyQuaternion(p.R)
  const speed = force.dot(world) / c.mass
  const lateral = force.addScaledVector(world, -speed * c.mass).length() / c.mass
  const ratio = lateral / speed
  if (speed < 0.006 || ratio > 20 || e.moment.length() > 0.25) return
  const angle = zero.target.angleTo(p.R) / rad
  const time = Math.max(p.time + dt, entry)
  const full = Math.min(...e.ports.map((b) => (b.force > 1e-6 ? b.cap / b.force : Infinity)))
  e.command(
    c,
    e.ports.map((b) => b.force * full),
  )
  e.sum(dt)
  const gain = e.net.clone().applyQuaternion(p.R).dot(world) / c.mass
  return {
    pace,
    code: guess.code,
    seed: guess.trial,
    n: guess.stops,
    peak,
    angle,
    time,
    speed: gain,
    ratio,
    positive_J: p.power.positiveJ,
    total_N: e.total,
    valve_s: entry,
    estimate: guess.estimate,
    config: { ...cfg, forces: e.ports.map((b) => b.force) },
  }
}
for (const [i, dir] of folders.entries()) {
  for (const file of readdirSync(dir)
    .sort()
    .filter((name) => name.startsWith(key + '-') && name.endsWith('.json'))) {
    const rows = JSON.parse(readFileSync(join(dir, file)))
    for (const g of rows) {
      if (!(g.accel > 0.005) || g.drift > 5 || g.moment > 0.04) continue
      for (const pace of [1, 0.78, 0.58]) {
        const test = check(g, pace)
        if (test) records.push({ ...test, group: i })
      }
    }
    writeFileSync(out, JSON.stringify(records))
  }
}
console.log(key, records.length)
