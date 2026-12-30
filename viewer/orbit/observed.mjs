// Collect successful pure-body attempts from the real feedback pilot. Only
// joint travel is passed to the next solve. No body poses, velocities
// or valve commands from the original flight are copied to a candidate.
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { TurnMeasure } from './metrics.js'
import { dt, rad } from './mechanics.js'
import { Attitude } from './rotation.js'
import { turnAxes } from './mission.js'
const [file, key, dest, deg = '90', n = '16', fast = '0'] = process.argv.slice(2)
const src = JSON.parse(readFileSync(file)).vehicles[key]
const angle = Number(deg),
  count = Number(n)
const lengths = src.motors.inertia_kg_m2
if (!(count >= 3 && Number.isInteger(count))) throw Error('bad number of stages')
const out = []
for (const raw of turnAxes) {
  const axis = new Vector3(...raw).normalize()
  const target = new Attitude().setFromAxisAngle(axis, angle * rad)
  const p = new Pilot(src)
  p.setPure(true)
  const row = [{ q: p.q.slice(), s: 0 }]
  const moving = {
    target,
    local: new Vector3(),
    track: true,
    turning: true,
    continuous: true,
    boost: !!Number(fast),
  }
  const meter = new TurnMeasure(p, target)
  for (let i = 0; i < Math.round(60 / dt); i++) {
    p.step(moving)
    meter.sample(p)
    const prev = row.at(-1)
    const inc = Math.sqrt(
      p.q.reduce((s, x, j) => s + Math.sqrt(lengths[j]) * (x - prev.q[j]) ** 2, 0),
    )
    if (inc > 1e-8) row.push({ q: p.q.slice(), s: prev.s + inc })
    if (meter.first > 0 && p.counter - meter.first > 90) break
  }
  const check = meter.read(p)
  if (!check.within || row.length < 2) continue
  // Arc-length resampling keeps changes of direction while removing idle
  // solver time. The diagonal metric weights travel by sqrt(inertia).
  // The new problem uses equal-duration knots and an independent clock.
  const rates = []
  let pos = 0,
    prev = row[0].q
  for (let i = 1; i < count; i++) {
    const x = row.at(-1).s * (i / (count - 1))
    while (pos + 2 < row.length && row[pos + 1].s < x) pos++
    const a = row[pos],
      b = row[pos + 1]
    const t = (x - a.s) / (b.s - a.s)
    const q = a.q.map((v, j) => v + (b.q[j] - v) * t)
    rates.push(q.map((v, j) => v - prev[j]))
    prev = q
  }
  out.push({
    urdf: src.urdfHash,
    axis: axis.toArray(),
    angle,
    T: Math.min(25, check.settled_s),
    rates,
    original: check.settled_s,
  })
}
console.log(key, out.length)
writeFileSync(dest, JSON.stringify(out) + '\n')
