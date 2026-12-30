// Search for a fixed posture which has thrust margins for both signs
// of arbitrary body moments without applying any net force.
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { authority } from './wrench.js'
import { Engines } from './engines.js'
import { Equipped } from './equipment.js'
import { rad } from './mechanics.js'
import { Rehearsal } from './stroke.js'
import { Attitude, logarithm } from './rotation.js'
import { pathEstimate } from './power.js'

const [path, out, attempts = '3000', offset = '0', key = 'zeong', fixed] = process.argv.slice(2)
const src = JSON.parse(readFileSync(path)).vehicles[key]
const c = new Equipped(src).pose(src.q0),
  e = new Engines(src)
const V = (...a) => new Vector3(...a)
let seed = Number(offset) + 915791
const random = () => (seed = (Math.imul(1664525, seed) + 1013904223) >>> 0) / 4294967296
const between = (a, b) => a + (b - a) * random()
const goals = []
for (let i = -1; i <= 1; i++)
  for (let j = -1; j <= 1; j++)
    for (let k = -1; k <= 1; k++) {
      if (i || j || k) goals.push(new Attitude().setFromAxisAngle(V(i, j, k).normalize(), 30 * rad))
    }
const flight = new Rehearsal(
  { model: c, calibration: src, counter: 0, q: src.q0, R: new Attitude() },
  new Attitude(),
)
const records = []
for (let t = 0; t < Number(attempts); t++) {
  const trialSeed = seed
  const l = between(2, 60),
    angle = between(8, 45),
    offset = between(-8, 8)
  let q = (
    t % 4 === 0
      ? [-l + offset, angle, l, -l + offset, angle, l]
      : [
          between(-51, 25),
          between(-1, 74),
          between(0, 61),
          between(-51, 25),
          between(-1, 74),
          between(0, 61),
        ]
  ).map((x) => x * rad)
  if (t % 5 === 1 && records.length === 26) {
    const source = records[t % 26]
    q = source.q.map((x, j) =>
      Math.min(src.bounds[1][j], Math.max(src.bounds[0][j], x + rad * between(-8, 8))),
    )
  }
  if (fixed) q = src.q0.slice()
  c.pose(q)
  const servo = e.ports.map((b) => {
    const phi = between(-Math.PI, Math.PI),
      z = b.limit * between(0.4, 0.999)
    if (b.drive === 'pitch') return [between(-15, b.pitchMax) * rad, 0]
    if (b.drive === 'hand') return [0, 0]
    return [z * Math.cos(phi), z * Math.sin(phi)]
  })
  e.position(c, servo, 5)
  for (const [i, b] of e.ports.entries()) {
    if (b.drive !== 'hand') continue
    let opt = -Infinity
    for (let k = 0; k < 14; k++) {
      const phi = between(-Math.PI, Math.PI),
        z = k ? b.limit * between(0.1, 0.99) : 0
      const x = z * Math.cos(phi),
        y = z * Math.sin(phi)
      b.slew({ x, y }, 3)
      b.geometry(c)
      if (e.clearance.blocker(b, c)) continue
      const score = -b.f.z + 0.4 * random() - 0.3 * Math.abs(b.f.x)
      if (score > opt) {
        servo[i] = [x, y]
        opt = score
      }
    }
  }
  if (records.length === 26 && t % 5 === 1) {
    const s = records[t % 26]
    for (const [i, b] of e.ports.entries()) if (random() < 0.65) servo[i] = s.servo[i]
  }
  e.position(c, servo, 5)
  const pulses = []
  for (const j of [0, 1, 2])
    for (const side of [1, -1]) {
      const pulse = authority(e, c, V().setComponent(j, side))
      if (pulse) pulses.push({ ...pulse, j, side })
    }
  if (pulses.length !== 6) continue
  const a = pulses.map((x) => x.alpha / rad)
  if (pulses.some((p) => p.alpha < 0.001)) continue
  const travel = Math.max(...q.map((x, j) => Math.abs(x - src.q0[j])))
  const R = flight.move(new Attitude(), src.q0, q, 7)
  const m = pathEstimate(src, flight.chain, src.q0, [q])
  const slew = Math.max(...e.ports.map((b) => (b.speed ? b.servo.length() / (b.speed * rad) : 0)))
  for (const [i, goal] of goals.entries()) {
    const d = logarithm(R, goal)
    const alpha = (sign) =>
      1 / d.toArray().reduce((s, x, j) => s + Math.abs(x) / a[2 * j + Number(sign * x < 0)], 0)
    const approx = Math.sqrt(((1 / alpha(1) + 1 / alpha(-1)) * 2) / rad)
    if (records[i] && approx > records[i].score * 1.65) continue
    const left = authority(e, c, d.clone().normalize())
    const right = authority(e, c, d.clone().normalize().negate())
    if (!left || !right) continue
    const score =
      Math.max(m.time, slew) + Math.sqrt(2 * d.length() * (1 / left.alpha + 1 / right.alpha))
    if (!records[i] || records[i].score > score)
      records[i] = { trialSeed, score, travel, q, servo, a }
  }
}
writeFileSync(out, JSON.stringify(records))
