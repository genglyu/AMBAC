// Offline search for shape paths. Outputs are initial guesses for the live solver.
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { Trim } from './translation.js'
import { rad } from './mechanics.js'

const [
  input,
  key,
  output,
  directions = 'WSADUN',
  count = '36',
  steps = '38',
  index = '1',
  parts = '1',
] = process.argv.slice(2)
const vectors = {
  W: [1, 0, 0],
  S: [-1, 0, 0],
  A: [0, 1, 0],
  D: [0, -1, 0],
  U: [0, 0, 1],
  N: [0, 0, -1],
}
const src = JSON.parse(readFileSync(input)).vehicles[key]
const p = new Pilot(src)
const rows = []
for (let i = Number(index) - 1; i < Number(count); i += Number(parts))
  for (const code of directions) {
    const stops = i < 3 ? 1 + i : 1 + ((i * 4 + Math.floor(i / 8)) % 3)
    const trial = i < 3 ? 0 : i
    const trim = new Trim(p, p.R, new Vector3(...vectors[code]), stops, trial)
    const run = trim.solve(Number(steps))
    while (!run.next().done) {}
    const t = trim.eval
    if (t.along > 0.008 && t.M.length() + t.drift.length() * 2 < t.along * 0.8) {
      const pass = trim.balance()
      while (!pass.next().done) {}
    }
    const { along, M, drift, face, via } = trim.eval
    const accel = trim.capacity * along
    const before = []
    for (let k = 0; k < stops - 1; k++)
      before.push(Math.hypot(...via.slice(k * 3, k * 3 + 3)) / rad)
    rows.push({
      key,
      code,
      trial,
      stops,
      accel,
      force: trim.force,
      drift: drift.length() / Math.max(1e-7, along) / rad,
      moment: M.length() / Math.max(1e-7, along),
      facing: face.length() / rad,
      before,
      path: trim.path,
      valves: trim.f,
    })
    if (code === directions.at(-1)) writeFileSync(output, JSON.stringify(rows))
  }
console.log(key, rows.length)
