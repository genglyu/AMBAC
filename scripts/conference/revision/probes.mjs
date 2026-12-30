// Generate the unknown plant and the observation-only fit on separate interfaces.
// One new perturbation per nominal axis. The target never enters the fit.
import { createHash } from 'node:crypto'
import { readFile, mkdir, writeFile } from 'node:fs/promises'
import { join, dirname } from 'node:path'
import { fileURLToPath } from 'node:url'
import {
  condition,
  altered,
  Sweep,
  generator,
  surveyTicks,
  identify,
} from '../../../viewer/orbit/survey.js'
import { Chain } from '../../../viewer/orbit/mechanics.js'
const { vehicles } = JSON.parse(await readFile(process.argv[2], 'utf8'))
const out = process.argv[3]
await mkdir(out, { recursive: true })
const repo = dirname(fileURLToPath(import.meta.url)) + '/../../../'
const sha = (b) => createHash('sha256').update(b).digest('hex')
const files = {}
for (const name of [
  'scripts/conference/revision/probes.mjs',
  'viewer/orbit/survey.js',
  'viewer/orbit/mechanics.js',
  'viewer/orbit/valves.js',
])
  files[name] = sha(await readFile(repo + name))
for (const name of ['rx78', 'zaku', 'ball', 'zeong', 'oggo']) {
  const src = vehicles[name]
  delete src.fixtures
  const settings = { files, calibration: sha(JSON.stringify(src)) }
  for (let axis = 0; axis < 26; axis++) {
    const seed = parseInt(sha(JSON.stringify([20311112, name, axis])).slice(0, 8), 16)
    const hidden = condition(src, seed, 'light')
    const plant = altered(src, hidden)
    const sweep = new Sweep(plant, generator((seed ^ 0x171bc296) >>> 0))
    while (sweep.n < surveyTicks) sweep.step()
    const estimate = identify(src, sweep.rows)
    const truth = {
      ...hidden,
      total_kg: plant.mass,
      com: new Chain(plant).pose(plant.q0).com.toArray(),
    }
    const packet = { name, axis, seed, settings, truth, sensors: sweep.rows, estimate }
    await writeFile(join(out, name + '-' + axis + '.json'), JSON.stringify(packet))
  }
}
