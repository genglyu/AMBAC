// Independent comparison on random directions with novel turn magnitudes. All
// outcomes, including deferred decisions and deadline misses, stay in the record.
import assert from 'node:assert/strict'
import { readFile, writeFile, mkdir } from 'node:fs/promises'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { createHash } from 'node:crypto'
import { gzipSync } from 'node:zlib'
import { choices, generator, surveyTicks } from './survey.js'
import { Reviewed, fleet } from './review.js'
const here = dirname(fileURLToPath(import.meta.url))
const [models, dir, key, model] = process.argv.slice(2)
if (!models || !dir || !fleet.includes(key) || !model)
  throw Error('Expected calibration, output folder, vehicle and review model')
const sha = (bytes) => createHash('sha256').update(bytes).digest('hex')
const files = await Promise.all(
  ['challenge.mjs', 'review.js', 'survey.js', 'response.js', 'mechanics.js', 'valves.js'].map(
    async (name) => [name, sha(await readFile(join(here, name)))],
  ),
)
const src = JSON.parse(await readFile(models, 'utf8')).vehicles[key]
delete src.fixtures
const network = JSON.parse(await readFile(model, 'utf8'))
const { id: identity, ...remainder } = network
assert.equal(sha(JSON.stringify(remainder)), identity)
const inputs = {
  version: 'ambac.orbit.generalization.1',
  calibration: sha(JSON.stringify(src)),
  files: Object.fromEntries(files),
  model: identity,
  seed: 20310510,
  per_condition: 20,
  endpoint:
    'Extra rehearsals and total impulse at common on-time completion compared with reviewing every eligible nominal proposal.',
  controls: ['observed', 'reviewAll', 'forecastOnly', 'equalCount', 'learned'],
}
const folder = join(dir, key)
await mkdir(folder, { recursive: true })
const samples = []
for (const kind of [...choices(src), 'twin']) {
  for (let id = 0; id < inputs.per_condition; id++) {
    const hash = sha(JSON.stringify([inputs.seed, key, kind, id]))
    const random = generator(parseInt(hash.slice(0, 8), 16))
    const seed = parseInt(hash.slice(8, 16), 16)
    const z = 2 * random() - 1,
      phi = 2 * Math.PI * random(),
      radius = Math.sqrt(1 - z * z)
    const axis = [radius * Math.cos(phi), radius * Math.sin(phi), z]
    const angle = (id % 2 === 0 ? 20 : 32) + random() * 8
    let signature
    for (const deadline of kind === 'twin' ? [18] : [6, 10, 18]) {
      const c = new Reviewed(src, { seed, kind, deadline, axis, angle }, network, true)
      while (!c.done) c.advance()
      const record = c.report()
      const { trace_20Hz, sensors, ...trim } = record
      const survey = sha(JSON.stringify(sensors))
      if (signature === undefined) signature = survey
      assert.equal(survey, signature)
      assert.equal(record.probe_ticks, surveyTicks)
      assert.equal(trace_20Hz.length * 6, record.ticks)
      if (record.estimate.reason) assert.equal(record.selection, null)
      if (record.selection === 'nominal') {
        assert.ok(record.review.ask && record.review.check.within)
        assert.ok(record.review.check.settled_s <= deadline)
      }
      const name = kind + '-' + String(id).padStart(2, '0') + '-' + deadline
      const archive = gzipSync(JSON.stringify(record))
      await writeFile(join(folder, name + '.json.gz'), archive)
      samples.push({ id, name, survey, source: sha(archive), ...trim })
    }
  }
  console.log(key, kind, samples.length)
}
await writeFile(join(dir, key + '.json.gz'), gzipSync(JSON.stringify({ inputs, samples })))
