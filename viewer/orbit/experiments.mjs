// Headless, deterministic counterpart to the optional blind trial in orbit.html.
import assert from 'node:assert/strict'
import { readFile, writeFile, mkdir } from 'node:fs/promises'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { createHash } from 'node:crypto'
import { gzipSync } from 'node:zlib'
import { choices, surveyTicks } from './survey.js'
import { Challenge, trials, ramps, studyTicks } from './response.js'
import { dt } from './mechanics.js'
const file = dirname(fileURLToPath(import.meta.url))
const [models, dir, key] = process.argv.slice(2)
const order = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
if (!models || !dir || !order.includes(key))
  throw Error('Expected calibration, output folder and vehicle')
const sha = (bytes) => createHash('sha256').update(bytes).digest('hex')
const files = await Promise.all(
  ['experiments.mjs', 'survey.js', 'response.js', 'mechanics.js', 'valves.js'].map(async (name) => [
    name,
    sha(await readFile(join(file, name))),
  ]),
)
const { vehicles } = JSON.parse(await readFile(models, 'utf8'))
const model = vehicles[key]
delete model.fixtures
const inputs = {
  version: 'ambac.orbit.sample.1',
  calibration: sha(JSON.stringify(model)),
  files: Object.fromEntries(files),
}
const axes = []
for (const x of [-1, 0, 1])
  for (const y of [-1, 0, 1]) for (const z of [-1, 0, 1]) if (x || y || z) axes.push([x, y, z])
assert.equal(axes.length, 26)
const folder = join(dir, key)
await mkdir(folder, { recursive: true })
const samples = []
for (const [k, kind] of [...choices(model), 'twin'].entries()) {
  for (const [id, axis] of axes.entries()) {
    const seed = 20310509 + order.indexOf(key) * 100000 + k * 1000 + id
    let signature
    for (const deadline of kind === 'twin' ? [18] : [6, 10, 18]) {
      const request = { seed, axis, kind, angle: 30, deadline }
      const c = new Challenge(model, request)
      while (!c.done) c.advance()
      const record = c.report()
      assert.equal(record.probe_ticks, surveyTicks)
      const { trace_20Hz, sensors, ...trim } = record
      const survey = sha(JSON.stringify(sensors))
      if (signature === undefined) signature = survey
      assert.equal(survey, signature)
      assert.equal(record.dt_s, dt)
      assert.equal(trace_20Hz.length, record.ticks / 6)
      if (record.estimate.reason) {
        assert.equal(record.ticks, 0)
        assert.deepEqual(record.branches, {})
      } else {
        assert.deepEqual(Object.keys(record.branches), trials)
        for (const trial of Object.values(record.branches)) {
          assert.deepEqual(
            trial.proposals.map((c) => c.ramp),
            ramps,
          )
          assert.equal(Boolean(trial.selected), Boolean(trial.measured))
          if (!trial.selected) continue
          assert.equal(record.ticks, studyTicks)
          for (const field of ['impulse_Ns', 'angle', 'spin', 'peak_N', 'travel_rad'])
            assert.ok(trial.measured[field] >= 0 && Number.isFinite(trial.measured[field]))
          assert.ok(trial.measured.peak_N < 2e-6)
          assert.ok(trial.measured.peak_wheel < 1 + 1e-7)
          assert.ok(trial.measured.settled_s > 0 || trial.measured.settled_s === null)
          assert.ok(trial.selected.settled_s > 0 && trial.selected.settled_s <= deadline)
        }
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
