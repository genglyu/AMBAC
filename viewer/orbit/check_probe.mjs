// Generate the blinded 4.8 s measurement before starting any attitude
// planning. Preserve comparable initial draws for the paired browser test.
import assert from 'node:assert/strict'
import { createHash } from 'node:crypto'
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Probe, changed, infer } from './probe.js'
import { Sweep } from './limb_sensor.js'
import { generator, surveyTicks } from './survey.js'

const [path, out, count = '12'] = process.argv.slice(2)
const { vehicles } = JSON.parse(readFileSync(path))
const cases = []
mkdirSync(out, { recursive: true })
for (const [key, src] of Object.entries(vehicles)) {
  for (const kind of ['intact', 'light', 'left', 'right', 'supplyL', 'supplyR', 'twin']) {
    for (let i = 0; i < Number(count); i++) {
      const seed = 36972 + i
      const random = generator(seed)
      const kg =
        kind === 'intact'
          ? 0
          : kind.startsWith('supply') || kind === 'twin'
            ? 300 + 2450 * random()
            : -src.bodyMass[0] * (0.04 + 0.15 * random())
      const model = changed(src, { kind, kg })
      const scan = new Sweep(model, random)
      while (scan.n < surveyTicks) scan.step()
      assert.equal(scan.power.violations, 0)
      assert.throws(() => infer(src, scan.rows.slice(0, 3)), /confirmation/)
      const t = infer(src, scan.rows)
      cases.push({
        key,
        kind,
        seed,
        kg,
        guess: t.choice?.kind ?? null,
        reason: t.reason,
        error_kg: t.choice ? t.choice.mass - model.mass : null,
        validation: t.validation,
        peak_W: scan.power.peak,
      })
    }
  }
  const seed = createHash('sha256')
    .update(JSON.stringify([20311112, key, 8]))
    .digest()
    .readUInt32BE()
  const session = new Probe(src, { kind: 'light', seed, axis: [-1, 1, 1] })
  while (!session.estimate) session.advance()
  const record = {
    key,
    seed,
    urdf: src.urdfHash,
    sensors: session.sweep.rows,
    estimate: session.estimate,
  }
  writeFileSync(join(out, key + '-8.json'), JSON.stringify(record))
}
writeFileSync(join(out, 'audit.json'), JSON.stringify(cases))
const single = cases.filter((c) => c.kind !== 'twin'),
  double = cases.filter((c) => c.kind === 'twin')
console.log(
  single.filter((r) => r.guess === r.kind).length,
  '/',
  single.length,
  'known',
  double.filter((r) => r.reason !== null).length,
  '/',
  double.length,
  'unknown',
)
assert(single.every((c) => !c.guess || c.guess === c.kind))
assert(double.every((c) => c.guess === null))
