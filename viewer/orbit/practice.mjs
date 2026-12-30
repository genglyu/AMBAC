// Fit the expected benefit of rehearsing a retained controller. Inputs precede
// execution; labels use the two measured outcomes in each training pair.
import { createHash } from 'node:crypto'
import { readFile, writeFile } from 'node:fs/promises'
import { join, dirname } from 'node:path'
import { fileURLToPath } from 'node:url'
import { gunzipSync } from 'node:zlib'
import { fleet, modelVersion, predictors, rate, score } from './review.js'

const sha = (d) => createHash('sha256').update(d).digest('hex')
const [config, base, output] = process.argv.slice(2)
if (!output) throw Error('Expected calibration, training folder and model filename')
const { vehicles } = JSON.parse(await readFile(config, 'utf8'))
const dir = dirname(fileURLToPath(import.meta.url))
const sources = {}
for (const file of ['practice.mjs', 'review.js'])
  sources[file] = sha(await readFile(join(dir, file)))
const x = [],
  y = []
let total = 0
for (const name of fleet) {
  const src = vehicles[name]
  delete src.fixtures
  const f = name + '.json.gz'
  const bytes = await readFile(join(base, f))
  sources[f] = sha(bytes)
  const { inputs, samples } = JSON.parse(gunzipSync(bytes))
  if (sha(JSON.stringify(src)) !== inputs.calibration) throw Error('Unmatched calibration')
  for (const [key, value] of Object.entries(inputs.files)) {
    if (value !== sha(await readFile(join(dir, key)))) throw Error('Changed ' + key)
  }
  for (const { vehicle, request, branches, selection, estimate } of samples) {
    if (name !== vehicle) throw Error('Foreign trial')
    if (!estimate.choice) continue
    total++
    const prior = branches[selection],
      proposal = branches.nominal
    if (!prior || !proposal.selected || estimate.choice.kind === 'intact') continue
    const keep = prior.measured,
      backup = proposal.measured
    if (!keep?.on_time || !backup) throw Error('Unavailable practice result')
    x.push(
      predictors(
        src,
        request,
        estimate.choice,
        prior.selected,
        proposal.selected,
        selection === 'conventional',
      ),
    )
    y.push(backup.on_time ? Math.min(0.1, Math.max(0, 1 - backup.impulse_Ns / keep.impulse_Ns)) : 0)
  }
}
if (total !== 2028 || !x.length) throw Error('Incomplete practice set')
const sum = (v) => v.reduce((a, b) => a + b, 0)
const count = x.length,
  width = x[0].length,
  leaf = 18
function fit(index, r, depth) {
  const total = sum(index.map((i) => r[i]))
  const n = index.length
  let best = 1e-13,
    rule = null
  if (depth && n >= leaf * 2)
    for (let j = 0; j < width; j++) {
      const order = index.slice().sort((a, b) => x[a][j] - x[b][j])
      let left = 0
      for (let k = 1; k <= n - leaf; k++) {
        left += r[order[k - 1]]
        if (k < leaf) continue
        const a = x[order[k - 1]][j],
          b = x[order[k]][j]
        if (b - a <= 1e-9) continue
        const gain = left ** 2 / k + (total - left) ** 2 / (n - k) - total ** 2 / n
        if (gain > best) {
          best = gain
          rule = [j, (a + b) / 2]
        }
      }
    }
  if (!rule) return total / n
  const [j, t] = rule
  return [
    j,
    t,
    fit(
      index.filter((i) => x[i][j] < t),
      r,
      depth - 1,
    ),
    fit(
      index.filter((i) => x[i][j] >= t),
      r,
      depth - 1,
    ),
  ]
}
const model = {
  version: modelVersion,
  sources,
  examples: total,
  comparable: count,
  width,
  leaf,
  step: 0.18,
  mean: sum(y) / count,
  trees: [],
}
const residual = y.map((v) => v - model.mean)
for (let iter = 0; iter < 24; iter++) {
  const tree = fit(
    y.map((v, i) => i),
    residual,
    3,
  )
  model.trees.push(tree)
  for (let i = 0; i < count; i++) residual[i] -= model.step * score(tree, x[i])
}
// Target roughly half of the comparable pairs on practice only.
const order = x.map((a) => rate(model, a)).sort((a, b) => a - b)
model.cutoff = order[Math.floor(count / 2)]
model.id = sha(JSON.stringify(model))
await writeFile(output, JSON.stringify(model) + '\n')
console.log(count, model.cutoff, model.trees.length, model.id)
