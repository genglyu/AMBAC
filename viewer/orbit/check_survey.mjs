// This is the same browser controller without a render clock, pilot inputs or GLBs.
import assert from 'node:assert/strict'
import { readFile } from 'node:fs/promises'
import { createHash } from 'node:crypto'
import { BufferGeometry, Uint16BufferAttribute, Float32BufferAttribute } from 'three'
import { excluding } from '../twin/ms/absence.js'
import { identify, choices, altered, condition, Sweep, surveyTicks, generator } from './survey.js'
import { Reviewed, choose, review, fleet } from './review.js'
import { studyTicks } from './response.js'

const { vehicles } = JSON.parse(await readFile(process.argv[2], 'utf8'))
const prior = JSON.parse(
  await readFile(
    new URL('../../results/conference/data/flight_prior.json', import.meta.url),
    'utf8',
  ),
)
const { id, ...model } = prior
assert.equal(createHash('sha256').update(JSON.stringify(model)).digest('hex'), id)
const before = JSON.stringify(vehicles)

function geometry() {
  const g = new BufferGeometry()
  const ids = [0, 0, 0, 1, 1, 1].flatMap((i) => [i, 1 - i, 0, 0])
  g.setAttribute('skinIndex', new Uint16BufferAttribute(ids, 4))
  const w = Array.from({ length: 6 }, () => [1, 0, 0, 0])
  g.setAttribute('skinWeight', new Float32BufferAttribute(w.flat(), 4))
  return g
}

const bones = [{}, {}]
const hide = new Set([bones[0]])
const both = geometry()
for (const index of [null, [0, 1, 2, 3, 4, 5]]) {
  both.setIndex(index)
  const result = excluding(both, bones, hide)
  assert.deepEqual(Array.from(result.index.array), [3, 4, 5])
  assert.equal(result.drawRange.count, 3)
  assert.equal(both.drawRange.count, Infinity)
  assert.equal(excluding(both, bones, new Set()), both)
}
assert.throws(() => excluding(geometry(), [], hide), /Unknown bone/)
const mixed = geometry()
mixed.getAttribute('skinWeight').setY(0, 0.5)
assert.throws(() => excluding(mixed, bones, hide), /single part/)
const joining = geometry().setIndex([0, 1, 4])
assert.throws(() => excluding(joining, bones, hide), /crosses/)

function inspect(src, kind, seed = 471) {
  const plant = altered(src, condition(src, seed, kind))
  const sweep = new Sweep(plant, generator(seed))
  for (let i = 0; i < surveyTicks; i++) {
    sweep.step()
    assert.ok(sweep.h.toArray().every((h, j) => Math.abs(h) <= src.wheel[j] + 1e-6))
  }
  assert.throws(() => sweep.step(), /complete/)
  assert.ok(sweep.h.length() < 1e-7 && sweep.w.length() < 1e-8)
  const fit = identify(src, sweep.rows)
  if (kind === 'twin') {
    assert.equal(fit.choice, null)
    assert.ok(fit.reason)
    return
  }
  assert.equal(fit.choice.kind, kind)
  assert.throws(() => identify(src, sweep.rows.slice(0, 3)), /confirmation/)
  const copy = structuredClone(sweep.rows)
  copy[3].accel_m_s2[0][0] += 0.1
  const rejected = identify(src, copy)
  assert.equal(rejected.reason, 'confirmation')
  assert.equal(rejected.choice, null)
  assert.deepEqual(rejected.scores, fit.scores)
  copy[2].optical_xyzw[1][0] = NaN
  assert.throws(() => identify(src, copy), /packet/)
}

for (const key of fleet) {
  const src = vehicles[key]
  for (const kind of [...choices(src), 'twin']) inspect(src, kind)
  if (src.name === 'rx78' || src.name === 'zaku') {
    assert.throws(() => condition(src, 123, 'left'), /Incompatible/)
  }
  const req = { kind: choices(src).includes('left') ? 'left' : 'supplyR', seed: 471 }
  const play = new Reviewed(src, req, prior)
  const audit = new Reviewed(src, req, prior, true)
  while (play.tick === 0 && !play.done && !play.recheck) play.advance()
  assert.throws(() => play.report(), /Incomplete/)
  assert.equal(play.tick, 0)
  const pick = play.selection
  const proposals = Object.fromEntries(play.branches.map((b) => [b.key, b.plan.selected]))
  const check = review(
    prior,
    src,
    play.request,
    play.estimate.choice,
    play.recheck.baseline,
    proposals,
  )
  assert.equal(play.recheck.ask, check.ask)
  if (check.ask) assert.ok(play.recheck.check)
  else assert.equal(play.recheck.check, null)
  while (!play.done) play.advance()
  while (!audit.done) audit.advance()
  assert.equal(play.tick, studyTicks)
  assert.equal(pick, play.selection)
  assert.equal(pick, audit.selection)
  assert.deepEqual(play.report().branches, audit.report().branches)
  for (const { measured: m } of Object.values(play.report().branches)) {
    if (m?.within) assert.ok(m.settled_s > 0 && m.settled_s <= 17.5)
  }
  console.log(key, pick, 'sensor, forecast and execution checks passed')
}
const record = { active: { impulse_Ns: 100 } }
for (const [within, elapsed, impulse, expected] of [
  [false, null, 1, 'active'],
  [true, 6.1, 1, 'active'],
  [true, 6, 99.5, 'active'],
  [true, 6, 99.49, 'nominal'],
]) {
  assert.equal(
    choose('active', record, { within, settled_s: elapsed, impulse_Ns: impulse }, 6),
    expected,
  )
}
assert.equal(JSON.stringify(vehicles), before)
