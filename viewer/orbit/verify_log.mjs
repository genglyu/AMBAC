// Re-integrate the pilot's inputs without the camera, renderer or recorded states.
import { readFile } from 'node:fs/promises'
import { replay } from './mission.js'
import { Probe, probeVersion } from './probe.js'
import { catalogue, verify } from './fleet.mjs'
const { vehicles } = JSON.parse(await readFile(process.argv[2], 'utf8'))
if (!process.argv[3]) throw Error('Expected calibration JSON, then one or more exported logs')
for (const [key, src] of Object.entries(vehicles)) {
  if (!Object.hasOwn(catalogue.vehicles, key) || key !== src.name) throw Error('机体索引不匹配')
  verify(src)
}

function same(a, b, path) {
  if (a === b) return
  if (
    typeof a === 'number' &&
    typeof b === 'number' &&
    Number.isFinite(a) &&
    Number.isFinite(b) &&
    Math.abs(a - b) < 1e-7 + 1e-9 * Math.abs(a)
  )
    return
  if (
    a &&
    b &&
    typeof a === 'object' &&
    typeof b === 'object' &&
    Array.isArray(a) === Array.isArray(b) &&
    Object.keys(a).length === Object.keys(b).length
  ) {
    for (const k of Object.keys(a)) {
      if (!Object.hasOwn(b, k)) throw Error('Missing field at ' + path + '.' + k)
      same(a[k], b[k], path + '.' + k)
    }
    return
  }
  throw Error('Replay differs at ' + path)
}

for (const f of process.argv.slice(3)) {
  const data = JSON.parse(await readFile(f, 'utf8'))
  if (!Object.hasOwn(vehicles, data.vehicle)) throw Error('Unknown model')
  if (!vehicles[data.vehicle].installation) throw Error('Expected registered flight models')
  if (data.version === probeVersion) {
    const trial = new Probe(vehicles[data.vehicle], data.request)
    while (!trial.done) trial.advance()
    same(trial.report(), data, 'survey')
    console.log(
      data.vehicle,
      data.probe_ticks,
      'probe ticks,',
      data.ticks,
      'tracking ticks matched',
    )
    continue
  }
  const run = replay(vehicles[data.vehicle], data).report()
  same(run, data, 'flight')
  console.log(data.vehicle, data.ticks, 'ticks,', data.trace_20Hz.length, 'observations matched')
}
