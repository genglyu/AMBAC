// Re-integrate the pilot's inputs without the camera, renderer or recorded states.
import { readFile } from 'node:fs/promises'
import { Reviewed } from './review.js'
import { replay as archived } from './sortie.js'
import { replay } from './mission.js'
import { Probe, probeVersion } from './probe.js'
const { vehicles } = JSON.parse(await readFile(process.argv[2], 'utf8'))
if (!process.argv[3]) throw Error('Expected calibration JSON, then one or more exported logs')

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
  const priorLayout = ['ambac.orbit.1', 'ambac.orbit.survey.1'].includes(data.version)
  if (priorLayout === !!vehicles[data.vehicle].installation)
    throw Error('Use calibration from the log’s own configuration')
  if (data.version === 'ambac.orbit.survey.1' || data.version === probeVersion) {
    const prior = priorLayout
      ? JSON.parse(
          await readFile(
            new URL('../../results/conference/data/flight_prior.json', import.meta.url),
            'utf8',
          ),
        )
      : undefined
    const Survey = priorLayout ? Reviewed : Probe
    const trial = new Survey(vehicles[data.vehicle], data.request, prior)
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
  const run = (priorLayout ? archived : replay)(vehicles[data.vehicle], data).report()
  for (const k of priorLayout
    ? ['completion_s', 'finish', 'trace_20Hz', 'valve_names', 'gates']
    : Object.keys(run))
    same(run[k], data[k], k)
  console.log(data.vehicle, data.ticks, 'ticks,', data.trace_20Hz.length, 'observations matched')
}
