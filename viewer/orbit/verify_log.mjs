// Re-integrate the pilot's inputs without the camera, renderer or recorded states.
import { readFile } from 'node:fs/promises'
import { replay } from './sortie.js'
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
    for (const k of Object.keys(a)) same(a[k], b[k], path + '.' + k)
    return
  }
  throw Error('Replay differs at ' + path)
}

for (const f of process.argv.slice(3)) {
  const data = JSON.parse(await readFile(f, 'utf8'))
  if (!Object.hasOwn(vehicles, data.vehicle)) throw Error('Unknown model')
  const run = replay(vehicles[data.vehicle], data).report()
  for (const k of ['completion_s', 'finish', 'trace_20Hz', 'valve_names', 'gates'])
    same(run[k], data[k], k)
  console.log(data.vehicle, data.ticks, 'ticks,', data.trace_20Hz.length, 'observations matched')
}
