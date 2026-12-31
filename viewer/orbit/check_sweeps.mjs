// Supply the same physical mouse deltas to any installed controller.
// Record the last uninterrupted quiet interval, including all search
// time. A missed target or broken drift limit remains a missing time.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { join, resolve } from 'node:path'
import { pathToFileURL } from 'node:url'
import { dt, rad } from './mechanics.js'
import { record } from './check_exchange.mjs'

const [input, key, goals, output, directory, paths] = process.argv.slice(2)
const { Sortie } = await import(pathToFileURL(resolve(directory, 'mission.js')))
const src = JSON.parse(readFileSync(input)).vehicles[key]
const cases = JSON.parse(readFileSync(goals))
const rows = []
for (const [index, test] of cases.entries()) {
  const { degrees, seconds, pitch, hz } = test
  const steps = Math.round(seconds / dt),
    hop = Math.round(1 / (dt * hz))
  assert(hop > 0 && steps > 0 && steps < 17 / dt)
  const s = new Sortie(src),
    p = s.pilot
  let quiet = 0,
    longest = 0,
    first = null,
    held = null,
    peak = 0,
    sum = 0
  const frames = paths && src.equipment ? [record(p)] : null
  for (let i = 0; i < 18 / dt; i++) {
    if (i < steps && i % hop === 0) {
      const scale = (degrees * rad * Math.min(steps - i, hop)) / steps
      s.gaze(-scale * (1 - Math.abs(pitch)), scale * pitch)
    }
    s.tick()
    if (frames) frames.push(record(p))
    const spin = p.w.length() / rad,
      error = s.aiming
    if (spin > 0.5) first ??= s.seconds
    quiet = first && error > 3 && spin < 0.5 ? quiet + 1 : 0
    longest = Math.max(longest, quiet)
    if (i < 6 / dt) {
      peak = Math.max(peak, error)
      sum += error
    }
    if (i + 1 >= steps && error <= 0.5 && spin <= 0.5) held ??= s.seconds
    else held = null
  }
  if (frames) writeFileSync(join(paths, key + '-sweep-' + index + '.json'), JSON.stringify(frames))
  assert([s.aiming, p.w.length(), p.velocity.length(), ...p.q, ...p.dq].every(Number.isFinite))
  const safe =
    p.deviation.all().every((x) => x.within_limits) && !p.power.violations && !p.power.reserveFaults
  const settled = safe && held && held <= 17.5 ? held : null
  const choices = p.selections
  rows.push({
    ...test,
    first,
    settled,
    safe,
    peak,
    mean_error: (sum * dt) / 6,
    pause: longest * dt,
    final_angle: s.aiming,
    final_spin: p.w.length() / rad,
    impulse: p.impulse,
    power_violations: p.power.violations,
    reserve_faults: p.power.reserveFaults,
    continued: choices.some((x) => x.choice.continuation),
    sources: [...new Set(choices.map((x) => x.motion_source).filter(Boolean))],
  })
}
writeFileSync(output, JSON.stringify(rows) + '\n')
console.log(
  key,
  rows.filter((r) => r.settled).length,
  '/',
  rows.length,
  'continued',
  rows.filter((r) => r.continued).length,
)
