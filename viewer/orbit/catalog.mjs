// Retain a compact selection of verified starting guesses, including
// different off-axis budgets. Selection during play uses the current state.
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Equipped } from './equipment.js'
import { translationCost } from './loss.js'
const [input, dir, out, prices, exclude] = process.argv.slice(2)
const fleet = JSON.parse(readFileSync(input)).vehicles
const veto = exclude ? new Set(JSON.parse(readFileSync(exclude))) : new Set()
const table = {}
for (const [key, src] of Object.entries(fleet)) {
  const known = prices ? JSON.parse(readFileSync(join(prices, key + '.json'))) : {}
  const rows = JSON.parse(readFileSync(join(dir, key + '.json')))
  const mass = new Equipped(src).pose(src.q0).mass
  const codes = {}
  const id = (r) => [key, r.group, r.code, r.n, r.seed, Math.round(100 * r.pace)].join('.')
  for (const code of 'WSADUN') {
    const a = rows.filter(
      (r) => r.code === code && !veto.has(id(r)) && (code !== 'S' || r.peak < 32),
    )
    if (!a.length) throw new Error('No candidate for ' + key + '/' + code)
    const best = (list, score) => list.reduce((x, y) => (!x || score(y) < score(x) ? y : x), null)
    const normal = (r) => translationCost(src, mass, { ...r, along: r.speed }, false).score
    const closest = Math.min(...a.map((r) => r.ratio))
    const base = a.filter((r) => r.ratio < Math.max(0.015, closest * 1.16))
    const bestOf = new Set([
      best(base, normal),
      best(a, (r) => r.ratio),
      best(base, (r) => r.time),
      best(base, (r) => r.positive_J),
      best(base, (r) => r.total_N / r.speed),
      best(base, (r) => -(6 - r.time) * r.speed),
    ])
    for (const tolerance of [0.05, 0.1, 0.2, 0.35, 0.5, 1, 2, 5]) {
      const allowed = a.filter((r) => r.ratio <= tolerance)
      if (allowed.length)
        bestOf.add(
          best(allowed, (r) => translationCost(src, mass, { ...r, along: r.speed }, true).score),
        )
    }
    // A nearby direction can favour a previously slow posture. Keep
    // the fully powered replay as a separate speed-only candidate.
    for (const r of [...bestOf])
      if (r.pace < 1) {
        const fast = a.find(
          (s) => s.group === r.group && s.n === r.n && s.seed === r.seed && s.pace === 1,
        )
        if (fast) bestOf.add(fast)
      }
    codes[code] = Array.from(bestOf).map((r, i) => {
      const { time, ratio, speed, angle, peak, config, pace, positive_J, total_N } = r
      return {
        sample: id(r),
        pace,
        positive_J,
        total_N,
        time,
        ratio,
        acceleration: speed,
        angle,
        peak,
        ...config,
        measured: known[id(r)],
      }
    })
  }
  table[key] = { urdf: src.urdfHash, poses: codes }
  console.log(
    key,
    Object.values(codes)
      .map((a) => a.length)
      .join('/'),
  )
}
writeFileSync(out, JSON.stringify(table, null, 0) + '\n')
