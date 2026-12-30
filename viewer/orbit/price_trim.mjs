// Re-price axial seeds from the ready pose with actual early burns, servo
// tracking and vetoes. The result is never used on a changed initial state.
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { Attitude } from './rotation.js'
import { Burn } from './burn.js'
import { tolerances } from './mission.js'
import { dt } from './mechanics.js'
import { criteria } from './loss.js'

const [input, key, library, output] = process.argv.slice(2)
const src = JSON.parse(readFileSync(input)).vehicles[key]
const bank = JSON.parse(readFileSync(library))[key]
const V = (...xyz) => new Vector3(...xyz)
const axes = { W: V(1), S: V(-1), A: V(0, 1), D: V(0, -1), U: V(0, 0, 1), N: V(0, 0, -1) }
const target = new Attitude()
function measure(guess, local, tolerance) {
  const boost = !!tolerance
  const parameter = { target, local, boost, tolerance: tolerance || 0.2 }
  const p = new Pilot(src)
  const burn = new Burn(p, target, local, boost, parameter.tolerance)
  // The requested candidate still passes through the normal eligibility
  // checks. No valve force, velocity or position is injected.
  burn.rank = (p, pool) => {
    burn.reusable = false
    return Burn.prototype.rank.call(
      burn,
      p,
      pool.filter((x) => x.g.sample === guess.sample),
      true,
    )
  }
  p.navigation(parameter, V())
  p.motion.burn = burn
  let seconds, spent, work
  for (let i = 0; i < Math.round(criteria.horizon_s / dt); i++) {
    p.step(parameter)
    if (!seconds && p.velocity.dot(local) >= criteria.gain_m_s) {
      seconds = p.counter * dt
      spent = p.impulse
      work = p.power.positiveJ
    }
  }
  const r = p.response.read()
  if (
    !r.onset_s ||
    !r.gain_m_s ||
    !burn.fired ||
    p.power.violations ||
    r.candidate !== guess.sample ||
    !p.deviation.read()?.within_limits
  )
    return null
  if (!seconds) {
    if (!r.final_axial_m_s2) return null
    const remaining = (criteria.gain_m_s - r.gain_m_s) / r.final_axial_m_s2
    seconds = criteria.horizon_s + remaining
    spent = p.impulse + remaining * p.manifold.total
    work = p.power.positiveJ
  }
  return [r.onset_s, seconds, spent, work, r.gain_m_s, r.drift_ratio]
}
const records = {}
for (const [code, list] of Object.entries(bank.poses)) {
  for (const g of list) {
    const values = {}
    for (const x of [0, ...tolerances]) {
      if (x && g.ratio > x + 0.001) continue
      const price = measure(g, axes[code], x)
      if (price) values[x] = price
    }
    if (Object.keys(values).length) records[g.sample] = values
  }
  writeFileSync(output, JSON.stringify(records) + '\n')
  console.log(key, code, Object.keys(records).length)
}
