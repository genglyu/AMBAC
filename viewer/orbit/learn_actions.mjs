// Offline practice only. Probe the live solver without any access to
// stored winners, then execute each proposal through the real pilot.
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { actionKey, configuration } from './actions.js'
import { Sortie, turnAxes } from './mission.js'
import { loss, criteria } from './loss.js'
import { dt } from './mechanics.js'
import { record } from './check_exchange.mjs'
import { pack } from './pack_action.mjs'

const [input, name, folder, shard, total] = process.argv.slice(2)
const src = JSON.parse(readFileSync(input)).vehicles[name]
const directions = [
  ['back', 'forward'],
  ['right', 'left'],
  ['down', 'up'],
]
const base = { model: configuration(src), mass: new Sortie(src).pilot.chain.mass }
const proposals = {}
function start(axis, boost, book, cruise) {
  const s = new Sortie(src, false, 0.2, undefined, undefined, undefined, !cruise)
  // The manual comparison branch never feeds back into the pilot.
  s.flights.length = 1
  s.pilot.actionBook = book
  if (cruise) s.pilot.velocity.set(3, -1, 2)
  axis.forEach((v, j) => {
    if (v) s.press(directions[j][+(v > 0)])
  })
  if (boost) s.press('boost')
  return s
}

function propose(axis, boost) {
  const s = start(axis, boost, null, false)
  for (let j = 0; j < 4 / dt; j++) {
    s.tick()
    const b = s.pilot.burn
    if (!b || !b.available || b.approach || b.turn || b.pivot || b.cycles) return null
    if (!b.decision || b.selection || b.fit) continue
    return pack(name, b)
  }
  return null
}

function run(axis, boost, key, a, cruise, id) {
  const s = start(axis, boost, { ...base, actions: { [key]: a } }, cruise)
  const p = s.pilot,
    path = p.chain.kit ? [] : null
  let gain = 0,
    early = false,
    limit = false
  for (let j = 1; j <= 12 / dt; j++) {
    s.tick()
    if (j === 1 && !p.burn?.decision?.retrieved) throw Error('miss ' + name + ' ' + key)
    if (j === criteria.horizon_s / dt) gain = p.response.segment.along
    if (p.burn?.phase === 'swing' && p.manifold.total > 0) early = true
    if (p.q.some((x, i) => !(x >= src.bounds[0][i] - 1e-8 && x <= src.bounds[1][i] + 1e-8)))
      limit = true
    if (path && !p.burn?.ready) path.push(record(p))
    if (
      j >= criteria.horizon_s / dt &&
      p.response.segment?.series.length >= 30 &&
      p.burn?.ready &&
      p.response.read().final_axial_m_s2 != null
    )
      break
  }
  const r = p.response.read()
  const safe =
    r.onset_s > 0 &&
    r.t90_s > 0 &&
    r.gain_m_s > 0 &&
    r.drift_ratio <= 2 &&
    r.final_axial_m_s2 > 0 &&
    p.burn?.ready &&
    p.burn.fired &&
    p.burn.forecast <= 2 &&
    !limit &&
    !p.power.violations &&
    !p.power.reserveFaults &&
    r.last_spin_deg_s < 0.2
  const ok = safe && r.drift_ratio <= 0.2 && p.burn.forecast <= 0.2 && !r.boost_unavailable
  const cost = boost
    ? gain > 0
      ? 1 / (1 + gain)
      : 1 + (r.onset_s ?? 12)
    : loss(src, p.chain.mass, {
        angle: r.max_attitude_deg,
        positive: r.work_J,
        impulse: r.impulse_Ns / Math.max(1e-6, r.gain_m_s),
        seconds:
          r.add_1m_s_s ?? r.duration_s + Math.max(0, 1 - r.gain_m_s) / (r.final_axial_m_s2 || 1),
        onset: r.onset_s ?? 12,
      }).score
  if (path && safe) {
    path.push(record(p))
    writeFileSync(join(folder, id + '.json'), JSON.stringify(path))
  }
  return {
    safe,
    vector: p.force.toArray(),
    outcome: ok ? 'success' : 'failure',
    cost,
    early,
    limit,
    phase: r.phase,
    gain6: gain,
    axial: r.final_axial_m_s2,
    drift: r.drift_ratio,
    spin: r.last_spin_deg_s,
    onset: r.onset_s,
    t90: r.t90_s,
    elapsed: r.duration_s,
    mesh: path && safe ? id : null,
  }
}

for (const [i, axis] of turnAxes.entries()) {
  if (i % Number(total) !== Number(shard)) continue
  for (const boost of [false, true]) {
    const key = actionKey(new Vector3(...axis).normalize(), boost)
    const a = propose(axis, boost)
    const group = (proposals[key] = {})
    if (!a) continue
    for (const mode of ['feedback', 'wait']) {
      const action = { ...a, waitForTrim: mode === 'wait' }
      const rows = [false, true].map((cruise) =>
        run(axis, boost, key, action, cruise, [name, i, +boost, mode, +cruise].join('-')),
      )
      group[mode] = { action, rows }
      if (!rows.some((x) => x.early)) {
        // A second pair verifies omission of the fruitless early search.
        if (mode === 'feedback' && rows.some((x) => !x.safe)) break
      }
    }
  }
}
writeFileSync(join(folder, name + '.' + shard + '.json'), JSON.stringify({ ...base, proposals }))
