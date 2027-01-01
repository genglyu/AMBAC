// Practice new directions from measured cruising trims. No body state
// teleportation or throttle resets between requests. Each test run
// reaches its own starting pose before attempting to reuse the next leg.
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { actionKey, handoff } from './actions.js'
import { record } from './check_exchange.mjs'
import { dt } from './mechanics.js'
import { Sortie } from './mission.js'
import { pack } from './pack_action.mjs'

const [input, name, directory, side] = process.argv.slice(2)
const src = JSON.parse(readFileSync(input)).vehicles[name]
const initial = JSON.parse(readFileSync(join(directory, 'actions.json'))).vehicles[name]
const axes = {
  W: ['forward', 1, 0, 0],
  S: ['back', -1, 0, 0],
  A: ['left', 0, 1, 0],
  D: ['right', 0, -1, 0],
  U: ['up', 0, 0, 1],
  N: ['down', 0, 0, -1],
}
const tracks = [
  ['W', 'W' + side, side, 'S', 'W'],
  ['W', side, side === 'A' ? 'U' : 'N', 'W', 'S'],
]
const proposals = []
for (const [route, track] of tracks.entries()) {
  for (const fast of [false, true]) {
    const stages = []
    // First discover the track. Then require two independent executions
    // with a different coast duration, energy reserve and initial speed.
    for (const [trial, seconds, idle] of [
      [0, 10, 0.4],
      [1, 9, 0.3],
      [2, 11, 0.5],
    ]) {
      const s = new Sortie(src)
      s.flights.length = 1
      const p = s.pilot
      if (trial === 2) p.velocity.set(3, -1, 2)
      if (fast) s.press('boost')
      for (const [i, chord] of track.entries()) {
        const keys = [...chord].map((x) => axes[x])
        const local = new Vector3()
        for (const [, x, y, z] of keys) local.add(new Vector3(x, y, z))
        local.normalize()
        const code = actionKey(local, fast)
        const stage = stages[i]
        p.actionBook = stage ? { ...initial, links: { [code]: [stage.action] } } : initial
        const R = p.R.clone()
        const start = handoff(p, local.clone().applyQuaternion(s.camera), s.target)
        const eligible =
          i &&
          p.readyTrim &&
          p.freeSpin() < 1e-8 &&
          p.H.length() < 0.001 &&
          p.dq.every((x) => Math.abs(x) <= 1e-8)
        const frames = stage && p.chain.kit ? [] : null
        let action,
          used = false,
          inRange = true
        for (const [key] of keys) s.press(key)
        for (let j = 0; j < Math.round(seconds / dt); j++) {
          s.tick()
          const b = p.burn
          if (!j) used = !!b?.decision?.handoff
          if (frames && used && !b?.ready) frames.push(record(p))
          if (p.q.some((x, k) => x < src.bounds[0][k] - 1e-8 || x > src.bounds[1][k] + 1e-8))
            inRange = false
          if (
            !trial &&
            eligible &&
            !action &&
            b?.available &&
            b.decision &&
            !b.decision.resumed &&
            !b.decision.retrieved &&
            !b.selection &&
            !b.fit &&
            !b.turn &&
            !b.pivot &&
            !b.approach &&
            !b.cycles &&
            b.path.length
          )
            action = { ...pack(name, b, R), start, waitForTrim: false }
        }
        const r = p.response.read()
        const safe =
          inRange &&
          !p.power.violations &&
          !p.power.reserveFaults &&
          p.burn?.ready &&
          p.burn.fired &&
          r?.onset_s > 0 &&
          r.gain_m_s > 0 &&
          r.drift_ratio <= 2 &&
          r.last_spin_deg_s < 0.2 &&
          p.burn.forecast <= 2 &&
          r.t90_s > 0 &&
          r.final_axial_m_s2 > 0
        if (!trial && action && safe) {
          const id = [name, side, route, +fast, i].join('-')
          stages[i] = { code, id, action, rows: [] }
          proposals.push(stages[i])
        } else if (stage) {
          const mesh = frames && used && safe ? stage.id + '-' + trial : null
          if (mesh) {
            frames.push(record(p))
            writeFileSync(join(directory, mesh + '.json'), JSON.stringify(frames))
          }
          stage.rows.push({
            outcome: !used
              ? 'unknown'
              : safe && r.drift_ratio <= 0.2 && p.burn.forecast <= 0.2
                ? 'success'
                : 'failure',
            safe: !!safe && used,
            vector: p.force.toArray(),
            drift: r?.drift_ratio ?? null,
            cost: r?.onset_s ?? null,
            mesh,
            onset: r?.onset_s,
            t90: r?.t90_s,
            axial: r?.final_axial_m_s2,
            gain: r?.gain_m_s,
          })
        }
        for (const [key] of keys) s.release(key)
        for (let j = 0; j < Math.round(idle / dt); j++) s.tick()
      }
    }
  }
}
writeFileSync(join(directory, name + '.' + side + '.json'), JSON.stringify(proposals))
