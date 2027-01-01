// Deterministic 64 s handovers with changes of aim, arm transfers,
// power mode, roll, translation and stop. Check both flight branches.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { dt, rad } from './mechanics.js'
import { rollLead, Sortie } from './mission.js'
const [file, output] = process.argv.slice(2)
const fleet = JSON.parse(readFileSync(file)).vehicles
const round = (x) => Math.round(1000 * x) / 1000
let seed = 579025
const rand = () => (seed = (Math.imul(1664525, seed) + 1013904223) >>> 0) / 4294967296
const cases = []
for (const [key, src] of Object.entries(fleet))
  for (let t = 0; t < 4; t++) {
    const run = new Sortie(src, t === 2)
    let n = 0
    const line = run.flights.map(() => ({ power: 0, rate: 0, accel: 0, limit: 0, bad: 0 }))
    let rollmax = 0
    const events = []
    for (let i = 0; i < 120 * 64; i++) {
      if (i === n) {
        run.clearKeys()
        const move = [
          'forward',
          'back',
          'left',
          'right',
          'up',
          'down',
          'rollLeft',
          'rollRight',
          'hold',
          'stabilize',
          'look',
          '',
          '',
          '',
        ][Math.floor(rand() * 14)]
        if (move) run.press(move)
        if (t > 1 && rand() < 0.45) run.press(rand() < 0.5 ? 'rollLeft' : 'rollRight')
        if (t > 1 && rand() < 0.62) run.press(rand() < 0.7 ? 'forward' : 'back')
        if (t > 1 && rand() < 0.31) run.press(rand() < 0.5 ? 'up' : 'left')
        if (rand() < 0.32) run.press('boost')
        if (rand() < 0.13) run.press('pure')
        if (rand() < 0.6) run.gaze((rand() - 0.5) * 1.38, (rand() - 0.5) * 0.92)
        if (t && rand() < 0.22) run.press('weapon')
        if (t && rand() < 0.035) run.press('shield')
        if (t === 3 && rand() < 0.1) run.press('park')
        n = i + Math.floor(24 + 210 * rand())
      }
      const last = run.flights.map((p) => p.dq.slice())
      run.tick()
      if (!run.free && (run.pressed.has('rollLeft') || run.pressed.has('rollRight')))
        rollmax = Math.max(rollmax, Math.abs(rollLead(run.pilot.R, run.camera) / rad))
      for (const [a, p] of run.flights.entries()) {
        if (!Number.isFinite(p.power.total + p.R.x + p.xyz.x + p.velocity.length() + p.w.length()))
          throw Error(key + ' ' + t + ': ' + i)
        const pow = Math.max(
          p.power.total / p.power.spec.combined_W,
          p.power.high / p.power.spec.joint_W,
        )
        const peak = Math.max(
          ...p.dq.map((x, j) => Math.abs(x - last[a][j]) / (p.power.maxAccel[j] * dt)),
        )
        const rate = Math.max(...p.dq.map((x, j) => Math.abs(x) / p.power.maxRate[j]))
        // The integrator uses constant acceleration within a tick. When
        // a joint reverses, check the angle at zero rate as well.
        const [low, high] = src.motors.urdf_bounds_rad
        let limit = 0
        for (const [j, x] of p.q.entries()) {
          const v = last[a][j],
            w = p.dq[j]
          const turn = v * w < 0 ? x - (0.5 * dt * w * w) / (w - v) : x
          limit = Math.max(limit, low[j] - x, x - high[j], low[j] - turn, turn - high[j])
        }
        assert(limit <= 1e-9, key + ' joint stop at tick ' + i + ' by ' + limit + ' rad')
        limit /= rad
        const e = line[a]
        if (
          (pow > 1.000001 || peak > 1.000001 || rate > 1.000001 || limit > 0.001) &&
          (e.bad < 2 || pow > e.power * 1.1 || peak > e.accel * 1.1)
        )
          events.push([
            i,
            a,
            round(pow),
            round(peak),
            round(rate),
            round(limit),
            [...run.pressed],
            p.burn?.phase,
            p.chain.hand,
            p.chain.change?.elapsed,
          ])
        if (pow > 1.00001 || peak > 1.00001 || rate > 1.00001 || limit > 0.001) e.bad++
        e.power = Math.max(e.power, pow)
        e.accel = Math.max(e.accel, peak)
        e.rate = Math.max(e.rate, rate)
        e.limit = Math.max(e.limit, limit)
      }
    }
    console.log(key, t, round(rollmax), ...line.map((l) => Object.values(l).map(round).join('/')))
    cases.push({
      key,
      t,
      line,
      events,
      rollmax,
      changes: run.changes,
      deviations: run.flights.map((p) => p.deviation.all()),
    })
  }
writeFileSync(output, JSON.stringify(cases) + '\n')
assert.equal(cases.length, 20)
for (const row of cases) {
  assert(!row.events.length, row.key + ' ' + JSON.stringify(row.events.slice(0, 1)))
  assert(row.line.every((r) => !r.bad && Object.values(r).every(Number.isFinite)))
  assert(row.rollmax <= 45 + 1e-7)
  assert(row.deviations.flat().every((d) => d.within_limits))
}
