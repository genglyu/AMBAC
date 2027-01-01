// Begin a fast turn and interrupt it in five different phases. A new
// target can require a braking tail, a request to isolate cannot.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { turnAxes } from './mission.js'
import { Attitude } from './rotation.js'
import { dt, rad } from './mechanics.js'
import { Pulse } from './pulse.js'
import library from './pulses.json' with { type: 'json' }

const [file, k, output] = process.argv.slice(2)
const src = JSON.parse(readFileSync(file)).vehicles[k]
const V = (...a) => new Vector3(...a),
  Q = () => new Attitude()
const cmd = (local, target, extra) => ({ local, target, boost: false, ...extra })
const nominal = { rx78: 21, zaku: 1, zeong: 21, ball: 0, oggo: 1 }
const braking = { zaku: 21, ball: 10, oggo: 5 }
// Pin powered trajectories from the current URDF library. The unconstrained fast
// selector may now choose an impulse-free stroke on precisely these axes.
// Its choices are exercised separately by check_turn and check_handling.
const powered = {
  rx78: { 21: 'mixed-21' },
  zaku: { 1: 'vector-302', 21: 'vector-821' },
  ball: { 0: 'mixed-400', 10: 'mixed-710' },
  oggo: { 1: 'mixed-1', 5: 'mixed-705' },
}
const tests = ['steer', 'free', 'roll', 'drive', 'pure', 'stop']
const rows = []
for (const axes of [nominal, braking]) {
  if (axes[k] == null) continue
  const target = Q().setFromAxisAngle(V(...turnAxes[axes[k]]).normalize(), Math.PI / 6)
  for (const stage of [0.13, 0.27, 0.48, 0.66, 0.88]) {
    for (const test of tests) {
      const p = new Pilot(src)
      const goal = Q().setFromAxisAngle(V(0, 0.95, 0.5).normalize(), 0.28)
      const start = cmd(V(), target, { track: true, turning: true, boost: true })
      const sample = powered[k] && k + '-30-' + powered[k][axes[k]]
      if (sample) {
        const g = library[k].poses.find((r) => r.sample === sample)
        assert(
          g?.impulse > 0 &&
            g.angle === 30 &&
            V(...g.axis).distanceTo(V(...turnAxes[axes[k]]).normalize()) < 1e-7,
        )
        p.pulse = { target, current: new Pulse(g), fast: true }
      }
      p.step(start)
      const plan = sample ? null : p.selections[0]?.choice
      if (sample) assert.equal(p.pulse.current.tick, 1)
      else assert(plan?.task === 'pivot' && plan.duration_s > 0 && plan.impulse_Ns > 0)
      const ticks = sample ? p.pulse.current.length : plan.duration_s / dt
      const trigger = Math.round(ticks * stage)
      const other = cmd(test === 'drive' ? V(1) : V(), goal, {
        track: ['steer', 'pure'].includes(test),
        roll: test === 'roll' ? 1 : 0,
        stabilize: test === 'stop',
      })
      for (let j = 1; j < trigger; j++) p.step(start)
      const h = p.H.clone(),
        v = p.velocity.clone(),
        imp = p.impulse
      if (test === 'pure') p.setPure(true)
      let excess = 0,
        settle = null,
        tail = 0
      const duration = test === 'stop' ? 120 : 18
      for (let j = 0; j < duration / dt; j++) {
        p.step(other)
        const [lo, hi] = src.motors.urdf_bounds_rad
        excess = Math.max(excess, ...p.q.map((x, i) => Math.max(lo[i] - x, x - hi[i])))
        if (p.finishingPulse) tail++
        const done =
          test === 'steer'
            ? p.turnError / rad <= 0.5 && p.velocity.length() <= 0.05 + 1e-10
            : test === 'stop' && p.velocity.length() <= 0.005 && p.standard && !p.returning
        if (done && p.w.length() / rad <= 0.5) settle ??= (j + 1) * dt
        else settle = null
        if (test === 'pure' || test === 'free') {
          assert.equal(p.impulse, imp)
          assert.equal(p.H.distanceTo(h) + p.velocity.distanceTo(v), 0)
        }
      }
      const ok = settle !== null && duration - settle >= 0.5
      const within = p.deviation.all().every((v) => v.within_limits)
      rows.push({
        vehicle: k,
        test,
        axis: turnAxes[axes[k]],
        stage,
        trigger,
        plan: sample ? 'pulse' : plan.task,
        sample: sample || plan.sample,
        initial_Nms: h.length(),
        initial_m_s: v.length(),
        tail_s: tail * dt,
        added_Ns: p.impulse - imp,
        duration_s: duration,
        final_Nms: p.H.length(),
        speed_m_s: p.velocity.length(),
        rate_deg_s: p.w.length() / rad,
        error_deg: test === 'steer' ? p.turnError / rad : null,
        violations: p.power.violations,
        settled_s: ok ? settle : null,
        excess_rad: excess,
        within,
      })
    }
  }
}
writeFileSync(output, JSON.stringify(rows) + '\n')
for (const t of tests) {
  const z = rows.filter((r) => r.test === t)
  console.log(
    k,
    t,
    z.length,
    'stable',
    z.filter((x) => x.settled_s).length,
    'drift',
    z.filter((x) => x.within).length,
  )
}
assert(rows.every((r) => !r.violations && r.excess_rad < 1e-7))
assert(rows.filter((r) => r.test === 'steer').every((r) => r.within && r.settled_s > 0))
assert(rows.filter((r) => r.test === 'stop').every((r) => r.settled_s > 0))
