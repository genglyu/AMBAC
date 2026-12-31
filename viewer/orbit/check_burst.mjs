// Separate camera gain, actuator permission and actual motion. A 45°
// crossing under a held key is neither a 45° camera lead nor a settled turn.
import assert from 'node:assert/strict'
import { Burst, burstSpec } from './propulsion.js'
import { rollLead, replay, Sortie } from './mission.js'
import { Attitude } from './rotation.js'
import { dt, rad } from './mechanics.js'

const frames = (seconds) => Math.round(seconds / dt)
const near = (a, b) => assert(Math.abs(a - b) < 1e-8, a + ' != ' + b)
function budget() {
  assert.deepEqual(burstSpec, { multiple: 3, full_s: 2, recovery_s: 8 })
  const b = new Burst()
  const run = (ticks, load, phase) => {
    for (let i = 0; i < ticks; i++) b.settle(load, dt, phase)
  }
  near(b.duration(8), 4)
  near(b.gain(4), 8)
  run(frames(2), 3, 'dash')
  assert(b.cooling)
  near(b.left, 0)
  assert.throws(() => b.settle(1.01, dt, 'roll'))
  run(frames(8) - 1, 1, null)
  near(b.limit(dt), 1)
  near(b.wait(), dt)
  run(1, 0, null)
  assert(!b.cooling)
  near(b.limit(dt), 3)
  near(b.left, 2)
  run(frames(1), 2, 'roll')
  near(b.left, 1.5)
  run(frames(1), 1, null)
  near(b.left, 1.75)
  run(frames(1.75) - 1, 3, 'turn')
  run(1, 2, 'stabilize')
  near(b.limit(dt), 2)
  assert.throws(() => b.settle(3, dt, 'dash'))
  run(1, b.limit(dt), 'dash')
  near(b.used, 4.25)
  near(b.recovered, 2.25)
  near(b.left, 0)
}

function inputs(src) {
  const s = new Sortie(src)
  const p = s.pilot,
    e = p.manifold,
    b = e.burst
  const origin = new Attitude()
  const tick = (phase) => {
    s.tick()
    assert.equal(e.phase, phase)
    if (!phase) assert(e.ceiling === 1 && b.last <= 1 + 1e-9)
  }
  s.lookInput(-10 * rad, 0)
  near(origin.angleTo(s.camera) / rad, 10)
  tick(null)
  s.press('boost')
  s.lookInput(-10 * rad, 0)
  near(origin.angleTo(s.camera) / rad, 25)
  tick('turn')
  s.release('boost')
  tick(null)
  const log = s.report()
  assert.deepEqual(replay(src, JSON.parse(JSON.stringify(log))).report(), log)
  assert.throws(() => replay(src, { ...log, burst: { ...burstSpec, multiple: 4 } }))
  assert.throws(() => replay(src, { ...log, thrust_scale: 4 }))

  for (const action of ['look', 'park', 'hold', 'trim', 'pure']) {
    const t = new Sortie(src)
    t.press('boost')
    t.tick()
    assert.equal(t.pilot.manifold.ceiling, 1)
    t.press(action)
    if (action === 'look' || action === 'pure') {
      t.lookInput(0, 10 * rad)
      near(origin.angleTo(t.camera) / rad, 15)
      t.press('rollLeft')
    }
    for (let i = 0; i < frames(1); i++) {
      t.tick()
      assert.equal(t.pilot.manifold.ceiling, 1)
    }
    if (action === 'look') {
      near(origin.angleTo(t.target), 0)
      near(origin.angleTo(t.pilot.R), 0)
    }
    if (action === 'look' || action === 'pure') near(t.pilot.impulse, 0)
  }
  // Dropping Shift during live thrust cuts the allowance immediately.
  // B closes every valve. Neither key change refills the reservoir.
  const d = new Sortie(src)
  const m = d.pilot.manifold,
    before = m.burst
  d.press('boost')
  d.press('forward')
  while (d.frames < frames(6) && before.last <= 1 + 1e-9) d.tick()
  assert.equal(m.phase, 'dash')
  const left = before.left
  d.release('boost')
  d.tick()
  assert.equal(m.ceiling, 1)
  assert(before.last <= 1 + 1e-9)
  d.press('pure')
  d.release('pure')
  d.press('boost')
  d.tick()
  assert.equal(m.ceiling, 1)
  assert.equal(m.total, 0)
  assert.equal(m.burst, before)
  near(before.left, Math.min(2, left + (2 * dt) / 4))
  d.press('pure')
  d.release('pure')
  d.tick()
  assert.equal(m.burst, before)
  assert(before.left <= left + (3 * dt) / 4 + 1e-9)
  assert.deepEqual(replay(src, d.report()).report(), d.report())
}

export function checkBurst(src, scenario) {
  budget()
  inputs(src)
  const roll = [],
    look = []
  const origin = new Attitude()
  for (const mode of ['normal', 'shift_rated', 'shift']) {
    const fast = mode !== 'normal',
      burst = mode !== 'shift_rated'
    for (const sign of [-1, 1]) {
      const action = sign === 1 ? 'rollRight' : 'rollLeft'
      const { s, p, advance, save } = scenario(action + '-' + mode, burst)
      const e = p.manifold
      if (fast) s.press('boost')
      s.press(action)
      let first = null,
        lead = 0,
        progress = 0,
        rate,
        drift = 0,
        speed = 0
      for (let i = 1; i <= frames(12); i++) {
        advance()
        if (i === 1) rate = rollLead(origin, s.camera) / rad / dt
        const delta = rollLead(origin, p.R),
          ahead = rollLead(p.R, s.camera)
        assert(delta !== null && ahead !== null)
        lead = Math.max(lead, Math.abs(ahead / rad))
        assert(lead <= 45 + 1e-8)
        assert.equal(e.phase, fast ? 'roll' : null)
        if (!fast || !burst) assert.equal(e.ceiling, 1)
        if (i === 1 && fast && burst) assert.equal(e.ceiling, 3)
        if (first === null) {
          progress = Math.max(progress, (sign * delta) / rad)
          if (progress >= 45) first = i * dt
        }
        drift = Math.max(drift, p.xyz.length())
        speed = Math.max(speed, p.velocity.length())
      }
      near(rate, sign * (fast ? 63 : 42))
      assert(drift <= s.positionLimit && p.velocity.length() <= s.velocityLimit)
      roll.push({
        mode,
        action,
        camera_deg_s: rate,
        lead_deg: lead,
        first_45_s: first,
        progress_deg: progress,
        offset_m: drift,
        peak_speed_m_s: speed,
        final_speed_m_s: p.velocity.length(),
        peak_port: e.peakFraction,
        reserve: e.burst?.read(),
      })
      save()
    }
    // Same final sight in all three cases, removing input gain as a
    // confounder. The actuator can legitimately prefer an unpowered path.
    const { s, p, advance, save } = scenario('look-' + mode, burst)
    const e = p.manifold
    if (fast) s.press('boost')
    const gain = fast ? 1.5 : 1
    s.lookInput((-65 * rad) / gain, (30 * rad) / gain)
    let held = null,
      drift = 0
    for (let i = 1; i <= frames(18); i++) {
      advance()
      if (i === 1) assert.equal(e.ceiling, fast && burst ? 3 : 1)
      drift = Math.max(drift, p.xyz.length())
      if (s.aiming <= 0.5 && p.w.length() <= 0.5 * rad && p.velocity.length() <= s.velocityLimit)
        held ??= i
      else held = null
    }
    assert(drift <= s.positionLimit)
    look.push({
      mode,
      settled_s: held && s.frames - held >= frames(0.5) ? held * dt : null,
      offset_m: drift,
      peak_port: e.peakFraction,
      reserve: e.burst?.read(),
    })
    save()
  }
  return { spec: burstSpec, roll, look }
}
