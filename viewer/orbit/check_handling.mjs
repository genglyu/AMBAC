// Manual input scripts for the installed vehicle. Run one process per
// model. The only synthetic initial condition is a common inertial drift
// in the roll group. All angular momentum comes from simulated actions.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { Sortie, replay, defaultReleaseSpeed } from './mission.js'
import { dt, rad } from './mechanics.js'
import { SpinBrake } from './couple.js'
import { record } from './check_exchange.mjs'
import { thrustScales } from './propulsion.js'

const [input, key, output, folder] = process.argv.slice(2)
const base = JSON.parse(readFileSync(input)).vehicles[key]
const armed = ['rx78', 'zaku'].includes(key)
const frames = (time) => Math.round(time / dt)
const taps = (s, action) => {
  s.press(action)
  s.release(action)
}
const peak = (a) => Math.max(0, ...a.map(Math.abs))
const valid = (s) => {
  const p = s.flights[0]
  assert.equal(p.power.violations, 0)
  assert.equal(p.power.reserveFaults, 0)
  assert(p.velocity.toArray().concat(p.q, p.dq, p.H.toArray()).every(Number.isFinite))
  for (const record of p.selections) {
    assert.equal(record.candidates.length, record.choice.eligible)
    assert(Number.isFinite(record.choice.score))
    assert(record.candidates.every((r) => r.score >= record.choice.score - 1e-7))
  }
}
function checkReplay(s) {
  const log = s.report()
  assert.deepEqual(replay(base, JSON.parse(JSON.stringify(log))).report(), log)
}
function scenario(id, scale = 1, speed = defaultReleaseSpeed) {
  const s = new Sortie(base, false, 0.2, undefined, undefined, undefined, scale, speed)
  const p = s.pilot,
    path = folder && armed ? [] : null
  const advance = (n = 1) => {
    for (let i = 0; i < n; i++) {
      s.tick()
      if (path) path.push(record(p))
    }
  }
  const save = () => {
    valid(s)
    if (path) writeFileSync(join(folder, key + '-' + id + '.json'), JSON.stringify(path))
  }
  return { s, p, advance, save }
}
const rows = {
  key,
  urdf: base.urdfHash,
  launch: [],
  prep: [],
  sight: [],
  turn: [],
  stop: [],
  coast: [],
  next: [],
  equipped: [],
}

// The latch belongs to the last flight key. Changing Shift, a camera
// look or one of two flight inputs must not synthesize another release.
for (const speed of [0.99, 1, 1.01]) {
  const s = new Sortie(base)
  for (const p of s.flights) p.velocity.set(0.6 * speed, 0.8 * speed, 0)
  s.press('forward')
  s.press('rollLeft')
  s.release('forward')
  assert.equal(s.released, null)
  s.release('rollLeft')
  assert.equal(s.released[0].brake, speed < 1)
  const mark = s.released
  taps(s, 'boost')
  s.press('look')
  s.gaze(0.01, 0)
  assert.equal(s.released, mark)
  s.release('look')
  assert.equal(s.released, null)
  taps(s, 'back')
  s.setRelease(0)
  assert.equal(s.released, null)
  taps(s, 'rollRight')
  assert.equal(s.released, null)
}
{
  const s = new Sortie(base),
    p = s.pilot
  taps(s, 'pure')
  p.velocity.set(0.22, 0, 0)
  // Capture the injected initial state before checking isolation.
  p.setPure(true)
  taps(s, 'back')
  for (let i = 0; i < 120; i++) s.tick()
  assert.equal(p.impulse, 0)
  assert.equal(p.velocity.x, 0.22)
  assert.equal(p.H.length(), 0)
  taps(s, 'trim')
  assert(!s.preparing)
}
{
  const s = new Sortie(base)
  taps(s, 'trim')
  s.tick()
  if (s.preparing) {
    taps(s, 'trim')
    assert.equal(s.preparations.at(-1).result, 'cancelled')
  }
  taps(s, 'trim')
  s.gaze(0.03, 0.01)
  assert(!s.preparing)
  checkReplay(s)
}

const switches = [false, true]
// Perturb a live continuation while its alternate path is still being
// checked. No stale tail may be applied. Keep impulse accounting even
// when the intervention switches the control mode.
if (key === 'oggo') {
  for (const action of ['keep', 'redirect', 'pure', 'boost', 'brake', 'weights']) {
    const { s, p, advance, save } = scenario('splice-' + action)
    let interrupted = false
    for (let i = 0; i < frames(18); i++) {
      if (i < 102 && i % 2 === 0) s.gaze((-85 * rad) / 51, 0)
      if (!interrupted && p.sweep?.update) {
        interrupted = true
        if (action === 'redirect') s.gaze(0.43, -0.28)
        if (action === 'pure') taps(s, 'pure')
        if (action === 'boost') s.press('boost')
        if (action === 'brake') s.press('stabilize')
        if (action === 'weights') s.setBias([80, 5, 5, 10])
      }
      advance()
    }
    assert(interrupted)
    assert.equal(
      p.selections.some((x) => x.choice.continuation),
      action === 'keep',
    )
    if (action === 'keep') {
      assert(s.aiming < 0.5 && p.w.length() < 0.5 * rad)
      assert.equal(p.impulse, 0)
      assert.equal(p.velocity.length(), 0)
      checkReplay(s)
    }
    if (action === 'pure') assert.equal(p.ballistic().impulse_Ns, 0)
    save()
  }
}
for (const fast of switches) {
  for (const scale of thrustScales) {
    const { s, p, advance, save } = scenario('w-' + scale + '-' + fast, scale)
    assert.equal(s.src.supply, base.supply * scale)
    assert.equal(s.src.manifold, base.manifold * scale)
    assert.deepEqual(
      s.src.ports.map((b) => b.cap),
      base.ports.map((b) => scale * b.cap),
    )
    assert.deepEqual(s.src.motors, base.motors)
    if (fast) s.press('boost')
    s.press('forward')
    advance(frames(6))
    const r = p.response.read()
    assert(r.gain_m_s > 0 && r.onset_s >= dt)
    rows.launch.push({
      fast,
      scale,
      onset: r.onset_s,
      one: r.add_1m_s_s,
      gain: r.gain_m_s,
      off: r.added_lateral_m_s,
      source: r.motion_source,
      early: r.early_thrust_s,
      impulse: r.impulse_Ns,
      work: r.work_J,
      approximate: r.boost_unavailable,
    })
    if (scale === 2 && fast) checkReplay(s)
    save()
  }
  for (const yaw of [0, 30, -30, 90]) {
    const { s, p, advance, save } = scenario('x-' + yaw + '-' + fast)
    if (fast) s.press('boost')
    if (yaw) s.gaze(-yaw * rad, 0)
    taps(s, 'trim')
    for (let i = 0; s.preparing && i < frames(60); i++) advance()
    const r = s.preparations.at(-1)
    assert(
      r.duration_s >= dt &&
        r.dv_m_s <= s.velocityLimit + 1e-8 &&
        r.offset_m <= s.positionLimit + 1e-8,
    )
    s.press('forward')
    advance(frames(0.5))
    const v = p.response.read()
    if (!yaw) {
      assert.equal(r.result, 'primed')
      assert.equal(v.onset_s, dt)
      assert.equal(v.motion_source, 'revalidated')
      assert.equal(v.from_preparation_s, r.duration_s + dt)
    }
    if (yaw === 90 && !fast) checkReplay(s)
    rows.prep.push({ yaw, fast, ...r, onset: v.onset_s, total: v.from_preparation_s })
    save()
  }
  for (const yaw of [30, -23, 46]) {
    const { s, p, advance, save } = scenario('view-' + yaw + '-' + fast)
    if (fast) s.press('boost')
    s.press('forward')
    const turn = frames(0.6)
    for (let i = 0; i < frames(6); i++) {
      if (i < turn) s.gaze((-yaw * rad) / turn, 0)
      advance()
    }
    const forward = new Vector3(1, 0, 0).applyQuaternion(s.camera)
    const gain = p.velocity.dot(forward),
      off = p.velocity.clone().cross(forward).length()
    rows.sight.push({
      yaw,
      fast,
      gain,
      off,
      error: s.aiming,
      source: p.selections.at(-1)?.motion_source ?? null,
    })
    save()
  }
}

// Hold for the entire observation interval so a short crossing of the
// target cannot masquerade as completion. A missed gate stays null.
const sweeps = [
  [30, 0.6],
  [90, 2],
  [-90, 2],
  [-30, 0.6],
  [15, 0.6],
  [60, 1.2],
  [45, 0.7],
  [10, 0.2],
  [90, 0.5],
  [90, 1.5],
  [30, 0.5, 1],
  [90, 2, 1],
  [-30, 0.6, 1],
  [-90, 2, 1],
  [45, 1, 0.5],
  [90, 2, 0.5],
]
for (const [index, [angle, seconds, pitch = 0]] of sweeps.entries()) {
  const { s, p, advance, save } = scenario('turn-' + index)
  const n = frames(seconds)
  let first = null,
    held = null,
    quiet = 0,
    longest = 0
  for (let i = 0; i < frames(18); i++) {
    if (i < n && i % 2 === 0)
      s.gaze((-2 * angle * rad * (1 - pitch)) / n, (2 * angle * rad * pitch) / n)
    advance()
    const spin = p.w.length() / rad
    if (spin > 0.5) first ??= s.seconds
    quiet = first && s.aiming > 3 && spin < 0.5 ? quiet + 1 : 0
    longest = Math.max(longest, quiet)
    if (i + 1 >= n && s.aiming <= 0.5 && spin <= 0.5) held ??= s.seconds
    else held = null
  }
  const safe = p.deviation.all().every((x) => x.within_limits)
  rows.turn.push({
    angle,
    seconds,
    pitch,
    first,
    settled: safe && held && held <= 17.5 ? held : null,
    longest_pause: longest * dt,
    final_angle: s.aiming,
    final_spin: p.w.length() / rad,
    safe,
    sources: p.selections.map((x) => x.motion_source),
  })
  save()
}

// Six directions, two held-out speeds and the launch cases used during
// tuning. Test the measured release speed, not just the trigger level.
for (const axis of ['forward', 'back', 'left', 'right', 'up', 'down'])
  for (const fast of switches)
    for (const target of axis === 'forward'
      ? [0.015, 0.12, 0.3, 0.5, 0.83, 0.08, 0.39]
      : [0.08, 0.39]) {
      const { s, p, advance, save } = scenario('stop-' + axis + '-' + target + '-' + fast)
      if (fast) s.press('boost')
      s.press(axis)
      while (s.frames < frames(15) && p.velocity.length() < target) advance()
      const start = s.seconds,
        initial = p.velocity.length(),
        x = p.xyz.clone(),
        impulse = p.impulse
      s.release(axis)
      s.release('boost')
      assert(initial >= target && initial < defaultReleaseSpeed && s.released[0].brake)
      const ready = p.src.q0.slice()
      p.chain.command(ready)
      let held = null,
        first = null,
        far = 0
      for (let i = 1; i <= frames(65); i++) {
        advance()
        const spin = p.w.length() / rad
        if (p.velocity.dot(p.force) < -1e-8) first ??= i * dt
        const pose = peak(ready.map((x, j) => x - p.q[j])) / rad
        if (
          p.velocity.length() < 0.005 &&
          spin < 0.5 &&
          peak(p.dq) < 0.6 * rad &&
          pose < 0.2 &&
          p.hold?.settling &&
          !p.returning
        )
          held ??= i
        else held = null
        far = Math.max(far, x.distanceTo(p.xyz))
        if (held && i - held >= frames(0.5)) break
      }
      const result = held && s.seconds - start - held * dt >= 0.5 - 1e-9 ? held * dt : null
      rows.stop.push({
        axis,
        fast,
        target,
        initial,
        first,
        held: result,
        residual: p.velocity.length(),
        distance: far,
        impulse: p.impulse - impulse,
        refit: p.selections.some((d) => d.choice.task === 'brake' && d.choice.refit),
      })
      if (axis === 'forward' && !fast && target === 0.39) checkReplay(s)
      save()
    }

function roll(kind, right, fast, time, label) {
  const test = scenario(label, 1, 0.25)
  const { s, p, advance } = test
  if (kind === 'chord') s.press('forward')
  else for (const pilot of s.flights) pilot.velocity.set(3, 2, -1)
  const side = right ? 'rollRight' : 'rollLeft'
  if (fast) s.press('boost')
  s.press(side)
  advance(frames(time))
  s.release('forward')
  s.release(side)
  s.release('boost')
  assert.equal(s.released[0].brake, p.velocity.length() < 0.25)
  return test
}
// Holding time rather than a prescribed roll rate controls the state
// at release. Run the same pilots twice. Suppress only the leg-pose
// refit in the comparator, leaving the rest of the control law intact.
function coast(test, fixed) {
  const { s, p, advance, save } = test
  const start = p.xyz.clone(),
    v = p.velocity.clone(),
    w = p.w.length() / rad
  const impulse = p.impulse,
    work = p.power.positiveJ,
    index = p.selections.length
  let dx = 0,
    dv = 0,
    peakRate = 0,
    held = null,
    success = false
  const refit = SpinBrake.prototype.trim
  try {
    if (fixed)
      SpinBrake.prototype.trim = function* () {
        return null
      }
    for (let i = 1; i <= frames(20); i++) {
      advance()
      dx = Math.max(dx, p.xyz.distanceTo(start.clone().addScaledVector(v, i * dt)))
      dv = Math.max(dv, p.velocity.distanceTo(v))
      const rate = p.w.length() / rad
      peakRate = Math.max(peakRate, rate)
      if (rate < 0.5 && peak(p.dq) < 0.6 * rad) held ??= i
      else held = null
      if (held && i - held >= frames(0.6) && !p.despin) {
        success = true
        break
      }
    }
  } finally {
    SpinBrake.prototype.trim = refit
  }
  assert(dx < 1e-7 && dv < 1e-8, key + ' changed the inertial path on high speed release')
  save()
  const choices = p.selections.slice(index).filter((x) => x.choice.task === 'despin')
  return {
    initial_spin: w,
    already_quiet: w < 0.5,
    held: success && w >= 0.5 ? held * dt : null,
    peak: peakRate,
    final_spin: p.w.length() / rad,
    dx,
    dv,
    impulse_per_kg: (p.impulse - impulse) / p.chain.mass,
    positive_J: p.power.positiveJ - work,
    poses: choices.length,
    refits: choices.filter((x) => x.choice.refit).length,
  }
}
const durations = [2.5, 4.2, 5.4, 6, 7.1, 9.55]
const holdout = [3.1, 3.8, 4.85, 5.75, 6.25, 7.85, 8.65, 10.2]
for (const kind of ['roll', 'chord'])
  for (const right of switches)
    for (const fast of switches)
      for (const time of armed ? durations.concat(holdout) : durations) {
        const id = ['coast', kind, +right, +fast, time].join('-')
        const test = roll(kind, right, fast, time, id)
        const row = {
          kind,
          right,
          fast,
          time,
          holdout: holdout.includes(time),
          initial: test.p.velocity.length(),
        }
        rows.coast.push(row)
        if (test.s.released[0].brake) continue
        const initialState = [
          ...test.p.q,
          ...test.p.dq,
          ...test.p.H.toArray(),
          ...test.p.R.toArray(),
          ...test.p.velocity.toArray(),
        ]
        row.online = coast(test, false)
        if (armed) {
          const paired = roll(kind, right, fast, time, id + '-fixed')
          assert.deepEqual(
            [
              ...paired.p.q,
              ...paired.p.dq,
              ...paired.p.H.toArray(),
              ...paired.p.R.toArray(),
              ...paired.p.velocity.toArray(),
            ],
            initialState,
          )
          assert(Math.abs(paired.p.velocity.length() - row.initial) < 1e-11)
          row.fixed = coast(paired, true)
          assert.equal(row.fixed.initial_spin, row.online.initial_spin)
        }
        if (time === 6 && kind === 'chord' && right && !fast) checkReplay(test.s)
      }

if (armed)
  for (const kind of ['roll', 'chord'])
    for (const right of switches)
      for (const fast of switches)
        for (const time of [4.25, 6.4])
          for (const command of ['forward', 'weapon', 'trim', 'look']) {
            const id = ['next', kind, +right, +fast, time, command].join('-')
            const { s, p, advance, save } = roll(kind, right, fast, time, id)
            assert(!s.released[0].brake)
            for (let i = 0; i < frames(20); i++) {
              advance()
              if (!p.despin && peak(p.dq) < 0.6 * rad) break
            }
            const item = p.chain.current
            if (command === 'forward') s.press('forward')
            else if (command === 'look') s.gaze(-0.57, 0.2)
            else taps(s, command)
            let ok = false,
              held = null
            for (let i = 1; i <= frames(command === 'trim' ? 60 : 18); i++) {
              advance()
              if (command === 'forward') ok = p.response.read()?.gain_m_s > 0.02
              if (command === 'weapon') ok = p.chain.current !== item && !p.chain.change
              if (command === 'trim') ok = s.preparations.at(-1)?.result === 'primed'
              if (command === 'look') ok = s.aiming < 0.5 && p.w.length() < 0.5 * rad
              if (ok) held ??= i
              else held = null
              if ((command === 'trim' && !s.preparing) || (held && i - held >= frames(0.5))) break
            }
            rows.next.push({ kind, right, fast, time, command, elapsed: held ? held * dt : null })
            save()
          }

// Test the second weapon through normal roll/translation, interruption
// and a switch back. FCL checks the actual integrated path, not the seed.
if (armed) {
  for (const action of ['forward', 'back', 'left', 'right', 'up', 'down', 'rollLeft', 'rollRight'])
    for (const [ticks, finish, rest, boost] of [
      [1300, 'release', false, false],
      [232, 'weapon', false, false],
      [529, 'weapon', false, false],
      [1300, 'weapon', true, false],
      [529, 'hold', false, false],
      [1300, 'hold', true, true],
    ]) {
      const { s, p, advance, save } = scenario(['equipped', action, ticks, finish].join('-'))
      taps(s, 'weapon')
      while (p.chain.change && s.frames < 1800) advance()
      assert.equal(p.chain.current, p.chain.kit.order[1])
      if (rest) {
        taps(s, 'hold')
        advance(300)
      }
      if (boost) s.press('boost')
      s.press(action)
      advance(ticks)
      const speed = p.velocity.length()
      const angle = p.R.angleTo(s.target) / rad
      s.release(action)
      if (boost) s.release('boost')
      if (finish !== 'release') taps(s, finish)
      advance(1900)
      assert(!p.chain.change)
      assert.equal(p.chain.current, p.chain.kit.order[finish === 'weapon' ? 0 : 1])
      rows.equipped.push({ action, ticks, finish, rest, boost, speed, angle })
      save()
    }
}

writeFileSync(
  output,
  JSON.stringify(rows, (_, v) => (typeof v === 'number' ? Number(v.toPrecision(10)) : v)) + '\n',
)
console.log(
  key,
  Object.fromEntries(
    Object.entries(rows)
      .filter(([, v]) => Array.isArray(v))
      .map(([k, v]) => [k, v.length]),
  ),
)
