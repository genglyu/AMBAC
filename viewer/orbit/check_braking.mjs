// Compare old and new pilots on identical key streams. No state except
// the command itself is handed from one simulator to the other.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { pathToFileURL } from 'node:url'
import { isDeepStrictEqual } from 'node:util'
import { dirname, join } from 'node:path'
import { record } from './check_exchange.mjs'
import { Burn } from './burn.js'
import { Sortie, replay } from './mission.js'
import { measureStop } from './check_stop.mjs'
import { dt } from './mechanics.js'

const [input, key, group, goals, reference, output] = process.argv.slice(2)
const base = JSON.parse(readFileSync(input)).vehicles[key]
const cases = JSON.parse(readFileSync(goals))
const { Sortie: Previous } = await import(pathToFileURL(join(reference, 'mission.js')))
const { Burn: PriorBurn } = await import(pathToFileURL(join(reference, 'burn.js')))
// Match the historical controller at its rated output. Automatic
// bursts have their own paired runs and must not affect this comparison.
function rated(Controller) {
  return Controller === Previous
    ? new Previous(base)
    : new Sortie(base, false, 0.2, undefined, undefined, undefined, false)
}
function release(Controller, actions, boost, target, practice = true) {
  const s = rated(Controller)
  if (!practice) s.pilot.actionBook = null
  if (boost) s.press('boost')
  for (const action of actions) s.press(action)
  while (s.frames < Math.round(15 / dt) && s.pilot.velocity.length() < target) s.tick()
  for (const [i, action] of actions.entries()) {
    s.release(action)
    if (i < actions.length - 1) assert.equal(s.released, null)
  }
  s.release('boost')
  return s
}
function initial(s) {
  const p = s.pilot
  return {
    tick: s.frames,
    speed: p.velocity.length(),
    brake: s.released[0].brake,
    velocity: p.velocity.toArray(),
    spin: p.w.toArray(),
    momentum: p.H.toArray(),
    R: p.R.toArray(),
    q: p.q.slice(),
    dq: p.dq.slice(),
    position: p.xyz.toArray(),
    impulse: p.impulse,
    work: p.power.positiveJ,
  }
}
function observe(s) {
  const p = s.pilot
  const result = measureStop(p, () => s.tick())
  const decisions = p.selections.filter((d) => d.choice.task === 'brake')
  for (const { choice, candidates } of decisions) {
    assert.equal(candidates.length, choice.eligible)
    assert(candidates.every((c) => c.score >= choice.score - 1e-7))
    assert(choice.tested >= choice.eligible)
  }
  const faults = p.power.violations + p.power.reserveFaults
  for (const t of [result.first, result.held]) assert(t === null || t > 0)
  return {
    ...result,
    faults,
    profiles: decisions.filter((d) => d.choice.seed).length,
    used: decisions.map((d) => [d.choice.seed ?? null, d.choice.sample]),
  }
}

function paired({ actions, boost, target }, index) {
  const old = release(Previous, actions, boost, target)
  const s = release(Sortie, actions, boost, target)
  const source = initial(s)
  const original = initial(old)
  if (original.speed < target && source.speed >= target && source.brake) {
    // A newly achievable launch has no old release state. Never credit
    // the original controller with braking in zero seconds from rest.
    const p = s.pilot
    const along = p.velocity.dot(p.wanted)
    assert(along > 0 && p.velocity.x < 0 && p.velocity.z < 0)
    const drift = p.velocity.clone().cross(p.wanted).length() / along
    const status = p.burn?.phase
    assert.equal(status, boost ? 'outside' : 'closest')
    assert(drift > s.tolerance && p.response.segment.angle < 32)
    const angle = p.response.segment.angle
    const first = p.response.segment.first
    assert(first > 0)
    const after = observe(s)
    return {
      index,
      source,
      original,
      reason: 'reference_did_not_launch',
      status,
      drift,
      first,
      angle,
      after,
    }
  }
  const reason =
    source.speed < target ? 'target_not_reached' : !source.brake ? 'above_threshold' : null
  if (reason) return { index, source, reason }
  assert(original.brake && original.speed >= target)
  // Keep the ordinary flight, even when it reached a different release
  // state. For the separate braking-only comparison replay the old
  // approach with the current pilot, then restore the current allocator
  // before the first braking tick. This test runs in its own process.
  let matched = s,
    actual
  if (!isDeepStrictEqual(original, source)) {
    actual = { source, result: observe(s) }
    const adapt = Burn.prototype.adapt
    try {
      Burn.prototype.adapt = PriorBurn.prototype.adapt
      matched = release(Sortie, actions, boost, target, false)
      delete matched.pilot.actionBook
    } finally {
      Burn.prototype.adapt = adapt
    }
  }
  assert.deepEqual(initial(matched), original)
  const before = observe(old),
    after = observe(matched)
  if (index === 0) {
    const log = s.report()
    assert.deepEqual(replay(base, JSON.parse(JSON.stringify(log))).report(), log)
  }
  return { index, source: original, before, after, actual }
}

// The interrupt scripts cover short and long paths on both vehicles.
// Include the last few frames, while a braking transfer is still active.
function interrupt({ action, boost, phase, fraction, command }) {
  const s = release(Sortie, [action], boost, 0.39),
    p = s.pilot
  const current = () => (phase === 'approach' ? p.burn?.approach : p.hold?.recovery?.timed)
  const progress = () => (phase === 'approach' ? p.burn?.approachTick : p.hold?.recovery?.tick)
  for (let i = 0; i < Math.round(40 / dt); i++) {
    s.tick()
    if (current() && progress() >= fraction * current().length) break
  }
  const old = current()
  assert(old && progress() >= fraction * old.length, 'missing interrupt point')
  const tick = s.frames
  if (command === 'gaze') s.gaze(0.31, -0.17)
  else s.press(command)
  const [lo, hi] = p.src.motors.urdf_bounds_rad
  let travel = 0,
    rate = 0,
    accel = 0,
    stale = 0
  for (let i = 0; i < 500; i++) {
    const dq = p.dq.slice()
    s.tick()
    if (current() === old) stale++
    for (let j = 0; j < p.q.length; j++) {
      travel = Math.max(travel, p.q[j] - hi[j], lo[j] - p.q[j])
      rate = Math.max(rate, Math.abs(p.dq[j]) / p.power.maxRate[j])
      accel = Math.max(accel, Math.abs(p.dq[j] - dq[j]) / (dt * p.power.maxAccel[j]))
    }
  }
  const faults = p.power.violations + p.power.reserveFaults
  assert([travel, rate, accel].every(Number.isFinite))
  return { tick, stale, travel, rate, accel, faults }
}
// Positive projection is distinct from respecting a drift cone. Count
// both, including directions where only a poor approximation is possible.
function launch({ actions, boost }, idle = 0, Controller = Sortie, poses = null) {
  const s = rated(Controller),
    p = s.pilot
  for (let i = 0; i < idle; i++) s.tick()
  if (boost) s.press('boost')
  for (const action of actions) s.press(action)
  let along = 0,
    first = null
  for (let i = 1; i <= Math.round(20 / dt); i++) {
    s.tick()
    if (poses) poses.push(record(p))
    along = p.velocity.dot(p.wanted)
    if (along > 1e-5) first ??= i * dt
    if (along >= 0.05) break
  }
  const drift = along > 0 ? p.velocity.clone().cross(p.wanted).length() / along : null
  return {
    first,
    reached: along >= 0.05 ? (s.frames - idle) * dt : null,
    along,
    drift,
    within: drift !== null && drift <= s.tolerance,
    velocity: p.velocity.toArray(),
    faults: p.power.violations + p.power.reserveFaults,
  }
}

function direction(test, i) {
  const poses = ['rx78', 'zaku'].includes(key) ? [] : null
  const result = launch(test, 0, Sortie, poses)
  if (poses)
    writeFileSync(join(dirname(output), 'poses', key + '-' + i + '.json'), JSON.stringify(poses))
  if (key === 'ball' && test.actions.join('+') === 'back+down') {
    for (const idle of [1, 31, 119]) assert.deepEqual(launch(test, idle), result)
  }
  return { ...result, previous: launch(test, 0, Previous) }
}
// C is a position request. Keep the original 150 s window, 10 s final
// hold and 25 cm / 5 cm/s limits. Report starts already in range
// separately, without a zero completion time.
function positionHold({ actions, ticks, fast, burst, speed }) {
  const s = new Sortie(base, false, 0.2, undefined, undefined, undefined, burst)
  const p = s.pilot
  if (fast) s.press('boost')
  for (const action of actions) s.press(action)
  if (speed) for (const branch of s.flights) branch.velocity.fromArray(speed)
  for (let i = 0; i < ticks; i++) s.tick()
  s.clearKeys()
  s.press('park')
  s.release('park')
  const initial = p.velocity.length()
  let peak = 0,
    excess = 0,
    since = initial <= 0.05 ? 0 : null
  const n = Math.round(150 / dt)
  for (let i = 1; i <= n; i++) {
    s.tick()
    const distance = p.xyz.distanceTo(s.position)
    peak = Math.max(peak, distance)
    if (distance <= 0.25 && p.velocity.length() <= 0.05) since ??= i
    else since = null
    if (
      p.manifold.peakFraction > 3 + 1e-8 ||
      p.manifold.ceiling > 1 ||
      p.manifold.burst?.last > 1 + 1e-8
    )
      excess++
  }
  const accepted = since !== null && n - since >= Math.round(10 / dt)
  assert.equal(accepted, p.station.held)
  return {
    initial,
    peak,
    accepted,
    stayed: since === 0,
    entry_s: accepted && since > 0 ? since * dt : null,
    excess,
    faults: p.power.violations + p.power.reserveFaults,
    final_m: p.xyz.distanceTo(s.position),
    final_m_s: p.velocity.length(),
  }
}
const rows =
  group === 'directions'
    ? cases.map(direction)
    : group.startsWith('return-')
      ? cases.map(positionHold)
      : group.startsWith('switch')
        ? cases.map(interrupt)
        : cases.map((c, i) => paired(c, i))
writeFileSync(output, JSON.stringify({ key, group, rows }))
