// Independent input scripts for the equipped 120 Hz pilot. Keep failed or
// out-of-cone commands in the denominator. Raw trajectory logs stay local.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { Sortie, rollLead, replay, defaults, assign, keymap } from './mission.js'
import { criteria, defaultBias, loss, translationCost, normalizeBias } from './loss.js'
import { Attitude } from './rotation.js'
import { dt, rad } from './mechanics.js'
import { Pilot } from './pilot.js'
import { Deviation } from './deviation.js'
import { TurnMeasure } from './metrics.js'

const [file, key, out] = process.argv.slice(2)
const src = JSON.parse(readFileSync(file)).vehicles[key]
const V = (...a) => new Vector3(...a),
  Q = () => new Attitude()
const keys = {
  W: 'forward',
  S: 'back',
  A: 'left',
  D: 'right',
  U: 'up',
  N: 'down',
  Q: 'rollLeft',
  E: 'rollRight',
  X: 'boost',
}
const axes = { W: V(1), S: V(-1), A: V(0, 1), D: V(0, -1), U: V(0, 0, 1), N: V(0, 0, -1) }
const near = (a, b, eps = 1e-8) => assert(Math.abs(a - b) <= eps, String(a) + ' != ' + b)
const ticks = (s, seconds) => {
  for (let i = 0; i < Math.round(seconds / dt); i++) s.tick()
}
const tap = (s, k) => {
  s.press(k)
  s.release(k)
}
const score = (row, weights = criteria.weights, mass) => {
  const { angle_deg, positive_J, impulse_Ns, duration_s: t, response_s: r } = row
  const expected =
    (weights.attitude * angle_deg) / 30 +
    (weights.work * positive_J) / src.motors.combined_W +
    (weights.fuel * impulse_Ns) / mass +
    (weights.time * (0.65 * t + 0.35 * r)) / 3
  near(
    Object.values(row.components).reduce((a, b) => a + b),
    expected,
  )
  near(
    row.score,
    row.objective === 'balanced'
      ? expected
      : row.objective === 'gain' && row.gain_m_s > 0
        ? -row.gain_m_s
        : t,
  )
  near(row.equivalent_kg, impulse_Ns / src.propellant.effective_m_s)
}
function ranking(p) {
  for (const { choice, candidates, weights } of p.selections) {
    assert(choice.eligible >= 1)
    assert.equal(candidates.length, choice.eligible)
    for (const a of [choice, ...candidates]) {
      score(a, weights || undefined, p.chain.mass)
      assert.equal(a.objective, choice.objective)
      assert(choice.score <= a.score + 1e-10)
    }
  }
}
const result = {
  vehicle: key,
  urdf: src.urdfHash,
  dt_s: dt,
  criteria,
  axes: [],
  reversal: [],
  chords: [],
  turns: [],
  stops: [],
  pure: [],
}
assert.equal(defaults.stabilize, 'Mouse0')
assert.equal(defaults.pure, 'KeyB')
const old = { ...defaults, forward: 'KeyB', left: 'Mouse0' }
delete old.pure
delete old.stabilize
const loaded = keymap(old)
assert.equal(loaded.forward, 'KeyB')
assert.equal(new Set(Object.values(loaded)).size, Object.keys(defaults).length)
const switched = assign(defaults, 'stabilize', 'Mouse2').bindings
assert.equal(switched.look, 'Mouse0')
assert.deepEqual(keymap(switched), switched)
assert.throws(() => normalizeBias([0, 0, 0, 0]))
assert.deepEqual(normalizeBias(defaultBias), criteria.weights)
const a = { angle: 1, positive: 0.01 * src.motors.combined_W, impulse: 0, seconds: 3 }
const b = { angle: 50, positive: src.motors.combined_W * 2, impulse: src.mass * 2, seconds: 2 }
for (const fast of [false, true]) {
  assert.equal(loss(src, src.mass, a, fast).score > loss(src, src.mass, b, fast).score, fast)
  const short = { time: 1, along: 1, angle: 1, peak: 2, positive_J: 100, total_N: src.mass }
  const long = { ...short, time: 3, along: 2.1, total_N: 3 * src.mass }
  assert.equal(
    translationCost(src, src.mass, short, fast).score >
      translationCost(src, src.mass, long, fast).score,
    fast,
  )
}
// A diagonal residual cannot consume the full velocity budget twice.
{
  const d = new Deviation(),
    p = new Pilot(src)
  p.passive = false
  d.begin(p, { positionLimit: 2, velocityLimit: 0.05 })
  near(d.scale(V(0.04, 0.04, 0), 1), 0.05 / Math.hypot(0.04, 0.04), 1e-6)
  d.active.dv.set(0.04, 0, 0)
  d.begin(p, { positionLimit: 2, velocityLimit: 0.05, roll: 1, boost: true })
  near(d.scale(V(0, 0.05, 0), 1), 0.6, 1e-6)
}
const verify = (p) => {
  assert.equal(p.power.violations, 0)
  assert(p.power.peak <= src.motors.combined_W + 1e-4)
  assert(p.power.jointPeak <= src.motors.joint_W + 1e-4)
  assert(p.manifold.peakFraction <= (p.manifold.burst?.maximum ?? 1) + 1e-8)
  assert((p.manifold.burst?.maximum ?? 1) <= 3 + 1e-8)
}
function drive(code, boost, tolerance = 0.2, bias = defaultBias) {
  const pilot = new Pilot({ ...src, weights: normalizeBias(bias) })
  const local = axes[code],
    control = { target: Q(), local, boost, tolerance, track: false }
  let concurrent = 0,
    badCone = 0,
    reverse = 0,
    peakSide = 0
  const v = V(),
    x = V()
  for (let i = 0; i < 720; i++) {
    pilot.step(control)
    const u = pilot.force.dot(local)
    const off = pilot.force.clone().addScaledVector(local, -u).length()
    if (u < -1e-7) reverse++
    if (u > 0.001) peakSide = Math.max(peakSide, off / u)
    if (boost && !pilot.burn.fallback && off > u * tolerance + 1e-7) badCone++
    if (pilot.manifold.total > 1 && pilot.dq.some((x) => Math.abs(x) > 1e-5)) concurrent++
    x.addScaledVector(v, dt).addScaledVector(pilot.force, 0.5 * dt * dt)
    v.addScaledVector(pilot.force, dt)
  }
  near(x.distanceTo(pilot.xyz), 0)
  near(v.distanceTo(pilot.velocity), 0)
  verify(pilot)
  assert.equal(reverse, 0)
  assert.equal(badCone, 0)
  ranking(pilot)
  const m = pilot.response.read()
  assert(m.decision && m.gain_m_s > 0, key + ' ' + code + ' ' + tolerance)
  assert(m.decision.objective === (boost ? 'gain' : 'balanced'))
  assert(m.onset_s >= dt && m.onset_s <= 6)
  assert(m.last_spin_deg_s < 0.5)
  if (code === 'S') assert(m.max_attitude_deg < 32)
  if (boost && !m.boost_unavailable) assert(m.drift_ratio <= tolerance + 1e-7)
  const { candidates, ...info } = m
  return { code, concurrent_s: concurrent * dt, peak_ratio: peakSide, ...info }
}
for (const code of Object.keys(axes)) {
  const balanced = drive(code, false)
  result.axes.push(balanced)
  for (const limit of [0.05, 0.2, 0.5, 2]) {
    const quick = drive(code, true, limit)
    result.axes.push(quick)
  }
}
console.log(key, 'axial', result.axes.length)
for (const fast of [false, true]) {
  const s = new Sortie(src)
  s.reverseTest(fast)
  ticks(s, 18)
  assert(s.testDone)
  const log = s.report()
  assert.equal(log.completion_s, null)
  assert.deepEqual(replay(src, log).report(), log)
  verify(s.pilot)
  const segments = s.pilot.response.all()
  assert.equal(segments.length, 2)
  for (const [index, r] of segments.entries()) {
    near(r.start_s, index * 6)
    near(r.duration_s, index ? 12 : 6)
    if (r.onset_s !== null) assert(r.onset_s >= dt)
    if (r.t90_s !== null) assert(r.t90_s >= dt)
    if (r.velocity_reversal_s !== null) assert(r.velocity_reversal_s >= dt)
  }
  // Continue the same command outside the 18 s comparison. Never fill an
  // unobserved crossing in the original records with an extrapolation.
  const p = s.pilot
  const follow = {
    target: s.target,
    camera: s.camera,
    local: axes.S,
    track: false,
    boost: fast,
    tolerance: 0.2,
  }
  for (let tick = 0; tick < 120 * 68 && !p.response.segment.cross; tick++) p.step(follow)
  const ext = p.response.read()
  verify(p)
  result.reversal.push({
    fast,
    segments: segments.map(({ candidates, ...t }) => t),
    extended_s: ext.duration_s,
    extended_reversal_s: ext.velocity_reversal_s,
    extended_onset_s: ext.onset_s,
  })
}

for (const [name, bias, fast, budget] of [
  ['balanced', defaultBias, false, [0.5, 0.05]],
  ['fast', defaultBias, true, [0.5, 0.05]],
  ['tight', defaultBias, false, [0, 0]],
  ['fuel', [0, 0, 0, 100], false, [0.5, 0.05]],
  ['work', [0, 0, 100, 0], false, [0.5, 0.05]],
  ['angle', [0, 100, 0, 0], false, [0.5, 0.05]],
  ['time', [100, 0, 0, 0], false, [0.5, 0.05]],
  ['override', [0, 100, 0, 0], true, [0.5, 0.05]],
]) {
  const s = new Sortie(src, false, 0.2, ...budget, bias)
  s.reset(true, fast)
  ticks(s, 18)
  const p = s.pilot
  const log = s.report()
  const turn = log.turns[0]
  assert(turn.settled_s === null || turn.settled_s > 0)
  assert.equal(s.result(0), turn.settled_s)
  assert(turn.deviation.every((d) => d.within_limits))
  if (turn.cost) score(turn.cost, normalizeBias(bias), p.chain.mass)
  verify(p)
  ranking(p)
  assert(p.selections.every((e) => e.choice.objective === (fast ? 'time' : 'balanced')))
  if (name === 'balanced' || name === 'fast') {
    assert(turn.settled_s > 0)
    assert.deepEqual(replay(src, log).report(), log)
  }
  const end = {
    name,
    bias,
    fast,
    budget,
    ...turn,
    impulse_Ns: p.impulse,
    positive_J: p.power.positiveJ,
    end: p.R.toArray(),
    speed: p.velocity.length(),
    choices: p.selections.map((e) => e.choice),
  }
  if (name === 'override') {
    const other = result.turns.find((r) => r.name === 'fast')
    assert.deepEqual(other.end, end.end)
    assert.equal(other.impulse_Ns, end.impulse_Ns)
    assert.equal(other.positive_J, end.positive_J)
  }
  result.turns.push(end)
}
// Meter fixture, not a physical flight. The COM initially coasts at
// 4 m/s. A later excursion in three axes breaks a previously quiet tail.
{
  const p = new Pilot(src)
  p.velocity.set(4, 0, 0)
  p.passive = false
  const meter = new TurnMeasure(p, p.R)
  p.deviation.begin(p, {})
  const sample = (off) => {
    const next = V(4 + off, -off, off)
    p.force.subVectors(next, p.velocity).divideScalar(dt)
    p.xyz.addScaledVector(p.velocity, dt).addScaledVector(p.force, 0.5 * dt * dt)
    p.velocity.copy(next)
    p.counter++
    p.time = p.counter * dt
    p.deviation.sample(p, dt)
    meter.sample(p)
  }
  for (let i = 0; i < 64; i++) sample(0)
  near(meter.read(p).settled_s, dt)
  sample(0.03) // every component below 0.05, Euclidean norm above it
  assert.equal(meter.read(p).settled_s, null)
  for (let i = 0; i < 60; i++) sample(0)
  assert.equal(meter.read(p).settled_s, null)
  sample(0)
  near(meter.read(p).settled_s, 66 * dt)
  near(meter.read(p).angular_entry_s, dt)
}
if (key === 'ball') {
  // A real jet braking tail, measured again directly from inertial
  // velocities, independently of the turn meter and the price table.
  result.braking = []
  for (const axis of [4, 21])
    for (const limit of [0, 0.025, 0.05, 0.1]) {
      const s = new Sortie(src, false, 0.2, 0.5, limit, [0, 0, 100, 0])
      s.reset(true, false, axis)
      let angle = null,
        full = null
      for (let t = 1; t <= 2160; t++) {
        s.tick()
        const p = s.pilot
        if (p.turnError <= 0.5 * rad && p.w.length() <= 0.5 * rad) angle ??= t
        else angle = null
        if (angle && p.velocity.length() <= limit + 1e-10) full ??= t
        else full = null
      }
      const row = s.comparison()[0],
        c = s.pilot.selections[0].choice
      assert(full > 0 && full <= 2100 && c.source === 'replay')
      assert.equal(row.angular_entry_s, angle * dt)
      assert.equal(row.settled_s, full * dt)
      assert.equal(c.duration_s, row.settled_s)
      if (limit === 0.05) assert(full > angle)
      if (limit === 0.1) assert(full === angle)
      if (limit === 0) assert.equal(s.pilot.impulse, 0)
      result.braking.push({
        axis,
        limit,
        angular_entry_s: angle * dt,
        settled_s: full * dt,
        sample: c.sample,
      })
    }
}
console.log(key, 'reticle', result.turns.map((x) => x.settled_s?.toFixed(2) || '-').join('/'))
for (const code of [
  'WQ',
  'WQX',
  'WE',
  'WEX',
  'WQU',
  'WQUX',
  'WDUE',
  'WDUQX',
  'QDX',
  'SQX',
  'mouse',
  'mouseX',
  'view',
]) {
  const s = new Sortie(src),
    p = s.pilot
  const view = code === 'view',
    mouse = code.startsWith('mouse')
  if (view) {
    s.press('look')
    s.gaze(0.65, -0.28)
    s.press('forward')
    s.press('up')
    s.press('right')
  } else if (mouse) {
    s.press('forward')
    if (code.endsWith('X')) s.press('boost')
  } else for (const k of code) s.press(keys[k])
  let roll = 0,
    arc = 0,
    along = 0,
    bad = 0,
    off = 0,
    simultaneous = 0,
    fallback = 0
  const intended = V(),
    refpos = V(),
    extra = V()
  let peak = 0
  for (let tick = 0; tick < 120 * 12; tick++) {
    if (mouse && tick < 120 && tick % 3 === 0) s.gaze(0.75 * rad, 0.15 * rad)
    s.tick()
    if (view) near(s.target.angleTo(Q()), 0)
    const u = s.localInput().normalize().applyQuaternion(s.camera)
    // During a roll the displayed view is clamped a second time,
    // after stepping the body. The request uses the pre-step view.
    if (view || mouse || (!code.includes('Q') && !code.includes('E')))
      near(u.distanceTo(p.wanted), 0)
    if (!view && !mouse) roll = Math.max(roll, Math.abs(rollLead(p.R, s.camera) || 0) / rad)
    arc += (p.w.x * dt) / rad
    const projection = p.force.dot(p.wanted)
    const side = p.force.clone().cross(p.wanted).length()
    if (p.burn?.fallback) fallback++
    else if (s.pressed.has('boost') && side > projection * s.tolerance + 1e-7) bad++
    if (projection > 1e-5) {
      off = Math.max(off, side / projection)
      if (Math.abs(p.w.x) > rad) simultaneous += dt
    }
    along += projection * dt
    const a = p.deviation.reference
    refpos.addScaledVector(intended, dt).addScaledVector(a, 0.5 * dt * dt)
    intended.addScaledVector(a, dt)
    extra.copy(p.velocity).sub(intended)
    peak = Math.max(peak, p.xyz.distanceTo(refpos))
  }
  const d = p.deviation.read()
  near(d.terminal_m_s, extra.length())
  near(d.peak_m, peak)
  assert.equal(p.deviation.all().length, 1)
  assert(d.within_limits)
  verify(p)
  assert(roll <= 45 + 1e-7)
  if (bad) console.log('cone', key, code, bad)
  result.chords.push({
    code,
    peak_lead_deg: roll,
    roll_deg: arc,
    axial_m_s: along,
    ratio: off,
    peak_m: peak,
    extra_m_s: extra.length(),
    simultaneous_s: simultaneous,
    bad_cone_ticks: bad,
    outside_ticks: fallback,
    final_angle_deg: p.turnError / rad,
    overloads: p.power.violations,
  })
}
console.log(key, 'chords', result.chords.length)
for (const code of ['rest', 'moving', 'spinning']) {
  const s = new Sortie(src),
    p = s.pilot
  if (code === 'moving') {
    s.press('forward')
    ticks(s, 6)
    s.release('forward')
    assert(p.velocity.length() > 0)
  } else if (code === 'spinning') {
    // Explicit unassisted coast. The speed-sensitive release mode is
    // checked separately, including its real angular braking impulse.
    s.setRelease(0)
    s.press('rollRight')
    ticks(s, 6)
    s.release('rollRight')
    const impulse = p.impulse,
      v = p.velocity.clone(),
      h = p.H.clone()
    ticks(s, 1)
    near(p.impulse, impulse)
    near(p.velocity.distanceTo(v), 0)
    near(p.H.distanceTo(h), 0)
  }
  tap(s, 'pure')
  const memory = p.chain.mass
  tap(s, 'shield')
  tap(s, 'park')
  assert.equal(s.position, null)
  const entry = p.R.clone()
  s.setBias([60, 10, 20, 10])
  s.setTurnLimits(0.25, 0.025)
  s.setTolerance(0.35)
  s.press('forward')
  s.press('boost')
  s.gaze(0.52, 0.17)
  ticks(s, 7)
  s.press('rollRight')
  ticks(s, 3)
  s.clearKeys()
  ticks(s, 0.5)
  assert.equal(p.chain.mass, memory)
  const segment = p.ballistic()
  near(segment.impulse_Ns, 0)
  near(segment.max_dv_m_s, 0)
  near(segment.max_dH_Nms, 0)
  near(segment.max_error_m, 0)
  assert(p.manifold.ports.every((b) => b.force === 0))
  const change = entry.angleTo(p.R) / rad
  if (code === 'rest') assert(change > 1)
  verify(p)
  if (code === 'moving') {
    const record = s.report()
    assert.deepEqual(replay(src, record).report(), record)
  }
  result.pure.push({ code, ...segment, change_deg: change })
}
console.log(key, 'conservation')
for (const code of 'WSAXQ') {
  const p = new Pilot(src)
  if (code === 'X') p.velocity.set(2, 0.8, 0.3)
  else {
    const turn = code === 'Q'
    const control = { local: axes[code] || V(), target: Q(), roll: turn ? 1 : 0 }
    for (let i = 0; i < (turn ? 300 : 720); i++) {
      if (turn) control.target.setFromAxisAngle(axes.W, (i + 1) * 30 * dt * rad)
      p.step(control)
    }
  }
  const source = p.velocity.length()
  const command = {
    local: V(),
    target: Q(),
    position: p.xyz.clone(),
    stabilize: true,
    track: false,
  }
  let settled = null,
    peak = 0
  for (let i = 1; i <= 120 * 120; i++) {
    p.step(command)
    const speed = p.velocity.length()
    peak = Math.max(peak, p.xyz.distanceTo(command.position))
    if (speed <= 0.005 && p.w.length() <= 0.5 * rad && p.standard && !p.returning) settled ??= i
    else settled = null
  }
  const rest = src.rest.slice()
  p.chain.command(rest)
  const pose = Math.max(...p.q.map((x, j) => Math.abs(x - rest[j]))) / rad
  const accepted = settled !== null && settled > 0 && 120 - settled * dt >= 0.5 && pose < 0.2
  result.stops.push({
    code,
    initial_m_s: source,
    peak_m: peak,
    settled_s: accepted ? settled * dt : null,
    final_m_s: p.velocity.length(),
    spin_deg_s: p.w.length() / rad,
    joint_error_deg: pose,
  })
  verify(p)
}
writeFileSync(out, JSON.stringify(result, null, 2) + '\n')
assert(result.stops.every((r) => r.settled_s > 0))
assert(result.chords.every((r) => !r.bad_cone_ticks))
console.log(key, 'verified', result.axes.length, result.chords.length, result.stops.length)
