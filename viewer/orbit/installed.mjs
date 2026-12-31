// Run against the installed calibration with MuJoCo --fixtures. Never shipped.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { verify } from './fleet.mjs'
import { Quaternion, Vector3 } from 'three'
import { dt, rad } from './mechanics.js'
import { Attitude, logarithm, sine, increment } from './rotation.js'
import { Equipped } from './equipment.js'
import { Inverse, reflected } from './power.js'
import { Pilot } from './pilot.js'
import { Sortie, replay, capture, keymap, defaults, assign } from './mission.js'
import { defaults as oldKeys } from './sortie.js'
import { changed } from './probe.js'
import { demonstrate, trainingTicks } from './tutorial.js'
import { checkInstallation } from './validate.mjs'

const file = (f) => JSON.parse(readFileSync(f, 'utf8'))
const { vehicles, version, mujoco } = file(process.argv[2])
assert.equal(version, 'ambac.installation.2')
const stats = {
  version,
  mujoco,
  bare: 0,
  equipped: 0,
  torqueMax: 0,
  inertiaMax: 0,
  comMax: 0,
  mapMax: 0,
  drills: {},
  demos: {},
}
const V = (...a) => new Vector3(...a)
function near(x, y, eps = 1e-8) {
  assert(Math.abs(x - y) <= eps, `${x} != ${y} (limit ${eps})`)
}
const equalVector = (a, b, eps) => near(a.distanceTo(b), 0, eps)
function advance(s, n) {
  for (let i = 0; i < n; i++) s.tick()
}
function tap(s, key) {
  s.press(key)
  s.release(key)
}
function roundtrip(s) {
  const trace = JSON.parse(JSON.stringify(s.report()))
  assert.deepEqual(JSON.parse(JSON.stringify(replay(s.src, trace).report())), trace)
  assert.throws(() => replay(s.src, { ...trace, urdf: 'different' }))
}

function calibrated(src) {
  const { rig, hash } = verify(src)
  if (src.equipment) {
    assert.throws(() => verify({ ...src, equipment: undefined }), /装备清单不匹配/)
    const gear = structuredClone(src.equipment)
    gear.items[gear.order[0]].mass++
    assert.throws(() => verify({ ...src, equipment: gear }), /装备质量不匹配/)
  }
  const check = (ports) => checkInstallation({ ...src, ports }, rig, hash)
  check(src.ports)
  assert.throws(() => check([...src.ports, src.ports[0]]))
  assert.throws(() => check(src.ports.slice(1)))
  const p = src.ports[0]
  for (const edit of [
    { mount: 'other' },
    { cap: p.cap + 1 },
    { bone: -1 },
    { link: -1 },
    { drive: 'extra' },
    { dir: p.dir.map((x) => -x) },
    { offset: [1, 2, 3] },
    { lip: [0, 0, 0] },
    { cone: 180 },
    { speed: 360 },
  ])
    assert.throws(
      () => check([{ ...p, ...edit }, ...src.ports.slice(1)]),
      src.name + JSON.stringify(edit),
    )
  assert.throws(() => checkInstallation(src, rig, 'other'))
  const counts = { rx78: 10, zaku: 4, ball: 10, oggo: 6, zeong: 17 }
  assert.equal(src.ports.length, counts[src.name])
  assert.equal(src.fixtures.length, 12)
  assert(!('wheel' in src) && !('wheelTorque' in src))
  near(src.motors.combined_W, 0.8 * src.motors.generator_W)
  near(src.motors.joint_W, 0.5 * src.motors.generator_W)
  assert.throws(() => checkInstallation({ ...src, wheel: 1 }, rig, hash))
  for (const change of [
    (copy) => copy.mass++,
    (copy) => copy.bodyMass[0]++,
    (copy) => (copy.offset[0][0] += 0.01),
    (copy) => copy.tensor[0][1][1]++,
    (copy) => (copy.parent[1] = -1),
    (copy) => copy.visual.joints[0].axis[1]++,
    (copy) => copy.shell.boxes[0][0].center[0]++,
    (copy) => copy.motors.inertia_kg_m2[0]++,
    (copy) => copy.motors.urdf_velocity[0]++,
    (copy) => copy.motors.urdf_effort_Nm[0]++,
    (copy) => (copy.bounds[1][0] = 10),
    (copy) => copy.maxRate[0]++,
  ]) {
    const copy = structuredClone(src)
    change(copy)
    assert.throws(() => checkInstallation(copy, rig, hash), /共用测绘构型不匹配/)
  }
  for (const ref of src.fixtures.concat(src.equipped ?? [])) {
    const c = new Equipped(src, !!ref.item)
    if (ref.item) {
      c.hand = ref.item
      if (!ref.shield && src.name === 'rx78') c.loose = true
      stats.equipped++
    } else stats.bare++
    c.pose(ref.q)
    const a = ref.inverse
    const tau = new Inverse(c).solve(c, V(...a.w), a.dq, a.ddq, [
      { link: a.link, force: 1, at: V(...a.at), f: V(...a.force) },
    ])
    for (const [j, t] of tau.entries()) {
      stats.torqueMax = Math.max(stats.torqueMax, Math.abs(t - a.torque[j]))
      stats.inertiaMax = Math.max(stats.inertiaMax, Math.abs(reflected(c, j) - a.inertia[j]))
    }
    assert(stats.torqueMax < 1e-5 && stats.inertiaMax < 1e-6)
    near(c.mass, ref.mass ?? src.mass)
    stats.comMax = Math.max(stats.comMax, c.com.distanceTo(V(...ref.com)))
    assert.equal(ref.map[0].length, ref.q.length + 3)
    for (let i = 0; i < ref.map[0].length; i++) {
      const x = i < 3 ? V().setComponent(i, 1).applyMatrix3(c.locked) : c.parts[i - 2].H
      for (let j = 0; j < 3; j++)
        stats.mapMax = Math.max(stats.mapMax, Math.abs(x.getComponent(j) - ref.map[j][i]))
    }
  }
  assert(stats.comMax < 1e-10 && stats.mapMax < 1e-6)
}

function rotations() {
  const axis = V(2, -1, 4).normalize()
  for (let i = -800; i <= 800; i++) {
    const t = (Math.PI * i) / 80
    near(sine(t), Math.sin(t), 2e-15)
    const real = new Quaternion().setFromAxisAngle(axis, t),
      q = new Attitude().setFromAxisAngle(axis, t)
    real.toArray().forEach((v, j) => near(v, q.toArray()[j], 2e-15))
    const out = increment(new Attitude(), logarithm(new Attitude(), q), 1)
    near(Math.abs(q.dot(out)), 1, 1e-14)
    near(Math.abs(new Attitude().slerp(q, 0.263).dot(new Quaternion().slerp(q, 0.263))), 1, 1e-14)
  }
}

function removal(src) {
  for (const side of ['left', 'right']) {
    const v = changed(src, { kind: side, kg: 0 })
    const p = new Pilot(v, true, { armed: false })
    const names = p.manifold.ports.filter((port) => port.absent).map((port) => port.name)
    assert.equal(names.length, src.name === 'zeong' ? 4 : src.name === 'rx78' ? 2 : 0)
    assert(names.every((name) => name.endsWith('_' + side[0]) && !name.startsWith('sole')))
    assert(v.absentLinks.every((i) => !/(leg|hip|ankle|knee|thigh|foot)/.test(v.shell.frames[i])))
    const control = { local: V(1, 1, -1), target: new Attitude() }
    for (let i = 0; i < 66; i++) p.step(control)
    for (const x of p.manifold.ports.filter((x) => x.absent)) {
      assert.equal(x.force, 0)
      assert.equal(x.blocked, 'absent')
    }
  }
}

function physical(src) {
  // Even an emergency brake must fail to accelerate a disabled vehicle.
  const inert = new Pilot(src)
  for (const port of inert.manifold.ports) port.absent = true
  inert.velocity.set(0.2, -0.8, 1.1)
  const initial = inert.velocity.clone(),
    target = new Attitude().setFromAxisAngle(V(0, 0, 1), 1)
  for (let i = 0; i < 160; i++)
    inert.step({ target, local: V(1, 0, 0), boost: true, position: i > 80 ? V() : null })
  equalVector(inert.velocity, initial, 1e-13)
  equalVector(inert.xyz, initial.multiplyScalar(inert.time), 1e-12)
  assert.equal(inert.impulse, 0)
  assert.equal(inert.H.length(), 0)
  // Check world impulse and angular momentum independently each tick.
  const p = new Pilot(src),
    e = p.manifold
  let skew = false
  const control = { target: new Attitude(), local: V(1, 0, 0), boost: true }
  for (let i = 0; i < 1100; i++) {
    const v = p.velocity.clone(),
      x = p.xyz.clone(),
      H = p.H.clone()
    const mid = increment(p.R.clone(), p.w, dt / 2)
    const old = e.ports.map((a) => a.servo.clone())
    p.step(control)
    assert(p.power.total <= src.motors.combined_W + 1e-6)
    assert(p.power.high <= src.motors.joint_W + 1e-6)
    const thrust = e.net.clone().applyQuaternion(mid)
    equalVector(p.velocity, v.clone().addScaledVector(thrust, dt / p.chain.mass), 1e-10)
    equalVector(p.xyz, x.addScaledVector(v.add(p.velocity), 0.5 * dt), 1e-9)
    equalVector(p.H, H.addScaledVector(e.moment.clone().applyQuaternion(mid), dt), 1e-7)
    near(
      [...e.delivered].reduce((a, b) => a + b, 0),
      p.impulse,
      1e-6,
    )
    for (const [j, b] of e.ports.entries()) {
      if (b.blocked) assert.equal(b.force, 0)
      near(b.f.length(), 1, 1e-10)
      if (b.drive === 'fixed') continue
      assert(b.servo.distanceTo(old[j]) <= b.speed * dt * rad + 1e-10)
      assert(b.raw.angleTo(b.unit) <= b.cone * rad + 1e-9)
      if (b.drive === 'bell') {
        near(b.local.distanceTo(b.socket), V(...b.lip).distanceTo(b.socket))
        if (i < 40) assert.equal(b.force, 0)
        if (Math.abs(b.unit.y) > 0.001 && b.unit.x > 0.1) skew = true
      }
    }
    if (src.name === 'zeong' && i === 0) {
      equalVector(p.wanted, V(1, 0, 0))
      near(p.commanded.angleTo(new Attitude()), 0)
      assert(p.velocity.x < 0.01)
    }
    if (i === 830) control.local.set(0, 1, 0)
  }
  if (['zaku', 'rx78'].includes(src.name)) assert(skew)
  if (src.name === 'zeong') {
    assert(p.velocity.x > 1 && p.w.length() < 0.01)
    assert(p.deviation.read().within_limits)
    for (const group of ['hand_l', 'hand_r', 'main'])
      assert(src.ports.some((b, i) => b.feed === group && e.delivered[i] > 0))
  }
}

function controls(src) {
  const a = new Sortie(src),
    b = new Sortie(src)
  const still = new Sortie(src)
  tap(still, 'park')
  advance(still, 1199)
  assert(!still.pilot.station.held)
  still.tick()
  assert(still.pilot.station.held)
  assert.equal(still.pilot.impulse, 0)
  tap(still, 'park')
  still.tick()
  assert.equal(still.pilot.station, null)
  a.gaze(0.6, 0.1)
  b.gaze(0.6, 0.1)
  a.press('look')
  a.gaze(1, -0.2)
  advance(a, 113)
  advance(b, 113)
  assert.deepEqual(a.flights.map(capture), b.flights.map(capture))
  assert(a.camera.angleTo(a.target) > 0.8)
  a.release('look')
  near(Math.abs(a.target.dot(a.camera)), 1)
  tap(a, 'hold')
  advance(a, 1060)
  assert(!a.pilot.returning && a.pilot.standard)
  const rest = src.rest.slice()
  a.pilot.chain.command(rest)
  a.pilot.q.forEach((q, j) => near(q, rest[j], 0.2 * rad))
  tap(a, 'hold')
  const before = a.pilot.R.clone()
  a.gaze(0.7, 0)
  advance(a, 200)
  assert(!a.pilot.standard && a.pilot.R.angleTo(before) > 0.005)
  tap(a, 'park')
  assert(a.position.equals(a.pilot.xyz))
  advance(a, 28)
  assert(a.pilot.braking)
  a.press('right')
  assert.equal(a.position, null)
  advance(a, 10)
  assert(!a.pilot.braking)
  roundtrip(a)
}

function separation(p, mode) {
  const { loose: d, released: e, mass } = p.chain
  assert.equal(e.mode, mode)
  near(mass, 61750)
  near(d.m + mass, e.before.mass)
  const origin = V(...e.before.position),
    vel = V(...e.before.velocity)
  const system = (body, plate) =>
    body
      .clone()
      .multiplyScalar(mass)
      .addScaledVector(plate, d.m)
      .divideScalar(mass + d.m)
  equalVector(system(p.xyz, d.x), origin)
  equalVector(system(p.velocity, d.v), vel)
  const L = p.H.clone().add(d.H)
  for (const [x, v, m] of [
    [p.xyz, p.velocity, mass],
    [d.x, d.v, d.m],
  ]) {
    L.addScaledVector(V().crossVectors(x.clone().sub(origin), v.clone().sub(vel)), m)
  }
  equalVector(L, V(...e.before.angular), 1e-6)
  if (mode === 'throw') assert(e.relative[0] < -0.1)
  else equalVector(d.v, V(...e.velocity))
}
function gear() {
  const s = new Sortie(vehicles.rx78)
  s.gaze(0.23, -0.12)
  advance(s, 44)
  s.press('shield', true)
  advance(s, 72)
  assert(s.pilot.chain.shield)
  s.release('shield', true)
  assert(s.pilot.chain.shield)
  tap(s, 'shield')
  for (const p of s.flights) separation(p, 'release')
  roundtrip(s)
  s.reset()
  s.press('shield')
  advance(s, 53)
  assert(!s.pilot.chain.throw && s.pilot.chain.shield)
  advance(s, 1)
  assert(s.pilot.chain.throw && s.pilot.chain.shield)
  s.release('shield')
  const seen = new Set()
  for (let n = 0; n < 800 && seen.size < 2; n++) {
    s.tick()
    for (const p of s.flights)
      if (p.chain.loose && !seen.has(p)) {
        separation(p, 'throw')
        seen.add(p)
      }
  }
  assert.equal(seen.size, 2)
  roundtrip(s)
  for (const k of ['rx78', 'zaku']) {
    const f = new Sortie(vehicles[k]),
      p = f.pilot,
      c = p.chain
    const order = c.kit.order
    assert.equal(c.current, order[0])
    const checkShoulder = () => {
      if (k !== 'zaku') return
      const g = c.items.get('launcher')
      const { markers: m, landmarks: v } = g.item
      const marker = (name) => V(...v[m[name]]).applyQuaternion(g.R)
      assert(marker('magazine').z > 4 && marker('muzzle').x > 8 && marker('rear').x < -6)
    }
    checkShoulder()
    for (const leg of [1, 0]) {
      tap(f, 'weapon')
      tap(f, 'weapon')
      const com = c.com.clone(),
        origin = f.frames
      let shift = 0,
        empty = false
      while (f.flights.some((p) => p.chain.change)) {
        f.tick()
        shift = Math.max(shift, c.com.distanceTo(com))
        if (!c.current) empty = true
        assert(f.frames - origin < c.kit.transfer.ticks + 600)
        near(c.mass, k === 'zaku' ? 77500 : 64750)
      }
      assert(shift > 0.01 && empty)
      assert(f.flights.every((p) => p.chain.current === order[leg]))
      advance(f, 300)
    }
    checkShoulder()
    roundtrip(f)
  }
  for (const sign of [-1, 1]) {
    const z = new Sortie(vehicles.zaku)
    z.press(sign === 1 ? 'rollRight' : 'rollLeft')
    advance(z, 400)
    assert(z.pilot.w.x * sign > 0.1)
    const e = z.pilot.manifold
    assert(e.ports.some((p, i) => p.name.startsWith('sole') && e.delivered[i] > 100))
    assert(!e.ports.some((p) => p.name.includes('shoulder')))
  }
}

function trial(src) {
  const s = new Sortie(src)
  s.press('trial')
  assert.equal(s.result(0), null)
  advance(s, Math.round(18 / dt))
  const report = s.report()
  assert(s.testDone)
  for (const [i, result] of report.completion_s.entries()) {
    if (result === null) continue
    assert(result > 0 && result <= 17.5 + 1e-7)
    const after = report.trace_20Hz.filter((row) => row[0] >= result)
    for (const row of after) {
      assert(row[4 + i].error_deg <= 0.5)
      assert(V(...row[4 + i].w_rad_s).length() <= 0.5 * rad)
    }
  }
  assert(s.result(0) > 0)
  stats.drills[src.name] = s.flights.map((p, i) => ({
    settled_s: s.result(i),
    angle_deg: p.turnError / rad,
    rate_deg_s: p.w.length() / rad,
    impulse_Ns: p.impulse,
    drift_m: p.xyz.length(),
    speed_m_s: p.velocity.length(),
    peak_W: p.power.peak,
    positive_J: p.power.positiveJ,
    equivalent_kg: p.impulse / src.propellant.effective_m_s,
    drift: p.deviation.read(),
    overloads: p.power.violations,
  }))
  s.reset()
  while (s.frames < trainingTicks(s)) demonstrate(s)
  stats.demos[src.name] = {
    first_gate: s.pilot.events.find((e) => e.pass) ?? null,
    distance_m: s.pilot.xyz.length(),
    offset_m: s.pilot.xyz.distanceTo(s.position),
    speed_m_s: s.pilot.velocity.length(),
    held: s.pilot.chain.current ?? null,
  }
  assert(s.gate >= 1)
  if (src.equipment) assert.equal(s.pilot.chain.current, src.equipment.order[1])
  if (src.name === 'rx78') assert(s.pilot.chain.released.relative[0] < -0.1)
  assert(s.position)
  s.press('left')
  assert(!s.position)
  if (src.name === 'zaku') roundtrip(s)
}

assert.deepEqual(keymap(oldKeys), defaults)
assert.equal(defaults.weapon, 'KeyT')
assert.equal(defaults.shield, 'KeyG')
assert.equal(defaults.trial, 'KeyY')
const swapped = assign(defaults, 'shield', 'KeyT').bindings
assert.equal(swapped.weapon, 'KeyG')
assert.deepEqual(keymap(swapped), swapped)
rotations()
for (const src of Object.values(vehicles)) calibrated(src)
assert.equal(stats.bare, 60)
assert.equal(stats.equipped, 18)
console.log('MuJoCo', stats.bare, stats.equipped, 'COM', stats.comMax, 'map', stats.mapMax)
gear()
for (const src of Object.values(vehicles)) {
  removal(src)
  physical(src)
  if (src.equipment) controls(src)
  trial(src)
  console.log(
    src.name,
    '18 s',
    stats.drills[src.name].map((d) => d.settled_s),
    'gate',
    stats.demos[src.name].first_gate?.time_s ?? 'pending',
  )
}
if (process.argv[3]) writeFileSync(process.argv[3], JSON.stringify(stats, null, 2) + '\n')
