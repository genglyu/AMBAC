// Run with a --fixtures calibration JSON. This file never ships with the game.
import assert from 'node:assert/strict'
import { readFile, writeFile } from 'node:fs/promises'
import { Quaternion, Vector3 } from 'three'
import { Chain, Flight, dt, rad, aim } from './mechanics.js'
import { demonstrate, trainingTicks } from './demonstration.js'
import {
  assign,
  defaults,
  normalize,
  keymap,
  gates,
  crossing,
  Sortie,
  capture,
  replay,
} from './sortie.js'

const config = JSON.parse(await readFile(process.argv[2], 'utf8')),
  vehicles = config.vehicles
const stats = { fixtureCount: 0, mapMax: 0, comMax: 0, drills: {} }
const advance = (s, count) => {
  for (let i = 0; i < count; i++) s.tick()
}
const near = (x, y, eps = 1e-8) => assert.ok(Math.abs(x - y) <= eps, String(x) + ' != ' + String(y))
function roundtrip(s) {
  const report = JSON.parse(JSON.stringify(s.report()))
  const repeated = replay(s.src, report)
  assert.deepEqual(JSON.parse(JSON.stringify(repeated.flights.map(capture))), report.finish)
  assert.deepEqual(JSON.parse(JSON.stringify(repeated.trace)), report.trace_20Hz)
}

function maps(src) {
  const c = new Chain(src)
  for (const ref of src.fixtures) {
    c.pose(ref.q)
    const J = c.locked.elements
    const map = [
      J.slice(0, 3),
      J.slice(3, 6),
      J.slice(6),
      ...c.parts.slice(1).map((b) => b.H.toArray()),
    ]
    stats.comMax = Math.max(stats.comMax, c.com.distanceTo(new Vector3(...ref.com)))
    for (let k = 0; k < map.length; k++) {
      for (let l = 0; l < 3; l++)
        stats.mapMax = Math.max(stats.mapMax, Math.abs(map[k][l] - ref.map[l][k]))
    }
    stats.fixtureCount++
  }
  assert.ok(stats.comMax < 1e-10 && stats.mapMax < 1e-6)
}

function translation(d) {
  for (const [action, local] of Object.entries({
    forward: [1, 0, 0],
    left: [0, 1, 0],
    right: [0, -1, 0],
    back: [-1, 0, 0],
    up: [0, 0, 1],
    down: [0, 0, -1],
  })) {
    const s = new Sortie(d)
    const r = aim(new Quaternion(), 1, 0.25, 1.3)
    s.flights.forEach((p) => p.R.copy(r))
    s.camera.copy(r)
    s.press('look')
    s.target.copy(r)
    s.gaze(0.8, -0.9)
    s.press(action)
    advance(s, 120)
    const expected = new Vector3(...local).applyQuaternion(r)
    near(s.pilot.velocity.dot(expected), 5.5)
    near(s.pilot.xyz.dot(expected), 2.75)
    s.press('boost')
    advance(s, 120)
    near(s.pilot.velocity.dot(expected), 18.5)
    s.release(action)
    advance(s, 120)
    near(s.pilot.velocity.dot(expected), 18.5)
    near(s.pilot.translationNs, 18.5 * d.mass, 1e-5)
    near(s.pilot.attitudeNs, 0, 0.00001)
  }
}

function controls(d) {
  const left = new Sortie(d),
    right = new Sortie(d)
  left.press('rollLeft')
  right.press('rollRight')
  advance(left, 60)
  advance(right, 60)
  assert.ok(left.camera.x < 0 && right.camera.x > 0)
  assert.ok(left.pilot.R.x < 0 && right.pilot.R.x > 0)
  const a = new Sortie(d),
    b = new Sortie(d)
  a.gaze(0.53, -0.21)
  b.gaze(0.53, -0.21)
  advance(a, 39)
  advance(b, 39)
  assert(a.aiming > 1)
  a.press('look')
  a.gaze(0.9, 0.3)
  advance(a, 80)
  advance(b, 80)
  assert.deepEqual(a.flights.map(capture), b.flights.map(capture))
  assert(a.camera.angleTo(a.target) > 0.6)
  a.release('look')
  assert(a.camera.angleTo(a.target) < 1e-7)
  a.press('forward')
  advance(a, 101)
  a.release('forward')
  const r = a.pilot.R.clone(),
    x = a.pilot.xyz.clone()
  a.press('hold')
  a.press('park')
  assert(a.position.equals(x) && a.target.equals(r))
  a.gaze(0.4, -0.55)
  advance(a, 3000)
  assert(a.pilot.xyz.distanceTo(x) < 0.001)
  assert(a.pilot.velocity.length() < 1e-4)
  assert(a.pilot.R.angleTo(r) < 0.01 * rad && a.pilot.w.length() < 0.01 * rad)
  assert(a.aiming > 2)
  a.release('hold')
  a.press('hold')
  a.press('up')
  assert.equal(a.locked, false)
  assert.equal(a.position, null)
  a.clearKeys()
  a.press('switch')
  a.press('park')
  advance(a, 43)
  roundtrip(a)
  const flight = new Sortie(d)
  flight.press('forward')
  advance(flight, 880)
  assert.equal(flight.gate, 1)
  assert.equal(flight.flights[1].events.length, 1)
  assert.deepEqual(
    flight.flights.map((p) => p.attitudeNs),
    [0, 0],
  )
}

function benchmark(d) {
  const s = new Sortie(d)
  s.reset(true)
  assert.deepEqual(s.settled, [null, null])
  advance(s, 2160)
  assert(s.testDone)
  roundtrip(s)
  stats.drills[d.name] = s.flights.map((p, index) => {
    assert(s.result(index) > 0 && s.result(index) < 18)
    assert(p.attitudeNs >= 0 && p.translationNs === 0)
    assert(p.manifold.peakFraction <= 0.980001)
    assert(p.manifold.peakError < 2e-6)
    assert(p.manifold.misses === 0)
    assert(p.R.angleTo(s.target) < 0.5 * rad)
    if (index) assert.deepEqual(p.q, d.q0)
    else assert(p.q.some((v, j) => Math.abs(v - d.q0[j]) > rad))
    return {
      method: index ? 'locked' : 'active',
      enter_s: s.result(index),
      attitude_Ns: p.attitudeNs,
      rate_deg_s: p.w.length() / rad,
      error_deg: p.turnError / rad,
      peak_net_force_N: p.manifold.peakError,
      peak_fraction: p.manifold.peakFraction,
      reserve: 1 - p.wheelUse,
    }
  })
  s.reset(true)
  advance(s, 13)
  s.gaze(0.3, 0.1)
  assert(!s.trial)
  roundtrip(s)
}

function stress(d) {
  const p = new Flight(d, true)
  const u = { target: new Quaternion(), local: new Vector3() }
  for (let i = 0; i < 120 / dt; i++) {
    if (i < 90 / dt)
      aim(
        u.target,
        dt * 1.1 * Math.sin(i * 0.008),
        dt * 0.8 * Math.sin(i * 0.017),
        dt * 1.2 * Math.sin(i * 0.0032),
      )
    const prev = p.dq,
      H = p.H.clone()
    p.step(u)
    for (let j = 0; j < p.q.length; j++) {
      assert(Math.abs(p.dq[j] - prev[j]) <= d.maxAccel[j] * dt + 1e-7)
      assert(Math.abs(p.dq[j]) <= d.maxRate[j] + 1e-8)
      assert(p.q[j] >= d.bounds[0][j] - 1e-7 && p.q[j] <= d.bounds[1][j] + 1e-7)
    }
    near(H.distanceTo(p.H), p.jetPulse.length(), 1e-6)
    near(p.R.length(), 1)
    assert(p.wheelUse <= 1.0000001 && p.manifold.peakFraction <= 0.980001)
    const L = p.w.clone().applyMatrix3(p.chain.locked).add(p.wheel)
    p.dq.forEach((v, j) => L.addScaledVector(p.chain.parts[j + 1].H, v))
    assert(L.applyQuaternion(p.R).distanceTo(p.H) < 1e-6)
  }
  assert(p.manifold.peakError < 2e-6 && !p.manifold.misses)
  assert(p.turnError < 0.2 * rad && p.w.length() < 0.2 * rad)
}

function training(d) {
  const s = new Sortie(d)
  let hold,
    maximum = 0
  for (let i = 0; i < trainingTicks; i++) {
    demonstrate(s)
    if (s.locked) {
      hold ||= s.target.toArray()
      assert.deepEqual(s.target.toArray(), hold)
    }
    if (s.position) maximum = Math.max(maximum, s.position.distanceTo(s.pilot.xyz))
  }
  assert.equal(s.gate, 1)
  assert.ok(s.locked && s.position && maximum > 35 && maximum < 45)
  assert.ok(s.position.distanceTo(s.pilot.xyz) < 0.05 && s.pilot.velocity.length() < 0.1)
  assert.ok(s.pilot.w.length() < 0.5 * rad && s.pilot.turnError < 0.5 * rad)
  assert.equal(s.report().demo_ticks, trainingTicks)
  roundtrip(s)
  s.press('right')
  advance(s, 40)
  assert.ok(s.locked && !s.position && s.pilot.velocity.length() > 1)
  roundtrip(s)
  const bad = { ...s.report(), demo_ticks: s.frames + 1 }
  assert.throws(() => replay(d, bad))
}

assert.equal(normalize('ControlRight'), 'Control')
assert.equal(normalize('ArrowLeft'), 'ArrowLeft')
const keys = assign(defaults, 'look', 'KeyW').bindings
assert.equal(keys.forward, 'Mouse2')
assert.equal(keys.look, 'KeyW')
assert.deepEqual(keymap({ ...keys, up: 'KeyW' }), defaults)
assert.throws(() => assign(defaults, 'look', 'Escape'))
for (const gate of gates) {
  const old = gate.center.clone().addScaledVector(gate.normal, -70)
  const now = gate.center.clone().addScaledVector(gate.normal, 34)
  assert(crossing(gate, old, now).pass)
  assert.equal(crossing(gate, now, old), null)
  old.z += 100
  now.z += 100
  assert(!crossing(gate, old, now)?.pass)
}
for (const d of Object.values(vehicles)) {
  for (const axis of d.jets) assert.ok(axis.valves.every((v) => Number.isFinite(v) && v >= 0))
  maps(d)
  translation(d)
  controls(d)
  training(d)
  benchmark(d)
  stress(d)
  console.log(d.name, 'map, paired controls, 30 degree drill, replay and 14400 stress steps passed')
}
assert.equal(stats.fixtureCount, 60)
if (process.argv[3]) await writeFile(process.argv[3], JSON.stringify(stats, null, 2) + '\n')
