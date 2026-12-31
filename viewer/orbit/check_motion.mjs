// Synthetic W3C readings. No hardware or real permission prompts.
import assert from 'node:assert/strict'
import { Steering, motionInput } from './motion.js'
import { Framing } from './framing.js'
import { Vector3, Euler } from 'three'
import { Attitude } from './rotation.js'
import { dt, rad } from './mechanics.js'
const close = (a, b, eps = 1e-8) => assert(Math.abs(a - b) < eps, a + ' != ' + b)
const reading = (alpha, beta = 90, gamma = 0) => ({ alpha, beta, gamma })
const stopped = (a) => !a || a.every((v) => !v)
const q = new Attitude()
for (const screen of [0, 90, 180, 270, -90]) {
  // Represent the same physical screen attitude in the device axes.
  const screenPose = (yaw, pitch = 0) => {
    const axes = new Attitude()
      .setFromAxisAngle(new Vector3(0, 0, 1), yaw * rad)
      .multiply(new Attitude().setFromAxisAngle(new Vector3(1, 0, 0), (50 + pitch) * rad))
      .multiply(new Attitude().setFromAxisAngle(new Vector3(0, 0, 1), screen * rad))
    const { x, y, z } = new Euler().setFromQuaternion(axes, 'ZXY')
    return reading(z / rad, x / rad, y / rad)
  }
  for (const [yaw, pitch] of [
    [0, 10],
    [0, -8],
    [10, 0],
    [-10, 0],
  ]) {
    const steer = new Steering()
    steer.sample(screenPose(0), screen, 'follow', 0)
    assert(stopped(steer.read(0, dt, 1)))
    let along = 0,
      up = 0
    for (let i = 1; i < 45; i++) {
      const k = Math.min(1, i / 15)
      steer.sample(screenPose(k * yaw, k * pitch), screen, 'follow', i * 12)
      const [dx, dy] = steer.read(i * 12, 0.012, 1)
      along += dx / rad
      up += dy / rad
    }
    close(along, -yaw * Math.sin(50 * rad), 0.25)
    close(up, -pitch, 0.25)
    steer.center()
    assert(stopped(steer.read(550, dt, 1)))
    steer.sample(screenPose(22), screen + 90, 'follow', 570)
    assert(stopped(steer.read(570, dt, 1)))
  }
}
const r = new Steering()
for (let i = 0; i < 40; i++) {
  r.sample(reading(i % 2 ? 359.96 : 0.04), 0, 'follow', i * 10)
  assert(stopped(r.read(i * 10, 0.01, 3)))
}
r.sample(reading(2), 0, 'follow', 400)
assert(r.read(400, dt, 1)[0] < 0)
assert(stopped(r.read(810, dt, 1)))
r.sample(reading(20), 0, 'follow', 820)
assert(stopped(r.read(820, dt, 1)))
assert.equal(r.sample(reading(null), 0, 'follow', 845), false)
r.sample(reading(null, 50), 0, 'tilt', 900)
r.sample(reading(null, 52), 0, 'tilt', 910)
assert(stopped(r.read(910, dt, 1)))
r.sample(reading(null, 60), 0, 'tilt', 920)
const held = r.read(920, dt, 1)
assert(held[1] < 0)
close(r.read(930, dt, 2)[1], 2 * held[1])
assert(stopped(r.read(1300, dt, 1)))
assert(!r.sample(reading(5, NaN, 0), 0, 'tilt', 1320))

const callbacks = new Set()
let state,
  timer,
  calls = 0,
  resolve
const host = {
  screen: { orientation: { angle: 0 } },
  isSecureContext: false,
  performance: { now: () => 0 },
  addEventListener(k, cb) {
    assert.equal(k, 'deviceorientation')
    callbacks.add(cb)
  },
  removeEventListener(k, cb) {
    callbacks.delete(cb)
  },
  setTimeout(cb) {
    timer = cb
  },
  clearTimeout() {
    timer = null
  },
}
const motion = motionInput({ motionMode: 'follow', motionGain: 1 }, (s) => (state = s), host)
await motion.toggle()
assert.equal(state, 'off')
host.isSecureContext = true
await motion.toggle()
assert.equal(state, 'off')
host.DeviceOrientationEvent = {
  requestPermission() {
    calls++
    return new Promise((r) => (resolve = r))
  },
}
const dismissed = motion.toggle()
assert.equal(calls, 1)
await motion.toggle()
resolve('granted')
await dismissed
assert.equal(state, 'off')
const denied = motion.toggle()
resolve('denied')
await denied
assert.equal(callbacks.size, 0)
const enabled = motion.toggle()
resolve('granted')
await enabled
assert.equal(state, 'waiting')
timer()
assert.equal(callbacks.size, 0)
delete host.DeviceOrientationEvent.requestPermission
await motion.toggle()
motion.read(true, 0, dt)
for (const cb of callbacks) cb(reading(0))
assert.equal(state, 'live')
for (const cb of callbacks) cb(reading(10))
assert(motion.read(true, 0, dt)[0] < 0)
motion.read(false)
assert.equal(callbacks.size, 0)
motion.read(true, 30, dt)
for (const cb of callbacks) cb(reading(50))
assert(stopped(motion.read(true, 40, dt)))
motion.stop()
assert.equal(callbacks.size, 0)

for (const side of [1, -1]) {
  const follow = new Framing()
  const a = new Vector3(0, side, 0)
  for (let i = 0; i < 30; i++) follow.update(0, a, q, dt)
  assert.equal(follow.offset, 0)
  follow.update(side, a.clone().negate(), q, dt)
  assert.equal(follow.offset, 0)
  for (let i = 0; i < 28; i++) follow.update(side, a, q, dt)
  close(follow.offset, -side * 0.075, 1e-4)
  for (let i = 0; i < 260; i++) follow.update(side, a, q, dt)
  close(follow.offset, 0)
}
console.log(
  'Orientation, dead band, screen rotation, sensor gaps, permissions and lateral framing passed',
)
