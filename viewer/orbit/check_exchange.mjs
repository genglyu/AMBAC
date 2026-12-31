// Save every 120 Hz pose for the independent triangle checks in check_exchange.py.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { pathToFileURL } from 'node:url'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { Sortie } from './mission.js'
import { demonstrate, markerTick, trainingTicks } from './tutorial.js'
import { Attitude, aim } from './rotation.js'
import { rad, dt } from './mechanics.js'

export function record(p) {
  const c = p.chain,
    items = {}
  for (const [key, x] of c.items) {
    if (key === 'shield' && c.loose) {
      const d = c.loose,
        inverse = p.R.clone().invert()
      items[key] = [
        d.x.clone().sub(p.xyz).applyQuaternion(inverse).add(c.com).toArray(),
        inverse.multiply(d.R).toArray(),
      ]
    } else items[key] = [x.p.toArray(), x.R.toArray()]
  }
  return {
    q: p.q.slice(),
    wrist: [c.wristFrame.p.toArray(), c.wristFrame.R.toArray()],
    items,
    hand: c.current,
    elapsed: c.change?.elapsed ?? null,
    held: c.shield,
  }
}

export function exchangeTrial(src, action) {
  const p = new Pilot(src),
    c = p.chain
  const { transfer, order } = c.kit
  const local = new Vector3(),
    target = new Attitude()
  if (action === 'thrust') local.x = 1
  if (action === 'relax') p.relax()
  const tick = () => {
    const roll = action === 'roll' ? 1 : 0
    if (roll) aim(target, 0, 0, 32 * rad * dt)
    const before = p.dq
    p.step({ local, target, boost: false, roll })
    assert.equal(p.power.violations, 0, src.name + ' ' + action + ' ' + p.time)
    p.dq.forEach((v, j) => {
      assert(Math.abs(v) <= p.power.maxRate[j] + 1e-8)
      assert(Math.abs(v - before[j]) <= p.power.maxAccel[j] * dt + 1e-8)
      if (j >= 4 && j < 8) {
        assert(p.q[j] >= transfer.limits[0][j - 4] - 1e-8)
        assert(p.q[j] <= transfer.limits[1][j - 4] + 1e-8)
      }
    })
  }
  if (action === 'loose') c.discard(p, false)
  if (['thrust', 'relax', 'roll'].includes(action)) for (let t = 0; t < 310; t++) tick()
  const samples = []
  for (let leg = 0; leg < 2; leg++) {
    assert.equal(c.hand, order[leg])
    assert(c.switchGear())
    assert(!c.switchGear())
    const frames = [record(p)]
    let t = 0
    while (c.change) {
      if (action === 'throw' && leg === 0 && t === 486) assert(c.discard(p, true))
      tick()
      frames.push(record(p))
      assert(++t < transfer.ticks + 500, 'Weapon did not dock')
    }
    if (!leg && action === 'quiet') {
      assert(t >= transfer.ticks && t <= transfer.ticks + 30)
      assert.equal(p.velocity.length(), 0)
      assert.equal(p.impulse, 0)
      assert.equal(p.H.length(), 0)
    }
    assert.equal(c.hand, order[1 - leg])
    const mass =
      src.mass +
      order.reduce((a, k) => a + c.kit.items[k].mass, 0) +
      (c.shield ? c.kit.items.shield.mass : 0)
    assert(Math.abs(c.mass - mass) < 1e-7)
    for (let k = 0; k < 64; k++) {
      tick()
      frames.push(record(p))
    }
    samples.push(frames)
  }
  if (action === 'throw') assert(c.released.relative[0] < -0.1)
  return samples
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const { vehicles } = JSON.parse(readFileSync(process.argv[2], 'utf8'))
  for (const key of ['rx78', 'zaku']) {
    const modes = ['quiet', 'thrust', 'relax', 'roll']
    if (key === 'rx78') modes.push('loose', 'throw')
    for (const mode of modes) {
      const scenarios = exchangeTrial(vehicles[key], mode)
      writeFileSync(join(process.argv[3], key + '-' + mode + '.json'), JSON.stringify(scenarios))
      console.log(key, mode, ...scenarios.map((a) => a.length))
    }
    const s = new Sortie(vehicles[key])
    const demo = s.flights.map(() => [])
    while (s.frames < trainingTicks(s)) {
      demonstrate(s)
      for (const [i, p] of s.flights.entries()) demo[i].push(record(p))
    }
    // Keep the hybrid pilot under observation beyond the end of the
    // tutorial. Both the turn for the second burn and lowering the
    // carried item at rest can intersect the leg after a T exchange.
    const p = s.pilot
    assert.equal(p, s.flights[0])
    assert.equal(p.chain.hand, p.chain.kit.order[1])
    while (!p.station.held || p.station.guide?.phase !== 'coast') {
      assert(s.frames < markerTick(s) + Math.round(150 / dt), key + ' did not return')
      s.tick()
      demo[0].push(record(p))
    }
    assert.equal(p.power.violations, 0)
    assert.equal(p.power.reserveFaults, 0)
    writeFileSync(join(process.argv[3], key + '-demo.json'), JSON.stringify(demo))
    console.log(key, 'demo', ...demo.map((a) => a.length))
  }
}
