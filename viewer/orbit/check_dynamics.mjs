// Record actual rates and external actuator settings. The independent
// check receives no body pose inputs, velocities or joint forces to apply.
import { readFileSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { Vector3 } from 'three'
import { Attitude } from './rotation.js'
import { dt, rad } from './mechanics.js'
import { Pilot } from './pilot.js'
import { Sortie, turnAxes } from './mission.js'
const [source, key, out] = process.argv.slice(2)
const src = JSON.parse(readFileSync(source)).vehicles[key]
const V = (...a) => new Vector3(...a)
for (const code of ['turn', 'fast', 'pure', 'W', 'S', 'WQ', 'example', 'oblique', 'large']) {
  const run = new Sortie(src),
    p = run.pilot
  const rotating = ['turn', 'fast', 'pure', 'example', 'oblique', 'large'].includes(code)
  const large = code === 'large'
  const seconds = large ? 60 : rotating ? 18 : code === 'WQ' ? 12 : 6
  const example = { rx78: 21, zaku: 21, ball: 11, zeong: 21, oggo: 5 }
  const axis = large
    ? V(1, 1, 1)
    : code === 'example'
      ? V(...turnAxes[example[key]])
      : code === 'oblique'
        ? V(0.49, -0.22, -0.59)
        : code === 'turn'
          ? V(-1, 1, 1)
          : V(1, 0, 0)
  const target = new Attitude().setFromAxisAngle(axis.normalize(), (large ? 90 : 30) * rad)
  if (code === 'pure') p.setPure(true)
  if (code === 'WQ') {
    run.press('forward')
    run.press('rollLeft')
    run.press('boost')
  }
  const actions = []
  const q = p.q.slice()
  const control = {
    local: rotating ? V() : V(code === 'W' ? 1 : -1),
    target: rotating ? target : new Attitude(),
    continuous: large,
    boost: large || code === 'fast' || (code === 'example' && ['rx78', 'oggo'].includes(key)),
    track: rotating,
    turning: rotating,
  }
  for (let j = 0; j < Math.round(seconds / dt); j++) {
    if (code === 'WQ') run.tick()
    else p.step(control)
    const active = []
    for (const b of p.manifold.ports)
      if (b.force > 0) active.push([b.name, b.force, ...b.servo.toArray()])
    actions.push([p.dq, active, Array.from(p.power.torque)])
  }
  const finish = {
    q: p.q,
    xyzw: p.R.toArray(),
    w: p.w.toArray(),
    momentum: p.H.toArray(),
    gain: p.velocity.toArray(),
    xyz: p.xyz.toArray(),
    work: p.power.positiveJ,
    peak: p.power.peak,
    single: p.power.jointPeak,
    impulse: p.impulse,
  }
  writeFileSync(
    join(out, key + '-' + code + '.json'),
    JSON.stringify({ key, code, q, urdf: src.urdfHash, dt, actions, finish }) + '\n',
  )
}
