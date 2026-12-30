// Same initial armament, joint-locked baseline. Export the measured
// available wrench matrix at a fixed servo trim, or integrate independent
// candidate impulses at 120 Hz including the real slew and plume vetoes.
import { readFileSync, writeFileSync, readdirSync } from 'node:fs'
import { join } from 'node:path'
import assert from 'node:assert/strict'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { TurnMeasure } from './metrics.js'
import { Attitude } from './rotation.js'
import { rad, dt } from './mechanics.js'

const [model, file, folder, output] = process.argv.slice(2)
const fleet = JSON.parse(readFileSync(model)).vehicles
const layout = {}
for (const [key, src] of Object.entries(fleet)) {
  if (key === 'zeong') continue
  const p = new Pilot(src, false),
    e = p.manifold,
    c = p.chain
  const servo = e.ports.map((b) => (b.drive === 'bell' ? [Math.tan(14 * rad), 0] : [0, 0]))
  e.position(c, servo, 10)
  e.position(c, servo, 10)
  const angles = e.ports.map((b) => b.servo.toArray())
  layout[key] = {
    urdf: src.urdfHash,
    mass: c.mass,
    I: c.locked.elements,
    W: e.ports.map((b) => [...b.f.toArray(), ...b.arm.toArray()]),
    servo: angles,
    cap: e.ports.map((b) => (!b.blocked && !e.clearance.blocker(b, c) ? b.cap : 0)),
    supply: src.supply,
    aux: src.manifold,
    feeds: e.ports.map((b) => b.aux),
    slew: e.ports.map((b) => (b.speed ? b.servo.length() / (b.speed * rad) : 0)),
  }
}
if (!folder) writeFileSync(file, JSON.stringify(layout) + '\n')
else {
  const record = JSON.parse(readFileSync(file))
  const all = []
  const library = {}
  for (const name of readdirSync(folder)
    .sort()
    .filter((s) => /^(rx78|zaku|oggo|ball)-[0-9.\-]+\.json$/.test(s))) {
    const key = name.split('-')[0]
    const src = fleet[key]
    assert.deepEqual(record[key], JSON.parse(JSON.stringify(layout[key])))
    const rows = JSON.parse(readFileSync(join(folder, name)))
    if (name.split('-').length === 2) assert.equal(rows.length, 26)
    for (const { axis, seed, inputs, ticks, gap, status } of rows) {
      const p = new Pilot(src, false),
        e = p.manifold
      const target = new Attitude().setFromAxisAngle(new Vector3(...axis).normalize(), 30 * rad)
      const m = new TurnMeasure(p, target, { calibrate: true })
      const control = { local: new Vector3(), target, track: true, turning: true }
      const elapsed = ticks * inputs.length
      const zero = p.dq.slice()
      let refused = 0,
        expected = 0
      p.passive = false
      p.commanded.copy(target)
      p.pulse = { current: { compensated: true } }
      p.plan = (control, h) => {
        p.deviation.begin(p, control)
        e.close()
        e.position(p.chain, layout[key].servo, h)
        const a = inputs[Math.floor(p.counter / ticks)]
        if (a) {
          const force = a.map((v) => (Math.max(0, v) * p.chain.mass) / (ticks * dt))
          expected += force.reduce((s, x) => s + x, 0) * h
          if (!e.command(p.chain, force)) refused++
        }
        p.pulse.current.stopped = p.counter + 1 >= elapsed
        return { rates: zero, lo: zero, hi: zero }
      }
      for (let i = 0; i < 18 / dt; i++) {
        p.step(control)
        m.sample(p)
      }
      const r = m.read(p),
        d = p.deviation.read()
      const followed =
        gap <= 1e-5 && refused === 0 && !d.limited_ticks && Math.abs(expected - p.impulse) < 0.01
      assert(p.power.positiveJ === 0)
      if (followed && r.within) {
        const group = (library[key] ??= { urdf: src.urdfHash, poses: [] })
        const time = elapsed * dt
        const flow = {
          transient: true,
          locked: true,
          servo: layout[key].servo,
          points: inputs.map(() => p.q),
          forces: inputs.map((u) => u.map((v) => Math.max(0, v) * time * inputs.length)),
        }
        group.poses.push({
          sample: name.slice(0, -5) + '-' + axis.join('_'),
          axis: new Vector3(...axis).normalize().toArray(),
          angle: 30,
          ticks,
          flow,
          work: 0,
          excess: r.off_axis_deg,
          impulse: p.impulse * time,
          price: { 1: m.price(0) },
          peakX: d.peak_m,
          peakV: d.peak_m_s * time,
          endV: d.terminal_m_s * time,
        })
      }
      all.push({
        key,
        axis,
        seed,
        ticks,
        intervals: inputs.length,
        gap,
        status,
        followed,
        refused,
        settled_s: r.settled_s,
        err: p.turnError / rad,
        rate: p.w.length() / rad,
        peak_m: d.peak_m,
        end_m_s: d.terminal_m_s,
        impulse_Ns: p.impulse,
      })
    }
  }
  for (const k of Object.keys(layout)) {
    const z = all.filter((x) => x.key === k)
    console.log(
      k,
      z.length,
      z.filter((r) => r.followed).length,
      z.filter((r) => r.followed && r.settled_s !== null).length,
    )
  }
  writeFileSync(join(folder, 'audit.json'), JSON.stringify(all) + '\n')
  if (output) writeFileSync(output, JSON.stringify(library) + '\n')
}
