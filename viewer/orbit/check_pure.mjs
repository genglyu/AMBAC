// Use the live solver and 120 Hz states, never the 20 Hz display stream.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { Pilot } from './pilot.js'
import { Attitude, logarithm } from './rotation.js'
import { rad, dt } from './mechanics.js'

const [file, key, out, angle = '30', times = '18', mode = 'normal'] = process.argv.slice(2)
const src = JSON.parse(readFileSync(file)).vehicles[key]
const degrees = Number(angle)
const n = Math.round(Number(times) / dt)
const trials = []
const signs = [-1, 0, 1]
for (const i of signs)
  for (const j of signs)
    for (const k of signs) {
      if (i === 0 && j === 0 && k === 0) continue
      const axis = [i, j, k]
      const p = new Pilot(src)
      p.setPure(true)
      const target = new Attitude().setFromAxisAngle(
        new Vector3(...axis).normalize(),
        degrees * rad,
      )
      const command = { target, local: new Vector3(), boost: mode === 'fast' }
      let distance = 0,
        extra = 0,
        initial = logarithm(new Attitude(), target)
      let settled = null,
        peak = 0,
        regression = 0,
        min = degrees,
        stop = 0,
        worst = 0
      for (let t = 1; t <= n; t++) {
        p.step(command)
        const delta = logarithm(new Attitude(), p.R)
        distance += (p.w.length() * dt) / rad
        const u = Math.min(1, Math.max(0, delta.dot(initial) / initial.lengthSq()))
        extra = Math.max(extra, delta.addScaledVector(initial, -u).length() / rad)
        assert(p.xyz.lengthSq() === 0 && p.velocity.lengthSq() === 0 && p.H.lengthSq() === 0)
        assert(p.impulse === 0 && p.manifold.ports.every((x) => x.force === 0))
        assert(Number.isFinite(p.w.length() + p.turnError + p.power.total))
        const err = p.turnError / rad,
          spin = p.w.length() / rad
        peak = Math.max(peak, err)
        regression = Math.max(regression, err - min)
        min = Math.min(min, err)
        if (err <= 0.5 && spin <= 0.5) settled ??= t
        else settled = null
        worst = Math.max(
          worst,
          ...p.q.map((x, j) => Math.max(src.bounds[0][j] - x, x - src.bounds[1][j])),
        )
        stop = Math.max(stop, Math.abs(p.R.lengthSq() - 1))
      }
      const row = {
        axis,
        distance_deg: distance,
        off_axis_deg: extra,
        settled_s: settled && (n - settled) * dt >= 0.5 ? settled * dt : null,
        end_deg: p.turnError / rad,
        rate_deg_s: p.w.length() / rad,
        peak_deg: peak,
        regression_deg: regression,
        stroke_count: p.strokes.applied,
        peak_W: p.power.peak,
        single_W: p.power.jointPeak,
        overloads: p.power.violations,
        excess_deg: worst / rad,
        unit_error: stop,
        positive_J: p.power.positiveJ,
      }
      trials.push(row)
      console.log(axis.join(''), row.settled_s, row.end_deg, row.excess_deg, row.overloads)
    }
writeFileSync(
  out,
  JSON.stringify(
    { vehicle: key, urdf: src.urdfHash, mode, degrees, dt_s: dt, ticks: n, trials },
    null,
    2,
  ) + '\n',
)
