// Same powered 120 Hz turn test for the mixed, isolated and fixed
// branches. No results are inferred from interpolation or camera travel.
import assert from 'node:assert/strict'
import { readFileSync, writeFileSync } from 'node:fs'
import { Vector3 } from 'three'
import { join } from 'node:path'
import { record } from './check_exchange.mjs'
import { Pilot } from './pilot.js'
import library from './pulses.json' with { type: 'json' }
import { Attitude, logarithm } from './rotation.js'
import { rad, dt } from './mechanics.js'
import { criteria, weightKeys, normalizeBias } from './loss.js'

const [
  file,
  key,
  out,
  angle = '30',
  times = '18',
  mode = 'normal',
  branch = 'mixed',
  layout = 'cube',
  priority = 'default',
  paths,
  profile,
] = process.argv.slice(2)
const src = JSON.parse(readFileSync(file)).vehicles[key]
assert(['cube', 'held', 'extra', 'blind', 'unseen'].includes(layout))
assert(['normal', 'fast'].includes(mode))
assert(['mixed', 'pure', 'fixed', 'prior'].includes(branch))
// Each job runs in a fresh process. For the matched ablation only, hide
// the candidates seeded by recorded joint travel. Keep all optimised
// cold starts, power limits, forcing and online searches unchanged.
if (branch === 'prior') library[key].poses = library[key].poses.filter((r) => !r.trial_s)
if (priority !== 'default')
  src.weights = normalizeBias(
    profile ? profile.split(',').map(Number) : weightKeys.map((k) => (k === priority ? 100 : 0)),
  )
const weights = src.weights || criteria.weights
const ticks = Math.round(Number(times) / dt)
const trials = []
const axes = []
for (let i = -1; i <= 1; i++)
  for (let j = -1; j <= 1; j++) for (let k = -1; k <= 1; k++) if (i || j || k) axes.push([i, j, k])
if (layout !== 'cube') {
  axes.length = 0
  let seed = { held: 451618, extra: 931129, blind: 71801209, unseen: 316274011 }[layout]
  const rand = () => (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 4294967296
  for (let i = 0; i < 24; i++) axes.push([rand() * 2 - 1, rand() * 2 - 1, rand() * 2 - 1])
}
for (const axis of axes) {
  const p = new Pilot(src, branch !== 'fixed')
  if (branch === 'pure') p.setPure(true)
  // Use the exact same physical request as the cockpit. Re-normalizing
  // an already scaled vector can change the last bits on oblique axes.
  const unit = new Vector3(...axis).normalize()
  const target = new Attitude().setFromAxisAngle(unit, Number(angle) * rad)
  const initial = logarithm(new Attitude(), target)
  assert(initial.distanceTo(unit.multiplyScalar(Number(angle) * rad)) < 1e-12)
  const command = {
    target,
    local: new Vector3(),
    track: true,
    turning: true,
    continuous: Number(times) > 18,
    boost: mode === 'fast',
  }
  let angular = null,
    settled = null,
    tailSpeed = 0,
    off = 0,
    distance = 0,
    min = Number(angle),
    regression = 0,
    stop = 0,
    concurrent = 0
  let pending = 0,
    onset = null
  const exportPath = paths && src.equipment && branch !== 'fixed'
  const poses = exportPath ? [record(p)] : null
  for (let t = 1; t <= ticks; t++) {
    p.step(command)
    // Fixed loadout. A repeated joint vector only changes the global
    // rigid transform, so consecutive duplicates need a single mesh test.
    if (exportPath && p.q.some((x, j) => x !== poses.at(-1).q[j])) poses.push(record(p))
    if (p.pulse?.plan || (p.strokes.waiting && !p.strokes.path)) pending++
    if (p.w.length() >= 0.5 * rad) onset ??= t * dt
    const delta = logarithm(new Attitude(), p.R)
    distance += (p.w.length() * dt) / rad
    const u = Math.min(1, Math.max(0, delta.dot(initial) / initial.lengthSq()))
    off = Math.max(off, delta.addScaledVector(initial, -u).length() / rad)
    if (p.manifold.total > 1 && Math.max(...p.dq.map(Math.abs)) > 1e-5) concurrent += dt
    const err = p.turnError / rad,
      spin = p.w.length() / rad
    regression = Math.max(regression, err - min)
    min = Math.min(min, err)
    // Independent velocity check. All qualification trials start from
    // rest with no translation command, so the reference velocity is zero.
    if (err <= 0.5 && spin <= 0.5) angular ??= t
    else angular = null
    const speed = p.velocity.length()
    if (angular !== null && speed <= 0.05 + 1e-10) {
      settled ??= t
      tailSpeed = Math.max(tailSpeed, speed)
    } else {
      settled = null
      tailSpeed = 0
    }
    const [lo, hi] = src.motors.urdf_bounds_rad
    stop = Math.max(stop, ...p.q.map((x, j) => Math.max(lo[j] - x, x - hi[j])))
    assert(Number.isFinite(p.turnError + p.power.total + p.w.length() + p.impulse))
  }
  const d = p.deviation.read()
  assert(d.horizon_s >= Number(times))
  const ok =
    settled !== null &&
    (ticks - settled) * dt >= 0.5 &&
    d.within_limits &&
    !p.power.violations &&
    stop < 1e-7
  for (const { choice, candidates } of p.selections) {
    assert(choice.eligible === candidates.length && candidates.length > 0)
    assert(choice.objective === (mode === 'fast' ? 'time' : 'balanced'))
    assert(candidates.every((c) => Number.isFinite(c.score) && choice.score <= c.score + 1e-10))
    for (const c of [choice, ...candidates]) {
      // Reconstruct the scalar from raw efforts independently of loss.js.
      const expected =
        mode === 'fast'
          ? c.duration_s
          : (weights.attitude * c.angle_deg) / 30 +
            (weights.work * c.positive_J) / src.motors.combined_W +
            (weights.fuel * c.impulse_Ns) / p.chain.mass +
            (weights.time * c.duration_s) / 3
      assert(Math.abs(c.score - expected) < 1e-9 && c.duration_s > 0)
    }
  }
  if (branch === 'pure') {
    assert(p.impulse === 0 && p.ballistic().max_error_m === 0 && p.ballistic().max_dH_Nms === 0)
  }
  const row = {
    axis,
    mass_kg: p.chain.mass,
    angular_entry_s: angular !== null && (ticks - angular) * dt >= 0.5 ? angular * dt : null,
    settled_s: ok ? settled * dt : null,
    tail_peak_m_s: ok ? tailSpeed : null,
    end_deg: p.turnError / rad,
    rate_deg_s: p.w.length() / rad,
    regression_deg: regression,
    off_axis_deg: off,
    travel_deg: distance,
    peak_m: d.peak_m,
    peak_m_s: d.peak_m_s,
    dv_m_s: d.terminal_m_s,
    extra_ok: d.within_limits,
    decision_s: p.selections[0]?.time_s ?? null,
    pending_ticks: pending,
    onset_s: onset,
    initial: p.selections[0]?.choice ?? null,
    initial_source: p.selections[0]?.motion_source ?? null,
    selections: p.selections.length,
    priced: p.selections.reduce((n, z) => n + z.candidates.length, 0),
    positive_J: p.power.positiveJ,
    impulse_Ns: p.impulse,
    equivalent_kg: p.impulse / src.propellant.effective_m_s,
    peak_W: p.power.peak,
    single_W: p.power.jointPeak,
    overloads: p.power.violations,
    excess_deg: stop / rad,
    concurrent_s: concurrent,
    selected: p.turnChoice || null,
  }
  if (exportPath) {
    const label = [key, layout, angle, times, branch, mode, priority, trials.length].join('-')
    writeFileSync(join(paths, label + '.json'), JSON.stringify(poses))
  }
  trials.push(row)
  console.log(
    axis.join(','),
    ok ? row.settled_s : null,
    row.impulse_Ns.toFixed(1),
    row.end_deg.toFixed(2),
    row.rate_deg_s.toFixed(3),
  )
}
writeFileSync(
  out,
  JSON.stringify(
    {
      vehicle: key,
      urdf: src.urdfHash,
      mode,
      branch,
      layout,
      weights,
      degrees: Number(angle),
      dt_s: dt,
      ticks,
      trials,
    },
    null,
    2,
  ) + '\n',
)
