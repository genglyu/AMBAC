// Short-horizon mixed control. Treat the movement-only allocation as a
// reference. Compare complete valve vectors, including the option to keep
// that allocation. No acceleration or torque is applied by this predictor.
import { Vector3 } from 'three'
import { rad, clamp } from './mechanics.js'
import { loss } from './loss.js'

const V = () => new Vector3()
const snapshot = (e) => e.ports.map((b) => b.force)
const set = (e, f) => {
  for (let i = 0; i < f.length; i++) e.ports[i].force = f[i]
}
function sum(e, c) {
  const F = V(),
    M = V()
  let total = 0
  for (const b of e.ports) {
    F.addScaledVector(b.f, b.force)
    M.addScaledVector(b.arm, b.force)
    total += b.force
  }
  return { a: F.divideScalar(c.mass), alpha: M.applyMatrix3(c.inverse), total }
}
const signed = (a, b) => a.dot(b) / Math.max(1e-9, b.length())
export function assist(p, control, h, free, rates, error) {
  const e = p.manifold,
    c = p.model
  const base = snapshot(e)
  const actual = sum(e, c)
  const translation = !!p.motion
  const adding = !!(control.roll || control.turning || !translation)
  const aim = adding ? error.clone() : V()
  const speed = control.boost ? 42 * rad : 30 * rad
  const target = aim.clone().multiplyScalar(3.5).clampLength(0, speed)
  const limb = V()
  for (let j = 0; j < rates.length; j++) limb.addScaledVector(c.parts[j + 1].response, rates[j])
  const rate = free.clone().add(limb)
  const residual = target.clone().sub(rate)
  if (residual.length() < 0.001 && free.length() < 0.0001) return
  const drift = p.deviation,
    ref = drift.reference
  ref.copy(actual.a).applyQuaternion(p.R)
  const cone = translation && control.boost && p.burn?.fired && !p.burn.fallback
  const keep = p.articulated && !translation && !control.roll
  const dt = clamp(0.3 + aim.length() * 0.55, 0.3, 0.65)
  const predicted = aim.clone().addScaledVector(rate, -dt)
  const requested = residual.clone().multiplyScalar(4).applyMatrix3(c.locked)
  const reference = actual.a.clone().multiplyScalar(c.mass)
  const correction = drift.active.dv
    .clone()
    .addScaledVector(drift.active.dx, 0.15)
    .multiplyScalar(-1.5 * c.mass)
  const linear = reference.clone().add(correction.applyQuaternion(p.R.clone().invert()))
  let picked = base,
    decision = null,
    count = 0
  // Use strictly the same angular/linear objective for each alternative.
  // Once within the angle band, remove residual angular momentum.
  const check = (kind, proposed) => {
    const d = proposed.a.clone().sub(actual.a).applyQuaternion(p.R)
    const diff = proposed.alpha.clone().sub(actual.alpha)
    let scale = 1
    if (kind !== 'base') {
      scale = drift.scale(d, h, cone ? p.wanted : null, control.tolerance ?? 0.2)
      if (diff.dot(residual) <= 0 && free.length() < 0.002) return
      // Only assume future full torque for as long as the coast and
      // terminal speed margins allow. Hard checks run again after slew.
      if (scale < 1e-7) return
    }
    let pulse = dt
    if (kind !== 'base') {
      if (d.lengthSq() > 1e-15) {
        const margin = Math.max(0, drift.active.maxV - drift.active.dv.length())
        pulse = clamp(margin / (d.length() * scale), h, dt)
      }
      const along = signed(diff, residual)
      if (along > 1e-6) pulse = Math.min(pulse, Math.max(h, residual.length() / (along * scale)))
    }
    const future = predicted.clone().addScaledVector(diff, -scale * pulse * (dt - 0.5 * pulse))
    const end = free.clone().addScaledVector(diff, scale * pulse)
    const path = future
      .clone()
      .addScaledVector(aim, -clamp(future.dot(aim) / Math.max(aim.lengthSq(), 1e-10), 0, 1))
    // Terminal stopping time and overshoot are part of completion time.
    const braking = Math.max(0.06, signed(diff, residual))
    const brakingTime = end.length() / braking
    const stopError = end
      .clone()
      .multiplyScalar(0.5 * brakingTime)
      .sub(future)
      .length()
    const predictedTime = dt + Math.max(brakingTime, stopError / (keep ? 0.3 : 0.12))
    const impulse = actual.total * dt + scale * pulse * (proposed.total - actual.total)
    const score = loss(
      p.calibration,
      c.mass,
      { angle: path.length() / rad, positive: p.power.total * dt, impulse, seconds: predictedTime },
      control.boost,
    )
    count++
    if (!decision || score.score < decision.score - 1e-10) {
      decision = { task: 'assist', kind, ...score }
      picked = kind === 'base' ? base : e.ports.map((b, j) => base[j] + (b.force - base[j]) * scale)
    }
  }
  check('base', actual)
  if (!translation) {
    e.couple(c, requested)
    if (e.ports.some((b) => b.force)) check('couple', sum(e, c))
  }
  for (const weight of [0.085, 0.8]) {
    set(e, base)
    e.solve(c, linear, requested, weight)
    e.command(c, snapshot(e))
    if (!e.ports.some((b) => b.force)) continue
    check('pulse', sum(e, c))
  }
  set(e, picked)
  ref.setScalar(0)
  decision.eligible = count
  p.assistance = decision
}
