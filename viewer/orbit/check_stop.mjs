// Shared acceptance window for the flight-control and braking replays.
// Test the observed dynamics. A controller's "settling" flag alone
// does not establish that translation, rotation and the limbs stopped.
import { dt, rad } from './mechanics.js'

const peak = (values) => Math.max(...values.map(Math.abs))
export function measureStop(p, advance) {
  const x = p.xyz.clone(),
    impulse = p.impulse,
    work = p.power.positiveJ
  const ready = p.src.q0.slice()
  p.chain.command(ready)
  let held = null,
    first = null,
    far = 0
  const before = p.velocity.clone()
  for (let i = 1; i <= Math.round(65 / dt); i++) {
    // A fractional pulse may remove the entire along-axis component
    // in one interval. Use the velocity at the start of that interval.
    before.copy(p.velocity)
    advance()
    if (before.dot(p.force) < -1e-8) first ??= i * dt
    const pose = peak(ready.map((v, j) => v - p.q[j])) / rad
    if (
      p.velocity.length() < 0.005 &&
      p.w.length() / rad < 0.5 &&
      peak(p.dq) < 0.6 * rad &&
      pose < 0.2 &&
      p.hold?.settling &&
      !p.returning
    )
      held ??= i
    else held = null
    far = Math.max(far, x.distanceTo(p.xyz))
    if (held && i - held >= Math.round(0.5 / dt)) return result(held * dt)
  }
  return result(null)

  function result(time) {
    return {
      first,
      held: time,
      residual: p.velocity.length(),
      distance: far,
      impulse: p.impulse - impulse,
      work: p.power.positiveJ - work,
      refit: p.selections.some((d) => d.choice.task === 'brake' && d.choice.refit),
    }
  }
}
