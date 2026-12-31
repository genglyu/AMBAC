// Refit a stop from the measured velocity and current pose. A short
// route can be much quicker than turning the entire craft around a
// fixed, previously chosen thrust direction.
import library from './recipes.json' with { type: 'json' }
import { Rehearsal } from './stroke.js'
import { Engines } from './engines.js'
import { EquipmentSweep } from './interference.js'
import { Trim } from './translation.js'
import { pathEstimate } from './power.js'
import { loss } from './loss.js'
import { rad } from './mechanics.js'
import { brakePath } from './brake_path.js'
const gap = (a, b) => Math.max(...a.map((x, j) => Math.abs(x - b[j])))

function* localTrim(p, desired, choices, seeds) {
  const speed = p.velocity.length(),
    mass = p.model.mass
  const options = []
  for (const x of choices) {
    if (x.skew > 1.45 || x.acc < 0.01 || x.moment > 1e-5) continue
    const q = x.path.at(-1)
    const score = x.skew * 3 + Math.min(1, speed / x.acc) + 0.3 * Math.sqrt(gap(p.q, q))
    options.push({ ...x, path: [q], score })
    if (x.path.length > 1) options.push({ ...x, score: score + x.path.length * 0.12 })
  }
  if (seeds && !p.chain.loose && p.chain.hand === p.chain.kit?.order[0]) {
    const r = new Rehearsal(p, p.R)
    const e = new Engines(p.calibration)
    for (const g of seeds) {
      const R = r.predict(g.path)
      r.chain.pose(g.path.at(-1))
      e.position(r.chain, g.servo, 2)
      e.position(r.chain, g.servo, 2)
      if (!e.command(r.chain, g.forces)) continue
      e.sum(0)
      const skew = e.net.clone().applyQuaternion(R).angleTo(desired)
      if (skew < 0.85) options.push({ g, path: g.path, score: -1 + skew })
      yield
    }
  }
  const sweep = p.chain.kit ? new EquipmentSweep(p.manifold.clearance) : null
  options.sort((a, b) => a.score - b.score)
  const tried = []
  const ranking = []
  let best = null
  for (const x of options) {
    const { g, path } = x
    if (tried.some((v) => v.path.length === path.length && gap(v.path.at(-1), path.at(-1)) < 0.02))
      continue
    if (tried.length >= 7) break
    tried.push(x)
    const job = new Trim(p, p.R, desired, path.length)
    job.load({ path, force: mass, valves: g.forces.map((v) => v / mass), servo: g.servo }).steer()
    yield* job.balance(12, true)
    const { R, F, M, along, drift } = job.eval
    if (
      along < 0.002 ||
      M.length() > F.length() * 1e-6 ||
      drift.length() > Math.min(0.004, 0.001 / speed) * along
    )
      continue
    const e = job.valves
    const scale = Math.min(...job.f.map((f, j) => (f > 1e-8 ? e.ports[j].cap / f : Infinity)))
    if (
      !Number.isFinite(scale) ||
      !e.command(
        job.chain,
        job.f.map((f) => f * scale),
      )
    )
      continue
    e.sum(0)
    if (e.moment.length() > e.net.length() * 1e-6) continue
    const aim = e.net.clone().applyQuaternion(R).normalize()
    if (aim.angleTo(desired) > 0.004) continue
    const duration = (speed * mass) / e.net.length()
    const home = p.src.q0.slice()
    job.chain.command(home)
    if (sweep && !(yield* sweep.clearPath(job.chain, p.q, [...job.path, home]))) continue
    const travel = pathEstimate(p.calibration, job.chain, p.q, [...job.path, home])
    const cost = loss(
      p.calibration,
      mass,
      {
        angle: p.R.angleTo(R) / rad,
        positive: travel.positive_J,
        impulse: e.total * duration,
        seconds: travel.time + (p.manifold.activeBurst?.duration(duration) ?? duration),
        onset: travel.time,
      },
      p.boost,
    )
    ranking.push({ task: 'brake', sample: g.sample, refit: true, ...cost })
    if (!best || best.cost.score > cost.score)
      best = {
        cost,
        q: job.path,
        servo: e.ports.map((v) => v.servo.toArray()),
        forces: e.ports.map((b) => b.force),
        normal: e.net.clone().normalize(),
        sample: g.sample,
        R,
        drift: Math.tan(aim.angleTo(desired)),
      }
    if (best.cost.duration_s < 3.5 || (x.score < 0 && x.path.length > 4)) break
  }
  return { ranking, best, tested: tried.length }
}

export function* brakeTrim(p, burn, choices) {
  const seeds = library[p.src.name].brakes
  // A short, weak counter-thrust can require most of a return flight
  // just to cancel speed. For C, keep the original balanced banks and
  // refit the path to a useful one. Never force a local stop in between.
  let { ranking, best, tested } = burn.dock
    ? { ranking: [], best: null, tested: 0 }
    : yield* localTrim(p, burn.entry, choices, seeds)
  // Compare with continuous approaches where fixed jets would otherwise
  // require a series of separate swings to align a single chosen trim.
  if (!best || best.cost.duration_s > 3.5) {
    const batch = yield* brakePath(p, burn.entry, seeds || [], choices, burn.dock)
    tested += batch.tried
    for (const candidate of batch.results) {
      const { sample, seed, reverse, cost } = candidate
      ranking.push({ task: 'brake', sample, seed, reverse, refit: true, ...cost })
      if (!best || best.cost.score > cost.score) best = candidate
    }
  }
  if (!best) return null
  if (burn.dock) burn.dock.routed = true
  burn.path = best.q
  burn.approach = best.profile
  burn.recovery = best.recovery
  burn.approachTick = 0
  burn.servo = best.servo
  burn.forces = best.forces
  burn.normal = best.normal
  burn.sample = best.sample
  burn.forecast = best.drift
  burn.terminal = best.R
  burn.ranking = ranking
  burn.decision = {
    task: 'brake',
    sample: best.sample,
    refit: true,
    ...(best.profile ? { seed: best.seed, reverse: best.reverse } : {}),
    tested,
    eligible: ranking.length,
    ...best.cost,
  }
  return best
}
