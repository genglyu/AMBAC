// A rehearsal can supply a reference trajectory, never a valve opening,
// burst credit or an achieved velocity. The executor measures all three.
import { Vector3 } from 'three'
import { criteria } from './loss.js'
import { rad } from './mechanics.js'
import archive from './actions.json' with { type: 'json' }

export function actionKey(v, boost) {
  const axes = v.toArray().map((x) => (Math.abs(x) < 1e-7 ? 0 : Math.sign(x)))
  if (new Vector3(...axes).normalize().distanceToSquared(v) > 1e-14) return null
  return (boost ? '+' : '=') + axes.join(',')
}

// The build also verifies the complete installation and recipe file. Check
// mutable simulation inputs separately, including mass distribution and
// actuator limits in experiments that retain the nominal URDF identity.
export function configuration(s) {
  const text = JSON.stringify([
    s.urdfHash,
    s.skinHash,
    s.survey,
    s.profile,
    s.mass,
    s.bodyMass,
    s.tensor,
    s.offset,
    s.parent,
    s.q0,
    s.bounds,
    s.maxRate,
    s.maxAccel,
    s.ports,
    s.supply,
    s.manifold,
    s.motors,
    s.inhibited,
    s.propellant,
    s.equipment?.sha256,
    Object.values(s.equipment?.items || {}).map((x) => [
      x.name,
      x.mass,
      x.com,
      x.inertia,
      x.arm_deg,
      x.sha256,
    ]),
  ])
  let code = 0x811c9dc5
  for (let j = 0; j < text.length; j++) code = Math.imul(code ^ text.charCodeAt(j), 16777619)
  return code >>> 0
}

function applicable(p, b) {
  const src = p.calibration,
    c = p.chain
  const book = p.actionBook === undefined ? archive.vehicles?.[src.name] : p.actionBook
  if (
    !book ||
    b.brake ||
    b.excluded?.size ||
    b.tolerance !== 0.2 ||
    p.noPropellant ||
    p.preparing ||
    p.model !== c ||
    !p.articulated ||
    src.loads?.length ||
    src.absentLinks?.length ||
    c.loose ||
    c.throw ||
    c.tuck ||
    c.change ||
    !!c.kit !== !!src.equipment ||
    (c.kit && c.hand !== c.kit.order[0]) ||
    (src.weights && src.weights !== criteria.weights)
  )
    return null
  return book
}

// A sight sweep changes both the direction and the initial limb posture.
// Borrow only complete, previously fitted tracks as extra starting guesses.
// All of them go back through prediction, pricing and the equipment sweep.
export function nearby(p, b, body) {
  const book = applicable(p, b)
  if (
    !book ||
    book.model !== configuration(p.calibration) ||
    Math.abs(p.chain.mass - book.mass) > 1e-6
  )
    return []
  const fits = []
  for (const [key, a] of Object.entries(book.actions)) {
    if (a.seed || a.task !== 'requested') continue
    const direction = new Vector3(...key.slice(1).split(',').map(Number)).normalize()
    if (direction.dot(body) < 0.5) continue
    fits.push({
      sample: a.sample,
      pace: a.pace,
      path: a.path,
      servo: a.servo,
      forces: a.forces,
      time: a.decision.duration_s,
      positive_J: a.decision.positive_J,
    })
  }
  return fits
}

// Match the measured state at handoff. A previous command name on its
// own does not identify a trim or even the attitude of a coasting craft.
export function handoff(p, wanted, aim) {
  const inv = p.R.clone().invert()
  return [
    ...p.q,
    ...p.manifold.ports.flatMap((port) => port.servo.toArray()),
    ...wanted.clone().applyQuaternion(inv).toArray(),
    ...inv.multiply(aim).toArray(),
  ]
}

export function matches(state, measured) {
  return (
    state.length === measured.length && state.every((v, i) => Math.abs(v - measured[i]) <= 1e-6)
  )
}

function lookup(p, b, book) {
  const src = p.calibration
  const local = p.motion?.input.clone().normalize()
  const next = local && actionKey(local, b.boost)
  if (next && book.links?.[next] && p.readyTrim && p.freeSpin() < 1e-8 && p.H.length() < 0.001) {
    const state = handoff(p, b.entry, b.aim)
    const match = book.links[next].find((a) => matches(a.start, state))
    if (match) return [next, match]
  }
  if (
    p.H.length() > 1e-6 ||
    p.R.angleTo(b.aim) > 1e-6 ||
    p.manifold.ports.some((j) => j.servo.lengthSq() > 1e-14)
  )
    return []
  const ready = src.q0.slice()
  if (src.equipment?.items.launcher)
    ready.splice(4, 4, ...src.equipment.items.launcher.arm_deg.map((x) => x * rad))
  if (ready.some((q, j) => Math.abs(q - p.q[j]) > 1e-8)) return []
  const key = actionKey(b.entry.clone().applyQuaternion(p.R.clone().invert()), b.boost)
  return [key, key && book.actions[key]]
}

export function recall(p, b, seeds) {
  const book = applicable(p, b)
  if (!book || b.guided || p.dq.some((v) => Math.abs(v) > 1e-8)) return false
  const [key, a] = lookup(p, b, book)
  if (
    !a ||
    book.model !== configuration(p.calibration) ||
    Math.abs(p.chain.mass - book.mass) > 1e-6
  )
    return false
  const seed = a.seed ? seeds.poses[a.seed[0]]?.[a.seed[1]] : null
  if (a.seed && seed?.sample !== a.sample) return false
  for (const field of ['path', 'servo', 'forces']) b[field] = a[field] ?? seed[field]
  b.sample = a.sample
  b.normal = new Vector3(...a.normal)
  b.terminal = p.R.clone().multiply(p.R.clone().fromArray(a.terminal))
  b.pace = a.pace
  b.forecast = a.forecast
  b.fallback = b.boost && a.forecast > b.tolerance
  b.launch = a.launch
  b.lateCost = a.lateCost
  b.waitForTrim = a.waitForTrim
  b.available = true
  b.elapsed = 0
  b.decision = {
    ...a.decision,
    source: 'replay',
    retrieved: key,
    ...(a.start && { handoff: true }),
    projected: a.task === 'projected',
    refit: false,
    eligible: 1,
    tested: 1,
  }
  b.ranking = [{ ...b.decision, candidate: b.sample }]
  return true
}
