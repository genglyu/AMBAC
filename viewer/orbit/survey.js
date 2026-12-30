// Independent, wheel-driven identification of a rigid change in a known kinematic tree.
// The estimator below accepts a nominal calibration, noisy optical samples and
// accelerometer samples only. The simulated plant and the random seed stay outside it.
import { Quaternion, Vector3 } from 'three'
import { Chain, dt, logarithm, increment } from './mechanics.js'

const V = (...a) => new Vector3(...a)
const axis = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
  [0.67, -0.82, 0.53],
]
export const steps = 36
export const pulseTicks = steps * 4
export const surveyTicks = pulseTicks * axis.length
export const sensors = { angle_rad: 1e-6, acceleration_m_s2: 2e-5 }
export const impactRadius = 0.78

export function generator(seed) {
  if (!Number.isSafeInteger(seed) || seed < 0 || seed > 0xffffffff)
    throw Error('Invalid trial seed')
  return () => {
    seed = (Math.imul(1664525, seed) + 1013904223) >>> 0
    return (seed + 0.5) / 4294967296
  }
}
const gaussian = (rng) => Math.sqrt(-2 * Math.log(rng())) * Math.cos(2 * Math.PI * rng())
const error = (rng, sigma) => V(...[0, 1, 2].map(() => gaussian(rng) * sigma))
const labelling = {
  intact: '完整',
  light: '机身减重',
  left: '缺左臂并减重',
  right: '缺右臂并减重',
  supplyL: '左侧刚性载荷',
  supplyR: '右侧刚性载荷',
  twin: '双侧载荷',
}
export const describe = (key) => labelling[key]
export const choices = (src) => [
  'intact',
  'light',
  ...(src.moving ? [] : ['left', 'right']),
  'supplyL',
  'supplyR',
]
export function condition(src, seed, kind = 'random') {
  const random = generator(seed)
  random()
  random()
  if (kind === 'random') {
    const a = choices(src).slice(1)
    kind = a[Math.floor(random() * a.length)]
  }
  if (![...choices(src), 'twin'].includes(kind)) throw Error('Incompatible challenge')
  const v =
    kind === 'intact'
      ? 0
      : kind === 'light' || kind === 'left' || kind === 'right'
        ? -src.bodyMass[0] * (0.04 + 0.15 * random())
        : 300 + 2450 * random()
  return { kind, kg: v }
}

function addMass(model, index, x, m) {
  // Accumulate the tensor about the new link centre, not the joint origin.
  const r = V(...x),
    c = V(...model.offset[index]),
    old = model.bodyMass[index]
  const centre = c
    .clone()
    .multiplyScalar(old)
    .addScaledVector(r, m)
    .divideScalar(m + old)
  const a = c.sub(centre).toArray(),
    b = r.sub(centre).toArray()
  const squared = (y) => y.reduce((s, v) => s + v * v, 0)
  const calc = (v, i, j) => (i === j ? squared(v) : 0) - v[i] * v[j]
  const J = model.tensor[index]
  model.tensor[index] = J.map((row, i) =>
    row.map(
      (v, j) =>
        v + old * calc(a, i, j) + m * (calc(b, i, j) + (i === j ? 0.4 * impactRadius ** 2 : 0)),
    ),
  )
  model.offset[index] = centre.toArray()
  model.bodyMass[index] += m
}

export function altered(src, { kind, kg }) {
  if (!Number.isFinite(kg) || ![...choices(src), 'twin'].includes(kind))
    throw Error('Unrecognised condition')
  const out = { ...src, loads: [], removed: null }
  for (const key of ['bodyMass', 'tensor', 'offset', 'maxRate', 'maxAccel'])
    out[key] = src[key].slice()
  if (kind === 'intact') {
    if (kg !== 0) throw Error('Unexpected perturbation')
  } else if (['light', 'left', 'right'].includes(kind)) {
    if (kg > 0 || kg < -0.25 * src.bodyMass[0]) throw Error('Invalid hull loss')
    const fraction = 1 + kg / src.bodyMass[0]
    out.tensor[0] = src.tensor[0].map((row) => row.map((x) => x * fraction))
    out.bodyMass[0] += kg
    if (kind !== 'light') {
      const side = (out.removed = kind === 'left' ? 'l' : 'r')
      for (const [i, joint] of src.visual.joints.entries())
        if (joint.name.endsWith('_' + side)) {
          if (src.ports.some((p) => p.link === i + 1)) throw Error('Arm-mounted nozzle')
          out.tensor[i + 1] = src.tensor[i + 1].map((row) => row.map(() => 0))
          out.bodyMass[i + 1] = out.maxRate[i] = out.maxAccel[i] = 0
        }
    }
  } else {
    if (kg <= 0 || kg > 3200) throw Error('Invalid added mass')
    for (const side of kind === 'twin' ? ['l', 'r'] : [kind === 'supplyL' ? 'l' : 'r']) {
      const index = 1 + src.visual.joints.findIndex((j) => j.name === 'elbow_' + side)
      if (index === 0) throw Error('No forearm')
      const x = src.offset[index].map((a) => a * 1.94)
      out.loads.push({ index, x })
      addMass(out, index, x, kg)
    }
  }
  out.mass = out.bodyMass.reduce((a, b) => a + b)
  return out
}

const torque = (src, i) =>
  V(...src.wheelTorque)
    .multiply(V(...axis[i]))
    .multiplyScalar(0.92)
const sign = (k) => (k < steps || k >= 3 * steps ? 1 : -1)
const duration = steps * dt
const halfAngle = (a, b, c) => logarithm(a, b).add(logarithm(c, b)).multiplyScalar(0.5)

// Sensor front end. The body axes are clamped at rest; the vehicle is free.
// h is ramped through two equal opposite lobes, so both phase displacement
// of the body and terminal wheel momentum cancel, without a state reset.
export class Sweep {
  constructor(src, rng) {
    this.src = src
    this.rng = rng
    this.body = new Chain(src).pose(src.q0)
    this.R = new Quaternion()
    this.h = V()
    this.w = V()
    this.n = 0
    this.rows = []
  }
  readOptical() {
    return increment(this.R.clone(), error(this.rng, sensors.angle_rad), 1)
  }
  step() {
    if (this.n >= surveyTicks) throw Error('Survey already complete')
    const i = Math.floor(this.n / pulseTicks),
      k = this.n % pulseTicks
    if (!k) {
      this.opt = [this.readOptical()]
      this.samples = []
    }
    const change = torque(this.src, i).multiplyScalar(dt * sign(k))
    const rate = this.h
      .clone()
      .addScaledVector(change, 0.5)
      .negate()
      .applyMatrix3(this.body.inverse)
    const alpha = change
      .clone()
      .multiplyScalar(-1 / dt)
      .applyMatrix3(this.body.inverse)
    const c = this.body.com
    const a = alpha
      .cross(c)
      .add(rate.clone().cross(rate.clone().cross(c)))
      .negate()
    this.samples.push(a.add(error(this.rng, sensors.acceleration_m_s2)).toArray())
    this.h.add(change)
    increment(this.R, rate, dt)
    this.w.copy(this.h).negate().applyMatrix3(this.body.inverse)
    this.n++
    if (k + 1 === 2 * steps || k + 1 === pulseTicks) this.opt.push(this.readOptical())
    if (k + 1 === pulseTicks) {
      this.rows.push({ optical_xyzw: this.opt.map((q) => q.toArray()), accel_m_s2: this.samples })
      if (this.h.length() > 1e-7 || this.R.angleTo(new Quaternion()) > 1e-6)
        throw Error('Survey did not close')
    }
  }
}

function features(r) {
  const valid = (a, n) => Array.isArray(a) && a.length === n && a.every(Number.isFinite)
  if (
    r?.optical_xyzw?.length !== 3 ||
    !r.optical_xyzw.every((v) => valid(v, 4) && Math.abs(Math.hypot(...v) - 1) < 1e-8) ||
    r?.accel_m_s2?.length !== pulseTicks ||
    !r.accel_m_s2.every((v) => valid(v, 3))
  )
    throw Error('Incomplete sensor packet')
  const phi = halfAngle(...r.optical_xyzw.map((u) => new Quaternion(...u)))
  // The acceleration statistic follows the known command signs.
  const acc = V()
  r.accel_m_s2.forEach((x, k) => acc.addScaledVector(V(...x), sign(k) / pulseTicks))
  return { phi, acc }
}

function residual(chain, nominal, data, i) {
  const alpha = torque(nominal, i).negate().applyMatrix3(chain.inverse)
  const phi = alpha.clone().multiplyScalar(duration ** 2)
  const acc = alpha.cross(chain.com).negate()
  const r = phi.distanceTo(data.phi) / (Math.sqrt(1.5) * sensors.angle_rad)
  const a = acc.distanceTo(data.acc) / (sensors.acceleration_m_s2 / Math.sqrt(pulseTicks))
  return r * r + a * a
}
function fit(kind, src, rows, score) {
  const evaluate = (kg) => {
    const model = altered(src, { kind, kg })
    const chain = new Chain(model).pose(src.q0)
    const train = rows.slice(0, 3).reduce((r, d, i) => r + score(chain, src, d, i), 0)
    return { kind, kg, train, chain }
  }
  if (kind === 'intact') return evaluate(0)
  let [lo, hi] = kind.startsWith('supply') ? [1, 3200] : [-0.25 * src.bodyMass[0], 0]
  const t = (Math.sqrt(5) - 1) / 2
  let a = evaluate(hi - t * (hi - lo)),
    b = evaluate(lo + t * (hi - lo))
  for (let n = 0; n < 27; n++) {
    if (a.train < b.train) {
      hi = b.kg
      b = a
      a = evaluate(hi - t * (hi - lo))
    } else {
      lo = a.kg
      a = b
      b = evaluate(lo + t * (hi - lo))
    }
  }
  return a.train < b.train ? a : b
}

export function identify(nominal, packet) {
  return rank(nominal, packet, residual)
}

// Both the historical signal and the limb probes supply these two
// observations. Each experiment must supply its own physics residual.
export function rank(nominal, packet, score) {
  if (!Array.isArray(packet) || packet.length !== 4) throw Error('Missing confirmation')
  const rows = packet.map(features)
  const ranking = choices(nominal).map((k) => fit(k, nominal, rows, score))
  ranking.sort((a, b) => a.train - b.train)
  const original = ranking.find((h) => h.kind === 'intact')
  // A near-zero perturbation is not distinguishable from the original vehicle.
  const best = original.train < 46 && original.train - ranking[0].train < 16 ? original : ranking[0]
  const validation = score(best.chain, nominal, rows[3], 3)
  const gap = ranking[1].train - ranking[0].train
  const reason =
    best.train > 64
      ? 'fit'
      : validation > 32
        ? 'confirmation'
        : best !== original && gap < 16
          ? 'ambiguity'
          : null
  const observed = rows.map((r) => ({ radians: r.phi.toArray(), acceleration: r.acc.toArray() }))
  const scores = ranking.map(({ kind, kg, train }) => ({ kind, kg, train }))
  const out = { observed, scores, validation, reason }
  if (reason) return { ...out, choice: null }
  const { kind, kg, chain } = best
  return { ...out, choice: { kind, kg, mass: chain.parts[0].total, com: chain.com.toArray() } }
}
