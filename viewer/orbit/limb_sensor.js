// Four reciprocal joint movements, with the fourth held out of fitting.
// The accelerometer sits at the trunk origin, not at the moving system COM.
import { Vector3 } from 'three'
import { dt } from './mechanics.js'
import { uniformLog } from './numbers.js'
import { Attitude, increment, sine } from './rotation.js'
import { steps, pulseTicks, surveyTicks, sensors, rank } from './survey.js'
import { Equipped } from './equipment.js'
import { Power } from './power.js'

const V = (...a) => new Vector3(...a)
const duration = steps * dt
const noise = (rng, sigma) =>
  V(
    ...[0, 1, 2].map(
      () => sigma * Math.sqrt(-2 * uniformLog(rng())) * sine(Math.PI / 2 + 2 * Math.PI * rng()),
    ),
  )
const coefficients = [
  [1, 0, 0.1, 0, 0, 0],
  [0, 0, 0, 1, 0, 0.1],
  [0, 1, 0.38, 0, 1, -0.4],
  [-0.72, 0.52, 0.6, 0.81, -0.41, 0.46],
]
function stroke(src, i) {
  const a = coefficients[i]
  const perArm = src.q0.length === 20 ? 4 : 3
  return src.q0.map((_, j) => {
    if (!src.maxRate[j] || j >= 2 * perArm) return 0
    const k = j % perArm
    if (k === 2 && perArm === 4) return 0
    return 0.003 * a[(j < perArm ? 0 : 3) + (k === perArm - 1 ? 2 : k)]
  })
}

export class Sweep {
  constructor(src, rng) {
    this.src = src
    this.rng = rng
    this.q = src.q0.slice()
    this.dq = this.q.map(() => 0)
    this.body = new Equipped(src, false).pose(this.q)
    this.power = new Power(src, this.body)
    this.R = new Attitude()
    this.w = V()
    this.n = 0
    this.rows = []
  }
  optical() {
    return increment(this.R.clone(), noise(this.rng, sensors.angle_rad), 1).toArray()
  }
  step() {
    if (this.n >= surveyTicks) throw Error('Probe already finished')
    const k = this.n % pulseTicks
    if (k === 0) {
      this.samples = []
      this.obs = [this.optical()]
      this.delta = stroke(this.src, Math.floor(this.n / pulseTicks))
    }
    const { body: c, dq, q, power } = this
    const a = this.delta.map(
      (x) => (x * (k < steps || k >= 3 * steps ? 1 : -1)) / (duration * duration),
    )
    const v = dq.map((x, j) => x + 0.5 * dt * a[j])
    const next = dq.map((x, j) => x + dt * a[j])
    c.pose(
      q.map((x, j) => x + 0.5 * dt * dq[j] + 0.125 * dt * dt * a[j]),
      v,
    )
    const rate = c.spinFromMomentum(V(), v)
    const inv = power.inverse
    const torque = inv.solve(c, rate, v, a, [])
    if (power.evaluate(dq, next, torque, true) > 1) throw Error('Probe power exceeded')
    power.record(dq, next, dt)
    const sensor = inv.linear.clone().sub(V().crossVectors(inv.angular, c.com))
    this.samples.push(sensor.add(noise(this.rng, sensors.acceleration_m_s2)).toArray())
    increment(this.R, rate, dt)
    this.q = q.map((x, j) => x + dt * v[j])
    this.dq = next
    c.pose(this.q, next)
    this.w.copy(c.spinFromMomentum(V(), next))
    this.n++
    if (k + 1 === 2 * steps || k + 1 === pulseTicks) this.obs.push(this.optical())
    if (k + 1 === pulseTicks) {
      this.rows.push({ optical_xyzw: this.obs, accel_m_s2: this.samples })
      if (
        this.w.length() > 1e-10 ||
        this.R.angleTo(new Attitude()) > 1e-6 ||
        this.q.some((x, i) => Math.abs(x - this.src.q0[i]) > 1e-9)
      )
        throw Error('Probe failed to close')
    }
  }
}

// Small-stroke midpoint approximation, separate from the forward sensor
// generator above. The signed average cancels the leading velocity-squared
// term. The remaining linear acceleration is minus the COM acceleration
// relative to the trunk, including the reaction of the trunk itself.
function score(c, nominal, data, i) {
  const d = stroke(c.src, i)
  c.pose(nominal.q0.map((x, j) => x + d[j] / 2))
  const phi = V(),
    dc = V(),
    x = V(),
    r = V()
  for (let j = 0; j < d.length; j++) {
    if (!d[j]) continue
    const b = c.parts[j + 1]
    phi.addScaledVector(b.response, d[j])
    r.copy(b.S).addScaledVector(b.p, -b.total)
    dc.addScaledVector(x.crossVectors(b.unit, r), d[j] / c.parts[0].total)
  }
  const a = dc.add(x.crossVectors(phi, c.com)).multiplyScalar(-1 / (duration * duration))
  c.pose(nominal.q0)
  return (
    phi.distanceToSquared(data.phi) / (1.5 * sensors.angle_rad ** 2) +
    (a.distanceToSquared(data.acc) * pulseTicks) / sensors.acceleration_m_s2 ** 2
  )
}
export const identify = (nominal, rows) => rank(nominal, rows, score)
