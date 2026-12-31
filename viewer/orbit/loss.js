// Feasibility (travel, interference, supply, pointing, drift and
// completion) is checked separately. Never pay to relax one of those
// constraints. All ordinary costs below are dimensionless.
export const criteria = Object.freeze({
  weights: Object.freeze({ attitude: 0.2, work: 0.15, fuel: 0.15, time: 0.5 }),
  angle_deg: 30,
  drive_s: 1,
  gain_m_s: 1,
  time_s: 3,
  horizon_s: 6,
  responseShare: 0.35,
})
export const weightKeys = ['time', 'attitude', 'work', 'fuel']
export const defaultBias = Object.freeze(weightKeys.map((key) => 100 * criteria.weights[key]))
export const validBias = (v) =>
  Array.isArray(v) &&
  v.length === 4 &&
  v.every((x) => Number.isInteger(x) && x >= 0 && x <= 100) &&
  v.some((x) => x > 0)
export function normalizeBias(values) {
  if (!validBias(values)) throw Error('至少一项权重必须大于零')
  const sum = values.reduce((a, b) => a + b, 0)
  const w = Object.fromEntries(weightKeys.map((k, i) => [k, values[i] / sum]))
  return weightKeys.every((k) => w[k] === criteria.weights[k]) ? criteria.weights : Object.freeze(w)
}
export function loss(
  src,
  mass,
  { angle, positive, impulse, seconds, onset = seconds },
  fast = false,
) {
  const s = criteria,
    w = src.weights || s.weights
  const kg = impulse / src.propellant.effective_m_s
  const components = {
    attitude: (w.attitude * angle) / s.angle_deg,
    work: (w.work * positive) / (s.drive_s * src.motors.combined_W),
    fuel: (w.fuel * kg) / ((mass * s.gain_m_s) / src.propellant.effective_m_s),
    time: (w.time * ((1 - s.responseShare) * seconds + s.responseShare * onset)) / s.time_s,
  }
  return {
    objective: fast ? 'time' : 'balanced',
    score: fast ? seconds : Object.values(components).reduce((a, b) => a + b, 0),
    angle_deg: angle,
    positive_J: positive,
    impulse_Ns: impulse,
    equivalent_kg: kg,
    duration_s: seconds,
    response_s: onset,
    components,
  }
}

// Compare the same requested +1 m/s, including time spent moving the
// limbs and vectoring the bells. Shift compares projected speed gained
// over the same input window, subject to the same mechanical limits.
export function translationCost(src, mass, x, fast, measurement = null, burst = null) {
  const rate = x.along
  const [onset, nominal, impulse, positive, nominalGain] = measurement || [
    x.time,
    x.time + criteria.gain_m_s / rate,
    (x.total_N * criteria.gain_m_s) / rate,
    x.positive_J,
    rate * Math.max(0, criteria.horizon_s - x.time),
  ]
  // Higher flow shortens the powered leg only. It changes neither the
  // predicted impulse per m/s nor the joint and gimbal transit time.
  const seconds = burst ? onset + burst.duration(Math.max(0, nominal - onset), onset) : nominal
  const span = Math.max(0, criteria.horizon_s - onset)
  const gain = burst && span > 0 ? (nominalGain * burst.gain(span, onset)) / span : nominalGain
  const result = loss(src, mass, {
    angle: (x.peak + x.angle) / 2,
    positive,
    impulse,
    seconds,
    onset,
  })
  result.source = measurement && !burst ? 'replay' : 'forecast'
  result.gain_m_s = gain
  if (fast) {
    result.objective = 'gain'
    // If all candidates are too late, use time to the first m/s.
    result.score = gain > 0 ? -gain : seconds
  }
  return result
}
export function profile(limits, pace = 1) {
  return !limits || pace === 1
    ? limits
    : { ...limits, acc: limits.acc * pace * pace, speed: limits.speed * pace }
}
