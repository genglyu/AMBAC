// Body-frame grip and shoulder path shared with ambac.twin.transfer.
// Each phase is reversible and starts and ends with zero speed. The two
// clips support both weapons while the empty hand travels between them.
import { Vector3 } from 'three'
import { clamp } from './mechanics.js'
import { Attitude } from './rotation.js'

const vec = (a) => new Vector3(...a)
const X = vec([1, 0, 0]),
  Y = vec([0, 1, 0]),
  Z = vec([0, 0, 1])
const turn = (axis, angle) => new Attitude().setFromAxisAngle(axis, angle)
const handle = turn(Y, -Math.PI / 2)
const axis = (a) => turn(Z, a[4]).multiply(turn(Y, a[5])).multiply(turn(X, a[6]))

// The intervals are either uniform motion or uniform acceleration.
function sample(path, hz, tick) {
  const { samples, angles, rates, ticks } = path
  const t = clamp(tick, 0, ticks)
  let i = 1
  while (t > samples[i]) i++
  const at = t - samples[i - 1],
    u = at / (samples[i] - samples[i - 1])
  const v0 = rates[i - 1]
  const v = v0.map((x, j) => x + u * (rates[i][j] - x))
  const q = angles[i - 1].map((x, j) => x + ((0.5 * at) / hz) * (v[j] + v0[j]))
  return { q, v }
}

export function exchange(kit, hand, seconds) {
  const {
    transfer: program,
    order: [first, last],
  } = kit
  const { phases, hz, ticks } = program
  const sign = hand === first ? 1 : -1
  const t = clamp(sign > 0 ? seconds * hz : ticks - seconds * hz, 0, ticks)
  const [stow, reach, draw] = phases
  const end = stow.ticks + reach.ticks
  const { q, v } =
    t < stow.ticks
      ? sample(stow, hz, t)
      : t < end
        ? sample(reach, hz, t - stow.ticks)
        : sample(draw, hz, t - end)
  const wrist = axis(q)
  if (first === 'launcher' && t < stow.ticks) wrist.multiply(handle)
  return {
    wrist,
    arm: q.slice(0, 4),
    rates: v.slice(0, 4).map((x) => x * sign),
    [first]: { position: t / stow.ticks, speed: (sign * hz) / stow.ticks },
    [last]: { position: (ticks - t) / draw.ticks, speed: (-sign * hz) / draw.ticks },
  }
}

export function gripAt(kit, fore, name, fraction) {
  const { phases, hz } = kit.transfer
  const first = name === kit.order[0]
  const path = phases[first ? 0 : 2]
  const tick = (first ? fraction : 1 - fraction) * path.ticks
  const R = axis(sample(path, hz, tick).q)
  const W = name === 'launcher' ? R.clone().multiply(handle) : R
  const point = vec(kit.wrist_m)
  const lever = vec(kit.anchor_m).sub(point)
  const p = point.applyQuaternion(fore.R).add(fore.p).add(lever.applyQuaternion(W))
  return { R, p }
}
