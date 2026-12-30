// One non-negative scalar per measured physical aperture. A moving bell
// has one changing reaction direction. There are no virtual support jets.
import { Vector2, Vector3 } from 'three'
import { clamp, rad } from './mechanics.js'
import { Attitude as Quaternion, tangent } from './rotation.js'
import { Clearance } from './clearance.js'

const V = (...a) => new Vector3(...a),
  Y = V(0, 1, 0)
const tan = (d) => tangent(d * rad)
const H = 1e-8

function gate(p, x, y) {
  if (p.drive === 'bell') {
    const margin = x - tan(p.pitchMin)
    return margin >= -H && Math.abs(y) <= p.sideSlope + p.sideGain * margin + H
  }
  if (p.drive === 'pitch') return x <= p.pitchMax * rad + H
  return true
}

class Port {
  constructor(definition) {
    Object.assign(this, definition)
    this.local = V(...this.lip)
    this.raw = V(...this.dir).normalize()
    this.unit = this.raw.clone()
    this.flange = V()
    this.f = V()
    this.arm = V()
    this.at = V()
    this.seat = V()
    this.servo = new Vector2()
    this.demand = new Vector2()
    this.limit = tan(this.cone || 0)
    this.force = 0
    this.blocked = ''
    this.tangentNow = V()
    if (this.tangent) this.across = V(...this.tangent)
    if (this.drive === 'bell') {
      this.socket = V(...this.pivot)
      this.shell = { R: new Quaternion(), p: V() }
    }
    if (this.drive === 'hand') {
      this.ex = this.raw.clone().cross(Y).normalize()
      this.ey = this.raw.clone().cross(this.ex)
      // Prefer to throw exhaust radially clear of the arm at neutral.
      const out = V(...this.lip)
      out.addScaledVector(this.raw, -this.raw.dot(out)).normalize()
      this.bias = new Vector2(-out.dot(this.ex), -out.dot(this.ey)).multiplyScalar(tan(this.spread))
    }
  }
  geometry(chain) {
    const link = chain.parts[this.link]
    this.at.copy(this.local).applyQuaternion(link.R).add(link.p)
    if (this.drive === 'bell') this.seat.copy(this.at)
    else this.seat.fromArray(this.offset).applyQuaternion(link.R).add(link.p)
    this.f.copy(this.unit).applyQuaternion(link.R)
    this.flange.copy(this.drive === 'bell' ? this.unit : this.raw).applyQuaternion(link.R)
    if (this.across) this.tangentNow.copy(this.across).applyQuaternion(link.R)
    this.arm.copy(this.at).sub(chain.com).cross(this.f)
  }
  // All coordinates are link-local. This is identical to MainDrive's
  // slope disk, except pitch-only louvres which use a signed angle.
  aim(chain, linear, moment, intent, active) {
    const t = this.demand.set(0, 0)
    if (!active || this.drive === 'fixed') return
    const r = this.at.clone().sub(chain.com)
    const ray = V()
      .crossVectors(moment, r)
      .add(linear)
      .applyQuaternion(chain.parts[this.link].R.clone().invert())
    if (this.drive === 'pitch') {
      t.x = rad * clamp(-13.75 + 1.25 * Math.tanh(ray.x), -this.cone, this.pitchMax)
    } else if (this.drive === 'bell') {
      // Stay inside the intersection of the ignition wedge and the 15° cone.
      // Both pitch and lateral steering remain continuous over the full disk.
      const low = tan(this.pitchMin),
        high = this.limit
      const x = low + (high - low) * clamp(0.54 + 0.46 * Math.tanh(ray.x + intent.x), 0, 1)
      const side = Math.min(
        this.sideSlope + this.sideGain * (x - low),
        Math.sqrt(Math.max(0, high * high - x * x)),
      )
      t.set(x, side * Math.tanh(ray.y + intent.y * 1.4))
    } else if (this.drive === 'hand') {
      t.set(ray.dot(this.ex), ray.dot(this.ey))
        .multiplyScalar(0.38)
        .add(this.bias)
        .clampLength(0, this.limit)
    } else {
      t.set(ray.x, ray.y).multiplyScalar(0.12).clampLength(0, this.limit)
    }
  }
  slew(target, h) {
    const v = this.servo
    let permitted = gate(this, v.x, v.y)
    if (this.drive !== 'fixed') {
      const dx = target.x - v.x,
        dy = target.y - v.y
      const step = Math.min(1, (this.speed * rad * h) / Math.max(Math.hypot(dx, dy), 1e-15))
      v.x += dx * step
      v.y += dy * step
      if (this.drive === 'pitch') {
        this.unit.copy(this.raw).applyQuaternion(new Quaternion().setFromAxisAngle(Y, v.x))
      } else if (this.drive === 'hand') {
        this.unit
          .copy(this.raw)
          .addScaledVector(this.ex, v.x)
          .addScaledVector(this.ey, v.y)
          .normalize()
      } else {
        this.unit.set(v.x, v.y, 1).normalize()
        if (this.drive === 'bell') {
          const { R, p } = this.shell
          R.setFromUnitVectors(this.raw, this.unit)
          p.copy(this.socket).applyQuaternion(R).negate().add(this.socket)
          this.local.fromArray(this.lip).applyQuaternion(R).add(p)
        }
      }
      permitted &&= gate(this, v.x, v.y)
    }
    this.blocked = permitted ? '' : 'slewing'
  }
}

export class Engines {
  constructor(src, clearance = true) {
    if (src.installation !== 'ambac.installation.2' || src.jets) throw Error('需要共用测绘构型')
    this.src = src
    this.ports = src.ports.map((p) => new Port(p))
    for (const p of this.ports) {
      p.absent = src.absentLinks?.includes(p.link)
      if (p.absent) p.blocked = 'absent'
    }
    this.clearance = clearance ? new Clearance(src, this.ports) : null
    this.pointing = new Map(
      this.ports.filter((p) => p.drive === 'bell').map((p) => [p.name, p.unit.toArray()]),
    )
    this.net = V()
    this.moment = V()
    this.total = 0
    this.peakFraction = 0
    this.peakForce = 0
    this.occluded = 0
    this.delivered = new Float64Array(this.ports.length)
  }
  geometry(chain) {
    for (const p of this.ports) {
      p.geometry(chain)
      if (p.drive === 'bell') p.unit.toArray(this.pointing.get(p.name))
    }
  }
  prepare(chain, force, torque, intent, h) {
    const scale = chain.mass
    const linear = force.clone().multiplyScalar(1 / scale)
    const moment = torque.clone().multiplyScalar(1 / scale)
    const active = linear.lengthSq() + moment.lengthSq() > 1e-9 || intent.lengthSq() > 0
    for (const p of this.ports) {
      p.aim(chain, linear, moment, intent, active)
      p.slew(p.demand, h)
      if (p.absent) p.blocked = 'absent'
    }
    this.geometry(chain)
  }
  // Bounded coordinate descent. All moments are about the *current* COM.
  // Any inaccessible component remains a residual, never a free acceleration.
  fit(F, M, weight, roll) {
    const linear = F.clone(),
      moment = M.clone()
    const w = weight * weight
    for (const p of this.ports) {
      p.force = p.blocked ? 0 : p.force * 0.94
      linear.addScaledVector(p.f, -p.force)
      moment.addScaledVector(p.arm, -p.force)
      p.reg = 1e-5 + (roll && p.drive === 'bell' ? 0.8 : 0)
      p.inv = 1 / (1 + w * p.arm.lengthSq() + p.reg)
    }
    for (let pass = 0; pass < 18; pass++) {
      let peak = 0
      for (let k = 0; k < this.ports.length; k++) {
        const p = this.ports[pass % 2 ? k : this.ports.length - k - 1]
        if (p.blocked) continue
        const gradient = p.f.dot(linear) + w * p.arm.dot(moment) - p.force * p.reg
        const next = clamp(p.force + gradient * p.inv, 0, p.cap)
        const delta = next - p.force
        p.force = next
        peak = Math.max(peak, Math.abs(delta))
        linear.addScaledVector(p.f, -delta)
        moment.addScaledVector(p.arm, -delta)
      }
      if (peak < 0.01) break
    }
    let hull = 0,
      rcs = 0
    for (const p of this.ports) {
      if (!p.feed.startsWith('hand_')) hull += p.force
      if (p.aux) rcs += p.force
    }
    const ratio = Math.max(1, hull / this.src.supply, rcs / this.src.manifold)
    for (const p of this.ports) {
      if (!p.feed.startsWith('hand_')) p.force /= ratio
      if (p.force < 0.25) p.force = 0
    }
  }
  solve(chain, F, M, weight, roll = false) {
    if (F.lengthSq() + M.lengthSq() < 1e-7) {
      for (const p of this.ports) p.force = 0
      return
    }
    // Re-fit after a veto. A closed valve stays closed throughout this tick.
    for (let pass = 0; pass <= this.ports.length; pass++) {
      this.fit(F, M, weight, roll)
      let veto = false
      if (this.clearance)
        for (const p of this.ports) {
          if (p.force === 0 || p.tested) continue
          p.tested = true
          p.blocked = this.clearance.blocker(p, chain) || ''
          if (p.blocked) {
            veto = true
            this.occluded++
          }
        }
      if (!veto) break
    }
    for (const p of this.ports) p.tested = false
  }
  verifyPose(chain) {
    this.geometry(chain)
    if (!this.clearance) return
    for (const p of this.ports) {
      if (!p.force) continue
      const block = this.clearance.blocker(p, chain)
      if (block) {
        p.blocked = block
        p.force = 0
        this.occluded++
      }
    }
  }
  sum(h) {
    this.net.setScalar(0)
    this.moment.setScalar(0)
    let total = 0,
      hull = 0,
      rcs = 0,
      left = 0,
      right = 0
    for (const [i, p] of this.ports.entries()) {
      const f = p.force
      if (!(f >= 0 && f <= p.cap + 1e-7) || (f && p.blocked)) throw Error('喷口开度异常 ' + p.name)
      if (p.feed === 'hand_l') left += f
      else if (p.feed === 'hand_r') right += f
      else hull += f
      if (p.aux) rcs += f
      total += f
      this.delivered[i] += f * h
      this.net.addScaledVector(p.f, f)
      this.moment.addScaledVector(p.arm, f)
      this.peakFraction = Math.max(this.peakFraction, f / p.cap)
    }
    if (
      hull > this.src.supply + 1e-5 ||
      rcs > this.src.manifold + 1e-5 ||
      left > (this.src.hands.hand_l || 0) + 1e-5 ||
      right > (this.src.hands.hand_r || 0) + 1e-5
    )
      throw Error('超出喷口供给')
    this.total = total
    this.peakForce = Math.max(this.peakForce, this.net.length())
  }
}
