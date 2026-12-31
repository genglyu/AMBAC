// Payloads are mounted on the measured link tree. The massless beam and
// socket decoration never add a second copy of the post to the inertia.
import { Matrix3, Matrix4, Vector3 } from 'three'
import { Chain, rad } from './mechanics.js'
import { Attitude as Quaternion, logarithm, increment } from './rotation.js'
import { exchange, gripAt } from './transfer.js'

const V = (...x) => new Vector3(...x),
  Q = () => new Quaternion()
const matrix = (a) => new Matrix3().set(...a.flat())
const frame = (a) => Q().setFromRotationMatrix(new Matrix4().setFromMatrix3(matrix(a)))
const rotate = (J, R) => {
  const U = new Matrix3().setFromMatrix4(new Matrix4().makeRotationFromQuaternion(R))
  return U.clone().multiply(J).multiply(U.transpose())
}
export const longPress = 0.45
export const labelItem = {
  rifle: '光束步枪',
  saber: '光束军刀',
  launcher: '扎古火箭炮',
  axe: '热能斧',
  shield: '盾牌',
}

function frameAt(src, i, q) {
  const a = []
  while (i) {
    a.push(i - 1)
    i = src.parent[i]
  }
  const p = V(),
    R = Q()
  for (let j = a.length - 1; j >= 0; j--) {
    const k = a[j],
      joint = src.visual.joints[k]
    p.add(V(...joint.origin).applyQuaternion(R))
    R.multiply(Q().setFromAxisAngle(V(...joint.axis), q[k]))
  }
  return { p, R }
}

function cargo(src, active) {
  if (!active || !src.equipment) return src
  const out = { ...src, visual: { ...src.visual, joints: src.visual.joints.slice() } }
  for (const k of ['parent', 'bodyMass', 'offset', 'tensor']) out[k] = src[k].slice()
  for (const item of Object.values(src.equipment.items)) {
    out.parent.push(0)
    out.bodyMass.push(item.mass)
    out.offset.push([0, 0, 0])
    out.tensor.push(item.inertia)
    out.visual.joints.push({ origin: [0, 0, 0], axis: [0, 0, 0] })
  }
  return out
}

class Payload {
  constructor(item, src, index) {
    this.name = item.name
    this.item = item
    this.index = index
    this.hand =
      src.visual.joints.findIndex(
        (j) => j.link === (item.name === 'shield' ? 'fore_l' : 'fore_r'),
      ) + 1
    if (!this.hand) throw Error('缺少已测绘的前臂挂点')
    this.grip = V(...item.held_m)
    this.seat = item.rack_m && V(...item.rack_m)
    this.rotation = item.rack_axis && frame(item.rack_axis)
    this.attached = item.held_axis ? frame(item.held_axis) : Q()
    this.inertia = matrix(item.inertia)
    this.offset = V(...item.com)
    this.p = V()
    this.R = Q()
    this.relative = Q()
    this.held = false
    this.stowed = false
    this.rigidPart = null
    this.velocity = V()
    this.spin = V()
  }
  path(src, q, fraction) {
    const fore = frameAt(src, this.hand, q)
    const { p, R } = gripAt(src.equipment, fore, this.name, fraction)
    return { R, p: p.add(this.offset.clone().applyQuaternion(R)) }
  }
  configure(part, src, q, dq, t) {
    const f = t.position
    // In the parent frame mass, inertia and attachment are constant
    // between latch events. World poses still update at every sample.
    if (
      this.rigidPart === part &&
      part.m === this.item.mass &&
      ((f <= 0 && this.held) || (f >= 1 && this.stowed))
    )
      return
    this.stowed = f >= 1
    this.held = f <= 0
    this.rigidPart = this.held || this.stowed ? part : null
    this.velocity.setScalar(0)
    this.spin.setScalar(0)
    if (this.held || this.stowed) {
      part.up = this.held ? this.hand : 0
      if (this.held) this.relative.copy(this.attached)
      else this.relative.copy(this.rotation)
      part.pivot
        .copy(this.offset)
        .applyQuaternion(this.relative)
        .add(this.held ? this.grip : this.seat)
    } else {
      part.up = 0
      const state = this.path(src, q, f)
      this.relative.copy(state.R)
      part.pivot.copy(state.p)
      const h = 1e-5
      const sample = (dt) =>
        this.path(
          src,
          q.map((a, i) => a + dt * (dq[i] || 0)),
          f + dt * t.speed,
        )
      const a = sample(-h),
        b = sample(h)
      this.velocity.subVectors(b.p, a.p).divideScalar(2 * h)
      this.spin
        .copy(logarithm(a.R, b.R))
        .applyQuaternion(a.R)
        .divideScalar(2 * h)
    }
    part.m = this.item.mass
    if (this.held && !this.item.held_axis) part.J.copy(this.inertia)
    else part.J.copy(rotate(this.inertia, this.relative))
  }
  update(part) {
    this.R.multiplyQuaternions(part.R, this.relative)
    // Rendering and clearance both use the grip origin, not the mass centre.
    this.p.copy(this.offset).applyQuaternion(this.R).negate().add(part.p)
  }
}

export class Equipped extends Chain {
  constructor(src, active = true) {
    super(cargo(src, active))
    this.spin = new Quaternion()
    this.base = src
    this.items = new Map()
    this.extra = V()
    this.mass = src.mass
    this.kit = active ? src.equipment : null
    this.hand = this.kit?.order[0]
    this.wrist = null
    this.fixedWrist = null
    this.rightForearm = src.visual.joints.findIndex((j) => j.link === 'fore_r') + 1
    this.wristFrame = { R: Q(), p: V() }
    this.wristCenter = src.equipment && V(...src.equipment.wrist_m)
    this.change = null
    this.loose = null
    this.throw = null
    this.released = null
    this.tuck = false
    this.t = 0
    if (this.kit)
      for (const item of Object.values(this.kit.items)) {
        this.items.set(item.name, new Payload(item, src, src.bodyMass.length + this.items.size))
      }
  }
  get shield() {
    return this.items.has('shield') && !this.loose
  }
  get duration() {
    const p = this.kit?.transfer
    return p ? p.ticks / p.hz : 0
  }
  get shouldered() {
    return this.hand === 'launcher' && !this.change
  }
  get belt() {
    if (!this.kit?.items.rifle || (this.hand !== 'saber' && !this.change)) return null
    const limit = this.kit.transfer.envelope.left
    return this.tuck ? { ...limit, out_min: 8 } : limit
  }
  avoidPlate(pilot) {
    if (!this.loose || this.released.mode !== 'release') return
    // No separation impulse is applied on a short press. When a plate
    // remains alongside the left shoulder, keep the arm inboard.
    const r = this.loose.x
      .clone()
      .sub(pilot.xyz)
      .applyQuaternion(pilot.R.clone().invert())
      .add(this.com)
    this.tuck = r.y > 3 && r.y < 8 && Math.hypot(r.x, r.z - 2) < 6
  }
  get transferring() {
    return this.kit?.transfer && this.change && !this.change.waiting
  }
  path(ahead = 0) {
    return exchange(this.kit, this.hand, this.change.elapsed + ahead)
  }
  get current() {
    return this.change ? (this.kit.order.find((k) => !this.items.get(k).stowed) ?? null) : this.hand
  }
  switchGear() {
    if (!this.kit || this.change) return false
    this.change = { elapsed: 0, next: this.kit.order.find((k) => k !== this.hand), waiting: true }
    return true
  }
  progress(name, ahead) {
    if (name === 'shield') return { position: 0, speed: 0 }
    if (!this.change || this.change.waiting)
      return { position: name === this.hand ? 0 : 1, speed: 0 }
    return this.path(ahead)[name]
  }
  wristPose(ahead) {
    if (!this.wristCenter) return
    const fore = this.parts[this.rightForearm],
      rack = this.kit?.items.launcher
    const unit = this.wristFrame
    unit.p.copy(this.wristCenter).applyQuaternion(fore.R).add(fore.p)
    unit.R.copy(fore.R)
    if (!this.kit) return
    if (!this.transferring && this.fixedWrist?.hand === this.hand) {
      unit.R.multiply(this.fixedWrist.rotation)
      return
    }
    const item = this.kit.items[this.hand]
    this.wrist = {
      axis: item.axis || [
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
      ],
      held_m: item.held_m,
      wrist_deg: item.wrist_deg,
    }
    const wrist = this.transferring
      ? fore.R.clone().invert().multiply(this.path(ahead).wrist)
      : this.hand === 'launcher'
        ? frame(rack.wrist_rotation)
        : Q()
    unit.R.multiply(wrist)
    this.fixedWrist = this.transferring ? null : { hand: this.hand, rotation: wrist }
    this.wrist.held_m = V(...this.kit.anchor_m)
      .sub(this.wristCenter)
      .applyQuaternion(wrist)
      .add(this.wristCenter)
      .toArray()
    const a = new Matrix4().makeRotationFromQuaternion(wrist).elements
    this.wrist.wrist_rotation = [0, 1, 2].map((i) => [a[i], a[i + 4], a[i + 8]])
  }
  pose(q, dq = [], ahead = 0) {
    this.extra.setScalar(0)
    if (!this.kit) {
      super.pose(q)
      this.wristPose(ahead)
      return this
    }
    for (const [name, load] of this.items) {
      const c = this.parts[load.index]
      if (name === 'shield' && this.loose) {
        c.m = 0
        c.J.multiplyScalar(0)
      } else load.configure(c, this.base, q, dq, this.progress(name, ahead))
    }
    super.pose(q)
    this.mass = this.parts[0].total
    for (const [name, load] of this.items) {
      const c = this.parts[load.index]
      if (!c.m) continue
      load.update(c)
      if (!load.held && !load.stowed) {
        this.extra.add(load.spin.clone().applyMatrix3(c.J))
        this.extra.addScaledVector(V().crossVectors(c.p.clone().sub(this.com), load.velocity), c.m)
      }
    }
    this.wristPose(ahead)
    return this
  }
  spinFromMomentum(h, rates) {
    return super.omega(h, this.extra, rates)
  }
  comRate(dq) {
    const v = V()
    for (let i = 0; i < dq.length; i++) {
      const c = this.parts[i + 1]
      const lever = c.S.clone().addScaledVector(c.p, -c.total)
      v.addScaledVector(V().crossVectors(c.unit, lever), dq[i])
    }
    for (const load of this.items.values())
      v.addScaledVector(load.velocity, this.parts[load.index].m)
    return v.divideScalar(this.mass)
  }
  relativeMotion(load, dq) {
    const c = this.parts[load.index]
    const v = load.velocity.clone(),
      w = load.spin.clone()
    for (let parent = c.up; parent; parent = this.parts[parent].up) {
      const b = this.parts[parent],
        a = b.unit.clone().multiplyScalar(dq[parent - 1])
      w.add(a)
      v.add(V().crossVectors(a, c.p.clone().sub(b.p)))
    }
    return { v, w }
  }
  detach(pilot, mode) {
    if (!this.shield) return false
    const { R, w, xyz, velocity, H, q, dq } = pilot
    const load = this.items.get('shield'),
      part = this.parts[load.index]
    const m = part.m,
      mass = this.mass - m
    const offset = part.p.clone().sub(this.com)
    const motion = this.relativeMotion(load, dq)
    const relative = motion.v.sub(this.comRate(dq)).add(V().crossVectors(w, offset))
    // The hull can already be rotating faster than the backward swing.
    // Delay the latch instead of injecting an impulse into the shield.
    if (mode === 'throw' && relative.x >= -0.1) return false
    relative.applyQuaternion(R)
    const r = offset.applyQuaternion(R)
    const spin = motion.w.add(w).applyQuaternion(R)
    const orientation = R.clone().multiply(load.R)
    const angular = spin.clone().applyMatrix3(rotate(load.inertia, orientation))
    const x = xyz.clone().add(r),
      v = velocity.clone().add(relative)
    const before = {
      position: xyz.toArray(),
      velocity: velocity.toArray(),
      angular: H.toArray(),
      mass: this.mass,
    }
    // A latch transmits no separation impulse. Shift to the remaining COM,
    // removing the departing spin and the two bodies' orbital momentum.
    xyz.addScaledVector(r, -m / mass)
    velocity.addScaledVector(relative, -m / mass)
    H.sub(angular).addScaledVector(V().crossVectors(r, relative), (-m * this.mass) / mass)
    this.loose = { x, v, R: orientation, H: angular, inverse: load.inertia.clone().invert(), m }
    this.pose(q, dq)
    w.copy(this.spinFromMomentum(H.clone().applyQuaternion(R.clone().invert()), dq))
    this.released = {
      mode,
      time: pilot.time,
      before,
      position: x.toArray(),
      velocity: v.toArray(),
      relative: relative.applyQuaternion(R.clone().invert()).toArray(),
      spin: spin.toArray(),
    }
    return true
  }
  discard(pilot, back) {
    if (pilot.noPropellant || !this.shield || this.throw) return false
    if (back) this.throw = { elapsed: 0, phase: 'lift', attempt: 1 }
    else return this.detach(pilot, 'release')
    return true
  }
  command(goals) {
    if (this.kit?.transfer) {
      if (this.change) {
        // Clear the swept region before taking the weapon around the hip.
        for (let j = 14; j < 20; j++) goals[j] = this.base.q0[j]
        goals.splice(4, 4, ...this.path().arm)
      } else if (this.shouldered)
        goals.splice(4, 4, ...this.kit.items.launcher.arm_deg.map((a) => a * rad))
    }
    const belt = this.belt
    if (belt) {
      goals[0] = Math.max(goals[0], (belt.pitch_min + 4) * rad)
      goals[1] = Math.max(goals[1], (belt.out_min + 2) * rad)
    }
    if (this.throw) {
      const { phase, elapsed } = this.throw
      // With a rifle on the belt, sweep past its muzzle outboard. Bring
      // the empty palm forward under the released plate during recovery.
      const stroke = belt
        ? phase === 'lift'
          ? [8, 48, 6, 66]
          : phase === 'swing'
            ? [-44, 64, 0, elapsed < 0.07 ? 66 : 9]
            : [8, 31, -10, 79]
        : phase === 'lift'
          ? [17, 32, 6, 48]
          : phase === 'swing'
            ? [-44, 32, -2, elapsed < 0.28 ? 48 : 9]
            : null
      if (stroke) for (let j = 0; j < 4; j++) goals[j] = stroke[j] * rad
    }
    if (this.tuck) goals.splice(0, 4, ...[-7, 25, 6, 15].map((a) => a * rad))
  }
  advance(pilot, h) {
    if (this.loose) {
      const d = this.loose
      d.x.addScaledVector(d.v, h)
      const rate = (q) => d.H.clone().applyQuaternion(q.clone().invert()).applyMatrix3(d.inverse)
      const mid = increment(d.R.clone(), rate(d.R), h / 2)
      increment(d.R, rate(mid), h)
    }
    if (this.change && !this.change.waiting) {
      this.change.elapsed += h
      if (this.change.elapsed >= this.duration - 1e-10) {
        this.hand = this.change.next
        this.change = null
      }
    }
    if (this.throw) {
      const t = this.throw
      t.elapsed += h
      if (
        t.phase === 'lift' &&
        t.elapsed >= 0.62 &&
        (!this.belt || pilot.q[1] >= this.belt.release_out * rad) &&
        (pilot.q[0] >= 8 * rad || t.elapsed > 1.65)
      ) {
        t.phase = 'swing'
        t.elapsed = 0
      }
      if (
        t.phase === 'swing' &&
        pilot.q[0] < -8 * rad &&
        pilot.dq[0] < -12 * rad &&
        this.detach(pilot, 'throw')
      ) {
        t.phase = 'recover'
        t.elapsed = 0
      }
      if (t.phase === 'swing' && t.elapsed > 1.4) {
        if (t.attempt < 2) this.throw = { elapsed: 0, phase: 'lift', attempt: t.attempt + 1 }
        else this.throw = null
      } else if (t.phase === 'recover' && t.elapsed > 0.84) this.throw = null
    }
  }
}
