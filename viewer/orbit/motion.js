// Screen-relative steering, not a measurement of the simulated vehicle.
// W3C Device Orientation §3.1 uses intrinsic Z-X'-Y'' rotations.
import { Vector3 } from 'three'
import { Attitude, logarithm } from './rotation.js'
import { rad, clamp } from './mechanics.js'

const x = new Vector3(1, 0, 0)
const y = new Vector3(0, 1, 0)
const z = new Vector3(0, 0, 1)
const rotate = (axis, degrees) => new Attitude().setFromAxisAngle(axis, degrees * rad)
const maxGap = 350

function orientation({ alpha, beta, gamma }, screen, tilt) {
  if (!Number.isFinite(beta) || !Number.isFinite(gamma) || (!tilt && !Number.isFinite(alpha)))
    return null
  return rotate(z, tilt ? 0 : alpha)
    .multiply(rotate(x, beta))
    .multiply(rotate(y, gamma))
    .multiply(rotate(z, -screen))
    .normalize()
}

function inclination(q) {
  const up = z.clone().applyQuaternion(q.clone().invert())
  return [-Math.asin(clamp(up.x, -1, 1)), -Math.atan2(up.y, up.z)]
}

const wrap = (angle) => Math.atan2(Math.sin(angle), Math.cos(angle))
function stick(angle) {
  const t = clamp((Math.abs(wrap(angle)) / rad - 2.5) / 18, 0, 1)
  return Math.sign(wrap(angle)) * t * (0.4 + 0.6 * t)
}

export class Steering {
  constructor() {
    this.reset()
  }
  reset() {
    this.time = -Infinity
    this.pose = null
    this.reference = null
  }
  sample(event, screen, mode, now) {
    const tilt = mode === 'tilt'
    const pose = orientation(event, screen, tilt)
    if (!pose) {
      this.reset()
      return false
    }
    if (
      !this.pose ||
      this.screen !== screen ||
      this.mode !== mode ||
      now - this.time > maxGap ||
      this.pose.angleTo(pose) > 45 * rad
    ) {
      this.reference = pose.clone()
      this.zero = inclination(pose)
    }
    this.pose = pose
    this.mode = mode
    this.screen = screen
    this.time = now
    return true
  }
  center() {
    if (!this.pose) return
    this.reference.copy(this.pose)
    this.zero = inclination(this.pose)
  }
  read(now, elapsed, gain) {
    if (!this.pose || now - this.time > maxGap) return null
    const t = Math.max(0, Math.min(0.05, elapsed))
    if (this.mode === 'tilt') {
      // Ignore compass heading. Gravity alone is enough to hold a turn.
      const a = inclination(this.pose)
      return a.map((v, i) => stick(v - this.zero[i]) * 65 * rad * gain * t)
    }
    // A moving dead band suppresses jitter without losing slow deliberate
    // movement. The screen normal is ignored; Q/E retain control of roll.
    const delta = logarithm(this.reference, this.pose)
    const length = Math.hypot(delta.x, delta.y)
    const weight = length > 0 ? Math.max(0, 1 - (0.12 * rad) / length) : 0
    const fraction = Math.min(weight * (1 - Math.exp(-t / 0.024)), (t * 4) / (length * gain || 1))
    if (fraction * length < 0.00001) {
      if (Math.abs(delta.z) > 0.02) this.reference.copy(this.pose)
      return [0, 0]
    }
    this.reference.slerp(this.pose, fraction)
    return [-delta.y * fraction * gain, -delta.x * fraction * gain]
  }
}

export function motionInput(settings, inform, host = window) {
  const reader = new Steering()
  let status = 'off',
    attempt = 0,
    timeout,
    sampling = false,
    active = false
  function update(value, message = '') {
    status = value
    inform(status, message)
  }
  function receive(event) {
    const screen = host.screen.orientation?.angle ?? host.orientation ?? 0
    if (!reader.sample(event, screen, settings.motionMode, host.performance.now())) return
    if (status !== 'live') {
      host.clearTimeout(timeout)
      update('live', '已按当前握姿校准')
      if (!active) listen(false)
    }
  }
  function listen(enable) {
    if (sampling === enable) return
    reader.reset()
    sampling = enable
    if (enable) host.addEventListener('deviceorientation', receive)
    else host.removeEventListener('deviceorientation', receive)
  }
  function stop(message) {
    attempt++
    host.clearTimeout(timeout)
    listen(false)
    update('off', message)
  }
  async function toggle() {
    if (status !== 'off') return stop('已关闭体感')
    if (!host.isSecureContext) return stop('体感需要 HTTPS 或本机 localhost，可继续触控')
    const api = host.DeviceOrientationEvent
    if (!api) return stop('浏览器不支持设备方向，可继续触控')
    const id = ++attempt
    update('permission', '等待方向传感器授权')
    try {
      // Some browsers require this call during a user gesture.
      const permission = api.requestPermission ? await api.requestPermission() : 'granted'
      if (attempt !== id) return
      if (permission !== 'granted') return stop('未获得体感权限，可继续触控')
      update('waiting', '请握稳手机，等待体感读数')
      listen(true)
      timeout = host.setTimeout(() => {
        if (attempt === id && status === 'waiting') stop('未收到有效方向读数，可尝试倾斜模式或触控')
      }, 3200)
    } catch {
      if (attempt === id) stop('无法读取设备方向，请检查权限或使用触控')
    }
  }
  function read(enabled, now, elapsed) {
    if (enabled !== active) {
      active = enabled
      if (status === 'live') listen(enabled)
    }
    if (!enabled || status !== 'live') return null
    return reader.read(now, elapsed, settings.motionGain)
  }
  return { toggle, stop, read, center: () => reader.center(), reset: () => reader.reset() }
}
