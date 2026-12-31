import { Vector3 } from 'three'

const left = new Vector3()
const smooth = (t) => t * t * (3 - 2 * t)

// Screen fraction only. Keep camera displacement out of the flight reference frame.
export class Framing {
  offset = 0
  direction = 0
  elapsed = 0
  start = 0
  peak = 0
  fired = false

  update(side, acceleration, camera, dt) {
    const direction = Math.sign(side)
    if (direction !== this.direction) {
      this.direction = direction
      this.fired = false
    }
    if (direction && !this.fired) {
      left.set(0, 1, 0).applyQuaternion(camera)
      // A held key, trim motion, or velocity left over from an earlier burn
      // cannot start the camera kick. Wait for thrust on the requested side.
      if (direction * acceleration.dot(left) > 0.005) {
        this.fired = true
        this.elapsed = 0
        this.start = this.offset
        this.peak = -direction * 0.075
      }
    }
    this.elapsed += dt
    const t = this.elapsed
    this.offset =
      t < 0.23
        ? this.start + (this.peak - this.start) * smooth(t / 0.23)
        : this.peak * (1 - smooth(Math.min(1, (t - 0.23) / 0.99)))
  }
}
