// Installed newtons never change. One normalized, short-duration limit
// per flying vehicle, shared by the ports and all of their supply lines.
// A dry run or a solver preview cannot spend (or restore) flight time.
export const burstSpec = Object.freeze({ multiple: 3, full_s: 2, recovery_s: 8 })
const { multiple, full_s: full, recovery_s: recovery } = burstSpec
const extra = multiple - 1
const eps = 1e-10

export class Burst {
  constructor() {
    this.left = full
    this.cooling = false
    this.used = this.recovered = this.excess = 0
    this.maximum = this.last = 0
    this.stages = {}
  }
  // No repeated on/off pulses at exhaustion. A partial burst can be
  // resumed immediately. An exhausted bank cools to full before rearming.
  limit(h) {
    return this.cooling ? 1 : 1 + extra * Math.min(1, this.left / h)
  }
  // Upper bound for a continuous, rated command starting after a coast.
  available(delay = 0) {
    return this.cooling ? full : Math.min(full, this.left + (Math.max(0, delay) * full) / recovery)
  }
  wait(delay = 0) {
    return this.cooling ? Math.max(0, recovery * (1 - this.left / full) - delay) : 0
  }
  // A command of t rated seconds uses the same total impulse at a higher
  // rate. Never assume an unavailable peak when computing stopping distance.
  duration(t, delay = 0) {
    return t - extra * Math.min(Math.max(0, t - this.wait(delay)) / multiple, this.available(delay))
  }
  gain(t, delay = 0) {
    return t + extra * Math.min(Math.max(0, t - this.wait(delay)), this.available(delay))
  }
  settle(fraction, h, stage) {
    if (!Number.isFinite(fraction) || fraction < 0 || fraction > this.limit(h) + eps)
      throw Error('喷口超出本拍可用出力')
    this.last = fraction
    this.maximum = Math.max(this.maximum, fraction)
    if (fraction > 1 + eps) {
      const spent = (h * (fraction - 1)) / extra
      this.left -= spent
      this.used += spent
      this.excess += h
      this.stages[stage] = (this.stages[stage] || 0) + spent
      if (this.left <= eps) {
        this.left = 0
        this.cooling = true
      }
    } else if (this.left < full) {
      const before = this.left
      this.left += (h * full) / recovery
      if (this.left >= full - eps) {
        this.left = full
        this.cooling = false
      }
      this.recovered += this.left - before
    }
  }
  read() {
    return {
      remaining_s: this.left,
      cooling: this.cooling,
      used_s: this.used,
      recovered_s: this.recovered,
      above_rated_s: this.excess,
      load: this.last,
      maximum: this.maximum,
      by_phase_s: { ...this.stages },
    }
  }
}
