// Controller input only. Every body state in the demonstration is integrated live.
import { dt, rad } from './mechanics.js'

export const trainingTicks = 641 * 4
const schedule = [
  [0.2, 'forward', 1],
  [0.2, 'boost', 1],
  [2.25, 'forward', 0],
  [2.25, 'boost', 0],
  [3.78, 'rollRight', 1],
  [4.92, 'hold', 1],
  [5.04, 'hold', 0],
  [5.04, 'rollRight', 0],
  [5.53, 'rollLeft', 1],
  [6.79, 'rollLeft', 0],
  [7.34, 'park', 1],
  [7.46, 'park', 0],
].map(([t, key, on]) => [Math.round(t / dt), key, on])
const axes = [
  [0.84, 2.44, 19.8, 6],
  [3.25, 5.1, 8, 4],
  [5.18, 6.88, -25, -8],
  [7.6, 10.2, -74, 9],
  [11.4, 16.3, -106, -38],
  [17.1, 20.25, -63, 18],
]
function ease(phase) {
  return 0.5 - 0.5 * Math.cos(Math.PI * Math.min(1, Math.max(0, phase)))
}

export function demonstrate(s) {
  for (const [step, key, on] of schedule)
    if (s.frames === step) {
      if (on) s.press(key)
      else s.release(key)
    }
  for (const [from, to, x, y] of axes) {
    const d = to - from
    const gain = rad * (ease((s.seconds + dt - from) / d) - ease((s.seconds - from) / d))
    if (gain) s.gaze(x * gain, y * gain)
  }
  s.tick()
  s.demonstrated = s.frames
}
