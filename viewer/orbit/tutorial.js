// No pre-baked body states. Only button and sight inputs are scheduled.
import { dt, rad } from './mechanics.js'

export const trainingTicks = Math.round(24 / dt)
const script = [
  [10.1, 'weapon', true],
  [10.2, 'weapon', false],
  [10.4, 'look', true],
  [14.15, 'shield', true],
  [14.8, 'shield', false],
  [17.25, 'look', false],
  [17.4, 'hold', true],
  [17.55, 'hold', false],
  [19.8, 'park', true],
  [19.95, 'park', false],
].map(([t, k, on]) => [Math.round(t / dt), k, on])
const angles = [
  [10.6, 13.85, -122, 6],
  [14.55, 17.22, 122, -6],
]
function ease(t) {
  return 0.5 - 0.5 * Math.cos(Math.PI * Math.min(1, Math.max(0, t)))
}
// The MS-06 has only four outlets. Give it a longer burn before stowing
// the launcher. The other inputs and the ring position remain the same.
const cutoff = (s) => (s.src.name === 'zaku' ? 9.5 : 7.1)
export function demonstrate(s) {
  const c = s.pilot.chain
  if (s.frames === 18) {
    s.press('forward')
    s.press('boost')
  }
  if (s.frames === Math.round(cutoff(s) / dt)) {
    s.release('forward')
    s.release('boost')
  }
  for (const [n, k, on] of script)
    if (s.frames === n) {
      if ((k === 'shield' && !c.items.has('shield')) || (k === 'weapon' && !c.kit)) continue
      if (on) s.press(k)
      else s.release(k)
    }
  for (const [a, b, x, y] of angles) {
    const d = b - a,
      t = s.seconds
    const gain = rad * (ease((t + dt - a) / d) - ease((t - a) / d))
    if (gain) s.gaze(x * gain, y * gain)
  }
  s.tick()
  s.demonstrated = s.frames
}

export function cue(s, key) {
  const t = s.seconds
  if (t < cutoff(s)) {
    if (t > 2.5)
      return {
        rx78: '背包主喷管与足底喷口共同加速',
        zaku: '四个喷口分配平移与转向推力',
        zeong: '倾转裙甲，手部方口辅助转向',
        ball: '反向俯仰力矩有限，转向较慢',
        oggo: '推进舱和桶口共同调整推力方向',
      }[s.src.name]
    return key('forward') + ' + ' + key('boost') + '  朝起步时的前方加速'
  }
  if (t < 10.1) return '松开推力，机体继续漂移'
  if (t < 12.4 && s.pilot.chain.kit) return key('weapon') + '  切换右手装备'
  if (t < 17.25) {
    if (t >= 14.15 && s.src.name === 'rx78') return '长按 ' + key('shield') + '  向身后抛盾'
    return key('look') + '  按住环视，机体目标不变'
  }
  if (t < 19.8) return key('hold') + '  让关节回到标准姿势'
  return key('park') + '  记录当前位置，尝试转向制动'
}
