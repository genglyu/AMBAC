// No pre-baked body states. Only button and sight inputs are scheduled.
import { sine } from './rotation.js'
import { dt, rad } from './mechanics.js'

const turnFirst = {
  ball: { angle: 95, look: 20, thrust: 21, off: 26, mark: 35 },
  zeong: { angle: 95, look: 12.5, thrust: 13.5, off: 16.5, mark: 23 },
}
const mark = (s) => turnFirst[s.src.name]?.mark ?? (s.src.name === 'zaku' ? 36 : 19.8)
const delay = (s) => (s.src.name === 'zaku' ? 12 : 0)
export const markerTick = (s) => Math.round(mark(s) / dt)
export const trainingTicks = (s) =>
  s.pure ? Math.round(24 / dt) : markerTick(s) + Math.round(4.2 / dt)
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
  return 0.5 - 0.5 * sine(Math.PI / 2 + Math.PI * Math.min(1, Math.max(0, t)))
}
// The faster MS-06 thrust solution can miss this ring sideways. Demonstrate
// preparing first and using a straighter, unboosted burn instead.
const cutoff = (s) => (s.src.name === 'zaku' ? 9.5 + delay(s) : s.src.name === 'oggo' ? 4.15 : 7.1)
function turnAndBurn(s, track) {
  const k = s.frames
  const at = (t) => k === Math.round(t / dt)
  const dy = (t, d) => ease((s.seconds + dt - t) / d) - ease((s.seconds - t) / d)
  const pitch = track.angle * rad * (dy(0.2, 1.25) - dy(track.look, track.thrust - track.look))
  if (at(track.look)) s.press('look')
  if (pitch) s.gaze(0, pitch)
  if (at(track.thrust)) {
    s.press('forward')
    s.press('boost')
  }
  if (at(track.off)) {
    s.release('forward')
    s.release('boost')
  }
  if (at(track.mark)) {
    s.release('look')
    s.press('park')
    s.release('park')
  }
  s.tick()
  s.demonstrated = s.frames
}
export function demonstrate(s) {
  if (s.pure) {
    // No input event can generate propellant or translate the COM.
    if (s.frames === 18) s.gaze(0.42, -0.22)
    if (s.frames === 1200) s.press('rollRight')
    if (s.frames === 1640) s.release('rollRight')
    if (s.frames === 2100) s.press('hold')
    if (s.frames === 2112) s.release('hold')
    s.tick()
    s.demonstrated = s.frames
    return
  }
  const turn = turnFirst[s.src.name]
  if (turn) return turnAndBurn(s, turn)
  const c = s.pilot.chain
  if (s.src.name === 'zaku') {
    if (s.frames === 18) {
      s.press('trim')
      s.release('trim')
    } else if (
      s.frames > 18 &&
      s.frames < Math.round(cutoff(s) / dt) &&
      !s.preparing &&
      !s.pressed.has('forward')
    )
      s.press('forward')
  } else if (s.frames === 18) {
    s.press('forward')
    s.press('boost')
  }
  if (s.frames === Math.round(cutoff(s) / dt)) {
    s.release('forward')
    s.release('boost')
  }
  for (const [n, k, on] of script)
    if (s.frames === n + (k === 'park' ? markerTick(s) - 2376 : Math.round(delay(s) / dt))) {
      if ((k === 'shield' && !c.items.has('shield')) || (k === 'weapon' && !c.kit)) continue
      if (on) s.press(k)
      else s.release(k)
    }
  for (const [a, b, x, y] of angles) {
    const d = b - a,
      t = s.seconds - delay(s)
    const gain = rad * (ease((t + dt - a) / d) - ease((t - a) / d))
    if (gain) s.gaze(x * gain, y * gain)
  }
  s.tick()
  s.demonstrated = s.frames
}

export function cue(s, key) {
  const t = s.seconds
  if (s.pure) {
    if (t < 10) return '移动视线 · 仅用肢体追随，质心速度不变'
    if (t < 1640 * dt) return key('rollRight') + '  滚转 · 视角最多领先 45°'
    if (t < 17.5) return '放开滚转键 · 观察惯性运动'
    return key('hold') + '  恢复标准姿势，机头可能随之转动'
  }
  const turn = turnFirst[s.src.name]
  if (turn) {
    if (t < turn.look)
      return s.src.name === 'ball'
        ? '俯仰转姿 · 将主喷口转向航环后方'
        : '先摆臂，再用手部和裙甲喷口完成俯仰'
    if (t < turn.thrust) return key('look') + '  独立观察 · 将视线移回航环'
    if (t < turn.off) return key('forward') + ' + ' + key('boost') + '  机头朝下，沿视线前进'
    if (t < turn.mark) return '关闭喷口 · 沿惯性轨迹接近航环'
    return key('park') + '  标记当前位置并尝试制动'
  }
  if (t < cutoff(s)) {
    if (s.src.name === 'zaku')
      return t < 0.15 || s.preparing
        ? key('trim') + '  先调整关节和喷口方向'
        : key('forward') + '  配平就绪，沿视线推进'
    if (t > 2.5)
      return {
        rx78: '摆动四肢，让推力尽可能通过质心',
        zeong: '观察手部方口和裙底喷口的分工',
        ball: '反向俯仰力矩有限，转向较慢',
        oggo: '推进舱和桶口共同调整推力方向',
      }[s.src.name]
    return key('forward') + ' + ' + key('boost') + '  朝起步时的前方加速'
  }
  if (t < 10.1 + delay(s)) return '松开推力，机体继续漂移'
  if (t < 12.4 + delay(s) && s.pilot.chain.kit) return key('weapon') + '  切换右手装备'
  if (t < 17.25 + delay(s)) {
    if (t >= 14.15 && s.src.name === 'rx78') return '长按 ' + key('shield') + '  向身后抛盾'
    return key('look') + '  按住环视，机体目标不变'
  }
  if (t < mark(s)) return key('hold') + '  让关节回到标准姿势'
  return key('park') + '  记录当前位置，尝试转向制动'
}
