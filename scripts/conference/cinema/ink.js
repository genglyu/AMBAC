// A constant-size drawing surface keeps units, charts and burnt-in captions legible.
import { g, jpeg, clamp, lerp, mix, phase, smooth } from '../../documentary/studio.js'
import { W, H } from '../lab.js'
export { W, H, g, jpeg, clamp, lerp, mix, phase, smooth }
export const white = '#f1f5f8',
  grey = '#adbfcd',
  pale = '#d0dee8',
  muted = '#829bad',
  black = '#07121e',
  sea = '#55ead2',
  blue = '#73bdff',
  gold = '#ffce78',
  fire = '#ff9268',
  rose = '#ff8387',
  lineColor = '#375269'
export const PI = Math.PI,
  tau = PI * 2
export const zh = '"Noto Sans CJK SC","Droid Sans Fallback",sans-serif'
export const number = '"Ubuntu Sans","Liberation Sans","Noto Sans CJK SC",sans-serif'
export const code = '"DejaVu Sans Mono","Noto Sans CJK SC",monospace'
export const radians = (a) => (a * PI) / 180
export const degrees = (a) => (a * 180) / PI
export const format = (n, count = 2) => (Math.abs(n) < 10 ** -count * 0.5 ? 0 : n).toFixed(count)
// A frame time describes the state on screen. A cutoff is a positive duration.
export function duration(t, count = 2) {
  if (!Number.isFinite(t) || t <= 0) throw Error('Invalid maneuver duration')
  const unit = 10 ** -count
  return (t < 0.5 * unit ? '<' + unit.toFixed(count) : t.toFixed(count)) + ' s'
}
export const stamp = (t, count = 2) => (t === 0 ? '初态' : duration(t, count))
export const color = (hex, a) =>
  hex +
  Math.round(clamp(a) * 255)
    .toString(16)
    .padStart(2, '0')
export const ticks = (n, f) => Array.from({ length: n }, (_, i) => f(i))
export const windowed = (x, a, b, r = 0.45) => phase(x, a, a + r) * phase(x, b, b - r)
export function save(alpha = 1) {
  g.save()
  g.globalAlpha *= clamp(alpha)
}
export function back() {
  g.restore()
}
export function clip(x, y, w, h) {
  g.beginPath()
  g.rect(x, y, w, h)
  g.clip()
}
export function filled(x, y, w, h, c) {
  g.fillStyle = c
  g.fillRect(x, y, w, h)
}
export function line(x, y, u, v, c = lineColor, width = 2, dash = []) {
  path(
    [
      [x, y],
      [u, v],
    ],
    c,
    width,
    dash,
  )
}
export function path(xy, c, w = 2, dash = [], fill = null) {
  if (!xy?.length) return
  g.beginPath()
  g.moveTo(xy[0][0], xy[0][1])
  for (let i = 1; i < xy.length; i++) g.lineTo(xy[i][0], xy[i][1])
  if (fill) {
    g.closePath()
    g.fillStyle = fill
    g.fill()
  }
  if (c && w > 0) {
    g.strokeStyle = c
    g.lineWidth = w
    g.setLineDash(dash)
    g.stroke()
    if (dash.length) g.setLineDash([])
  }
}
export function circ(x, y, r, c, w = 0, start = 0, end = tau) {
  if (r <= 0) return
  g.beginPath()
  g.arc(x, y, r, start, end)
  if (w) {
    g.strokeStyle = c
    g.lineWidth = w
    g.stroke()
  } else {
    g.fillStyle = c
    g.fill()
  }
}
export function beam(x, y, u, v, c = sea, w = 4, head = 15) {
  const length = Math.hypot(u - x, v - y)
  if (length < 3) return
  const r = Math.min(length * 0.53, head),
    a = ((u - x) / length) * r,
    b = ((v - y) / length) * r
  line(x, y, u - a * 0.77, v - b * 0.77, c, w)
  path(
    [
      [u, v],
      [u - a + 0.42 * b, v - b - 0.42 * a],
      [u - a - 0.42 * b, v - b + 0.42 * a],
    ],
    null,
    0,
    [],
    c,
  )
}
export function gradient(x, y, u, v, stops) {
  const f = g.createLinearGradient(x, y, u, v)
  for (let [i, c] of stops) f.addColorStop(i, c)
  return f
}
export function glow(x, y, r, inner, outer, ctx = g) {
  const f = ctx.createRadialGradient(x, y, 0, x, y, r)
  f.addColorStop(0, inner)
  f.addColorStop(1, outer)
  ctx.fillStyle = f
  ctx.fillRect(x - r, y - r, r * 2, r * 2)
}
export function font(s, w = 400, f = zh) {
  g.font = `${w} ${s}px ${f}`
}
export function txt(
  str,
  x,
  y,
  size = 30,
  c = white,
  bold = 400,
  align = 'left',
  max = Infinity,
  f = zh,
  stroke = 0,
) {
  if (str === null || str === undefined) return
  if (typeof str === 'number' && !isFinite(str)) throw Error('Missing numeric reading')
  const text = String(str)
  if (/NaN|undefined|Infinity/.test(text) || ![x, y, size].every(Number.isFinite))
    throw Error(text + ' label')
  font(size, bold, f)
  g.textAlign = align
  g.textBaseline = 'middle'
  let width = g.measureText(text).width
  if (width > max + 0.5) {
    const k = max / width
    if (k < 0.77) throw Error(`Insufficient measure for ${text}: ${width.toFixed(0)} vs ${max}`)
    font(size * k, bold, f)
    width = g.measureText(text).width
  }
  if (stroke > 0) {
    g.lineWidth = stroke
    g.strokeStyle = '#04111daa'
    g.strokeText(text, x, y)
  }
  g.fillStyle = c
  g.fillText(text, x, y)
  return width
}
export const num = (str, x, y, s = 37, c = white, align = 'left', w = 600, max = Infinity) =>
  txt(str, x, y, s, c, w, align, max, number)
export const mono = (str, x, y, s = 27, c = pale, align = 'left', w = 400, max = Infinity) =>
  txt(str, x, y, s, c, w, align, max, code)
export function tag(label, x, y, c = sea, max = Infinity) {
  filled(x, y - 10, 5, 23, c)
  txt(label, x + 20, y, 26, c, 700, 'left', max)
}
export function stat(x, y, w, label, value, c = sea) {
  txt(label, x, y, 27, grey)
  num(value, x + w, y, 35, c, 'right', 600)
}
export function marker(x, y, c = sea, s = 6) {
  circ(x, y, s + 5, color(black, 0.85))
  circ(x, y, s, c)
  circ(x, y, s + 5, color(c, 0.64), 1.5)
}
function texture() {
  const d = document.createElement('canvas')
  d.width = W
  d.height = H
  const b = d.getContext('2d', { alpha: false })
  b.fillStyle = '#040b14'
  b.fillRect(0, 0, W, H)
  glow(450, 360, 1130, '#183347', '#0e223000', b)
  glow(1650, 625, 1050, '#142e45', '#10233800', b)
  glow(1020, 860, 830, '#0e293680', '#071c2e00', b)
  let seed = 628
  const rand = () => (seed = (1664525 * seed + 1013904223) >>> 0) / 4294967296
  for (let i = 0; i < 2450; i++) {
    let x = rand() * W,
      y = rand() * H,
      l = rand() ** 5
    b.fillStyle = `rgba(${rand() > 0.13 ? '195,222,245' : '255,233,189'},${0.08 + l * 0.61})`
    let r = 0.57 + l * 0.85
    b.fillRect(x, y, r, r)
    if (l > 0.945) glow(x + 0.5, y + 0.5, r * 4, '#a5d6fa48', '#5aa5ed00', b)
  }
  return d
}
let bg
export function sky() {
  g.resetTransform()
  g.globalAlpha = 1
  g.lineCap = 'round'
  g.lineJoin = 'round'
  g.setLineDash([])
  g.drawImage((bg ||= texture()), 0, 0)
}
export const chapters = [
  '',
  '转身',
  '原理',
  '求解',
  '速度',
  '代价',
  '方向',
  '适应',
  '学习',
  '外力',
  '落地',
  '设计',
]
export function header(c, sub = '') {
  filled(
    0,
    0,
    W,
    148,
    gradient(0, 0, 0, 148, [
      [0, '#020a14d9'],
      [1, '#020a1400'],
    ]),
  )
  const x = 68
  filled(x, 51, 6, 46, sea)
  num(c.chapter, x + 23, 73, 37, sea, 'left', 700)
  txt(c.title, x + 100, 70, 45, white, 700, 'left', 1120)
  if (sub) txt(sub, 1850, 72, 27, pale, 400, 'right', 560)
  else {
    const z = chapters[+c.chapter] || '复核'
    num('AMBAC', 1724, 73, 27, pale, 'right', 700)
    line(1748, 60, 1748, 85, muted, 2)
    txt(z, 1848, 71, 26, sea, 500, 'right')
  }
}
export function captions(c, t) {
  const cap = c.captions.find(([a, b]) => a <= t && t < b)
  filled(
    0,
    949,
    W,
    131,
    gradient(0, 949, 0, 1080, [
      [0, '#01081200'],
      [0.43, '#010812aa'],
      [1, '#010812f2'],
    ]),
  )
  if (cap) {
    save()
    g.shadowColor = '#000b'
    g.shadowBlur = 6
    txt(cap[2], 960, 1005, 45, '#fafcff', 700, 'center', 1696, zh, 6)
    back()
  }
}
export function band(x, y, w, at, last, c = sea, markers = []) {
  line(x, y, x + w, y, color(pale, 0.28), 4)
  if (at > 0) line(x, y, x + w * clamp(at / last), y, c, 5)
  markers.forEach(([t, remark, col = gold]) => {
    const u = x + (w * t) / last
    line(u, y - 10, u, y + 10, col, 2)
    if (remark) txt(remark, u, y - 29, 24, col, 500, 'center')
  })
  circ(x + w * clamp(at / last), y, 7, c)
}
export function timer(x, y, t, total, label = '', c = sea) {
  const width = mono(stamp(t), x, y, 32, c, 'right', 700)
  if (label) txt(label, x - width - 24, y, 25, pale, 400, 'right')
  if (total != null) band(x - 370, y + 34, 370, t, total, c)
}
export function gauge(cx, y, vmax, scale = 1) {
  const length = scale * vmax
  line(cx - length / 2, y, cx + length / 2, y, grey, 2)
  for (let a of [-1, 1]) line(cx + (length / 2) * a, y - 6, cx + (length / 2) * a, y + 6, grey, 2)
  mono(vmax + ' m', cx, y - 24, 22, grey, 'center')
}
export function mult(r) {
  if (r === 0) return '定格'
  if (r === 1) return '原速'
  return `${+r.toFixed(4)}×`
}
