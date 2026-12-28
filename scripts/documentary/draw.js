import { g, W, H, phase, PI, clamp, mix } from './studio.js'
export const paper = '#f4f7fa',
  mute = '#9db4c8',
  hint = '#71899f',
  teal = '#58e3cd',
  orange = '#ffb36b',
  blue = '#7fb9ff',
  pink = '#ee9cb6',
  red = '#f88370',
  navy = '#080f1b',
  rule = '#334759',
  pale = '#c6d4df'
export const strains = ['time', 'fuel', 'load', 'work'],
  colors = [orange, teal, blue, pink]
export const aims = ['时间最短', '推进剂最少', '峰值负荷最低', '关节正功最小']
export const keys = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
export const names = ['高达', '扎古', '铁球', '吉翁号', '食人魔']
export const ids = ['RX-78-2', 'MS-06S', 'RB-79', 'MSN-02', 'MP-02A']
export const ink = (a, s) => {
  g.save()
  g.globalAlpha *= clamp(a)
  s()
  g.restore()
}
export const sans = '"Noto Sans CJK SC",sans-serif',
  mono = '"DejaVu Sans Mono",monospace',
  latin = '"Liberation Sans","Noto Sans CJK SC",sans-serif',
  serif = '"Noto Serif CJK SC",serif'
export function tx(
  a,
  x,
  y,
  size = 36,
  color = paper,
  weight = 500,
  align = 'left',
  family = sans,
  max = 0,
  ctx = g,
) {
  ctx.save()
  ctx.textAlign = align
  ctx.fillStyle = color
  ctx.font = weight + ' ' + size + 'px ' + family
  ctx.textBaseline = 'alphabetic'
  if (max && ctx.measureText(String(a)).width > max) ctx.fillText(String(a), x, y, max)
  else ctx.fillText(String(a), x, y)
  ctx.restore()
}
export function width(a, s = 36, w = 500, f = sans) {
  g.font = w + ' ' + s + 'px ' + f
  return g.measureText(a).width
}
export const num = (s, x, y, size = 42, color = paper, align = 'left', bold = 600) =>
  tx(s, x, y, size, color, bold, align, latin)
export const small = (s, x, y, size = 24, color = mute, align = 'left') =>
  tx(s, x, y, size, color, 450, align)
export const tag = (s, x, y, color = teal, size = 24) => {
  g.save()
  g.letterSpacing = '2px'
  tx(s, x, y, size, color, 600, 'left', latin)
  g.restore()
}
export function title(a, x = 97, y = 176, size = 59) {
  tx(a, x, y, size, paper, 700)
}
export const line = (a, b, color = rule, l = 2, dash = []) => {
  g.save()
  g.lineWidth = l
  g.strokeStyle = color
  g.beginPath()
  g.setLineDash(dash)
  g.moveTo(...a)
  g.lineTo(...b)
  g.stroke()
  g.restore()
}
export const circle = (x, y, r, c = paper, stroke = 0) => {
  g.save()
  g.beginPath()
  g.arc(x, y, r, 0, 2 * PI)
  if (stroke) {
    g.lineWidth = stroke
    g.strokeStyle = c
    g.stroke()
  } else {
    g.fillStyle = c
    g.fill()
  }
  g.restore()
}
export function box(x, y, w, h, c, r = 0) {
  g.save()
  g.fillStyle = c
  g.beginPath()
  g.roundRect(x, y, w, h, r)
  g.fill()
  g.restore()
}
export const glow = (x, y, r, c, ctx = g) => {
  const a = ctx.createRadialGradient(x, y, 0, x, y, r)
  a.addColorStop(0, c)
  a.addColorStop(1, c.slice(0, 7) + '00')
  ctx.fillStyle = a
  ctx.fillRect(x - r, y - r, r * 2, r * 2)
}
export function arrow(a, b, c = teal, w = 4, h = 15, dash = []) {
  const dx = b[0] - a[0],
    dy = b[1] - a[1],
    d = Math.hypot(dx, dy)
  if (d < 3) return
  const xx = dx / d,
    yy = dy / d,
    l = Math.min(h, d / 2)
  const t = [b[0] - xx * l, b[1] - yy * l]
  line(a, [t[0] + 2 * xx, t[1] + 2 * yy], c, w, dash)
  g.save()
  g.beginPath()
  g.moveTo(...b)
  g.lineTo(t[0] + yy * l * 0.55, t[1] - xx * l * 0.55)
  g.lineTo(t[0] - yy * l * 0.55, t[1] + xx * l * 0.55)
  g.closePath()
  g.fillStyle = c
  g.fill()
  g.restore()
}
export function poly(points, c, w = 3, dash = [], closed = false) {
  if (!points.length) return
  g.save()
  g.strokeStyle = c
  g.beginPath()
  g.setLineDash(dash)
  g.lineWidth = w
  g.lineJoin = 'round'
  g.lineCap = 'round'
  g.moveTo(...points[0])
  for (let j = 1; j < points.length; j++) g.lineTo(...points[j])
  if (closed) g.closePath()
  g.stroke()
  g.restore()
}
export function point(a, c = teal, r = 7) {
  circle(...a, r + 8, c + '43')
  circle(...a, r, c)
  circle(...a, r * 0.4, paper)
}
export const corner = (a, b, c, d, s) => mix(mix(a, b, s), mix(c, d, s), s)
export function pointer(a, b, label, c = teal, side = 1, sz = 30) {
  const e = [b[0] - side * Math.min(94, Math.abs(b[0] - a[0]) * 0.47), b[1]]
  poly([a, e, b], c, 2)
  point(a, c, 6)
  tx(label, b[0] + side * 14, b[1] + 9, sz, paper, 600, side > 0 ? 'left' : 'right')
}
let randomSeed = 34291
function random() {
  randomSeed = (1664525 * randomSeed + 1013904223) >>> 0
  return randomSeed / 4294967296
}
const specks = Array.from({ length: 1430 }, () => [random() * W, random() * H, random(), random()])
const back = document.createElement('canvas')
back.width = W
back.height = H
let initialized = false
function buildBackground() {
  initialized = true
  randomSeed = 4379
  const c = back.getContext('2d')
  const sky = c.createLinearGradient(0, 0, W, H)
  sky.addColorStop(0, '#0f1c2a')
  sky.addColorStop(0.6, '#080f19')
  sky.addColorStop(1, '#081421')
  c.fillStyle = sky
  c.fillRect(0, 0, W, H)
  glow(1230, 360, 900, '#23437243', c)
  glow(155, 966, 630, '#007d8433', c)
  for (let i = 0; i < 170000; i++) {
    c.fillStyle = 'rgba(200,226,255,' + random() * 0.033 + ')'
    c.fillRect(random() * W, random() * H, 1, 1)
  }
}
export function stage(t, { focus = 1340, stars = 1, grid = false, space = false } = {}) {
  g.resetTransform()
  g.globalAlpha = 1
  g.globalCompositeOperation = 'source-over'
  if (!initialized) buildBackground()
  g.fillStyle = navy
  g.fillRect(0, 0, W, H)
  g.drawImage(back, 0, 0)
  if (focus !== null) {
    glow(focus, 492, 650, '#2e739841')
    glow(focus - 68, 602, 470, '#56b6c11d')
  }
  if (grid)
    ink(0.26, () => {
      for (let j = 0; j < 23; j++) line([96 + 80 * j, 118], [96 + 80 * j, 900], '#34506b', 1)
      for (let j = 0; j < 11; j++) line([96, 120 + 78 * j], [1856, 120 + 78 * j], '#34506b', 1)
    })
  if (stars)
    ink(stars, () => {
      for (const [x, y, a, v] of specks) {
        const rx = (x + t * (0.24 + v ** 6 * 2) + (space ? 64 * t * a : 0) + W) % W
        g.globalAlpha = stars * (0.08 + 0.45 * a ** 2)
        const r = 0.65 + 1.7 * v ** 7
        g.fillStyle = '#c9e3fb'
        g.fillRect(rx, y, r, r)
        if (a > 0.97 && v > 0.76) {
          g.globalAlpha = 0.15 * stars
          g.fillRect(rx - 3, y, 7, 1)
          g.fillRect(rx, y - 3, 1, 7)
        }
      }
    })
}
export function dial(x, y, r, phase = 0, alpha = 0.54) {
  ink(alpha, () => {
    circle(x, y, r, '#6789a3', 1.3)
    circle(x, y, r - 32, '#6789a345', 1)
    for (let i = 0; i < 120; i++) {
      const a = (2 * PI * i) / 120 + phase,
        f = (v) => [x + Math.cos(a) * v, y + Math.sin(a) * v]
      line(f(r - (i % 5 ? 6 : 15)), f(r), i % 10 ? '#597491' : '#a7bbd2', i % 10 ? 1 : 2)
    }
  })
}
export function readout(label, n, unit, x, y, c = teal, sz = 72) {
  small(label, x, y, 29, pale)
  num(n, x, y + sz + 19, sz, c)
  const w = width(n, sz, 600, latin)
  tx(unit, x + w + 12, y + sz + 18, Math.min(31, sz * 0.39), pale, 450)
}
export function timer(t, end, x = 102, y = 902, w = 590, style = '仿真时间', col = teal) {
  t = clamp(t, 0, end)
  const left = t.toFixed(end > 0.1 ? 2 : 3) + ' s',
    right = end.toFixed(end > 0.1 ? 2 : 3) + ' s'
  small(style, x, y, 24, mute)
  num(left, x + 124, y, 32, col)
  num(right, x + w, y, 26, mute, 'right', 400)
  line([x, y + 21], [x + w, y + 21], rule, 4)
  line([x, y + 21], [x + (w * t) / end, y + 21], col, 4)
  circle(x + (w * t) / end, y + 21, 5.7, col)
}
export function listLine(x, y, title, body, c = teal, ms = 34) {
  line([x, y - 23], [x, y + 5], c, 5)
  tx(title, x + 20, y, ms, paper, 660)
  small(body, x + 20, y + 48, 28, pale)
}
export function axisChart(
  x,
  y,
  w,
  h,
  {
    times,
    values,
    min,
    max,
    labels,
    names = [],
    colors = [teal],
    time,
    fmt = (t) => t,
    unit = '',
    mark = true,
    pointsize = 6,
    xticks = 4,
    show = true,
  },
) {
  const lo = times[0],
    end = times.at(-1)
  const fx = (t) => x + (w * (t - lo)) / (end - lo),
    fy = (v) => y + h * (1 - (v - min) / (max - min))
  for (let val of labels) {
    line([x, fy(val)], [x + w, fy(val)], val === 0 ? '#607a8b' : rule, val === 0 ? 1.8 : 1)
    num(fmt(val), x - 18, fy(val) + 8, 25, mute, 'right', 400)
  }
  if (unit) small(unit, x - 7, y - 29, 25)
  if (xticks)
    for (let j = 0; j <= xticks; j++) {
      const v = lo + ((end - lo) * j) / xticks
      num(
        j === xticks ? v.toFixed(1) + ' s' : String(+v.toFixed(1)),
        fx(v),
        y + h + 36,
        24,
        mute,
        j === 0 ? 'left' : j === xticks ? 'right' : 'center',
        400,
      )
    }
  const cursor = clamp(time, lo, end)
  if (mark) line([fx(cursor), y - 5], [fx(cursor), y + h], pale + '88', 2, [6, 6])
  for (const [k, vs] of values.entries()) {
    const pts = vs.map((v, i) => [fx(times[i]), fy(v)]),
      c = colors[k]
    if (show) poly(pts, c + '45', 2.5)
    let stop = times.findIndex((t) => t >= cursor)
    if (stop < 0) stop = times.length - 1
    const last = stop
      ? mix(pts[stop - 1], pts[stop], (cursor - times[stop - 1]) / (times[stop] - times[stop - 1]))
      : pts[0]
    poly([...pts.slice(0, stop), last], c, 4)
    if (mark) point(last, c, pointsize)
    if (names[k]) {
      const a = x + (k * w) / values.length
      line([a, y - 37], [a + 25, y - 37], c, 5)
      small(names[k], a + 36, y - 29, 25, pale)
    }
  }
}
export function rowChart(rows, x, y, w, dy, lo, hi, unit = '', p = 1, cols = colors) {
  for (const [j, r] of rows.entries()) {
    const yy = y + dy * j,
      c = cols[j],
      width = w - 255,
      px = x + 142
    tx(r[0], x, yy, 30, pale, 530)
    box(px, yy - 19, width, 17, '#2a4256')
    const len = width * clamp((r[1] - lo) / (hi - lo)) * phase(p, 0, 0.7)
    if (len) box(px, yy - 19, len, 17, c)
    num(r[2] + unit, x + w, yy + 2, 35, c, 'right')
  }
}
const section = [
  '',
  '原理与来源',
  '模型与解算器',
  '能耗与优化',
  '五机对照',
  '连续变向',
  '恢复与接触',
  '重力与支撑',
  '步态与平衡',
  '起跳与制动',
  '有线回收',
  '装备与任务',
  '结论与边界',
]
export function strap(shot, i, n) {
  const cv = document.createElement('canvas')
  cv.width = W
  cv.height = H
  const s = cv.getContext('2d'),
    k = Number(shot.chapter)
  if (!['open', 'origin', 'close', 'credits'].includes(shot.id)) {
    const t = (name, x, y, size, color = paper, w = 600, align = 'left', f = sans) =>
      tx(name, x, y, size, color, w, align, f, 0, s)
    s.fillStyle = teal
    s.fillRect(99, 55, 6, 25)
    t('AMBAC', 118, 78, 29, paper, 700, 'left', latin)
    t('/', 245, 79, 28, hint, 500)
    t(shot.chapter, 279, 78, 25, teal, 500, 'left', mono)
    t(section[k], 334, 78, 25, pale, 500)
    for (let j = 0; j < 12; j++) {
      s.fillStyle = j === k - 1 ? teal : '#466078'
      s.fillRect(1364 + j * 29, 67, 22, j === k - 1 ? 5 : 3)
    }
    t(String(i + 1).padStart(2, '0') + ' / ' + n, 1821, 79, 23, mute, 500, 'right', mono)
  }
  return cv.toDataURL('image/png')
}
