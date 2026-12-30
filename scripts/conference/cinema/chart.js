import {
  clip,
  save,
  back,
  txt,
  num,
  mono,
  line,
  path,
  marker,
  filled,
  color,
  clamp,
  white,
  grey,
  pale,
  muted,
  sea,
} from './ink.js'
import { sampleAt, interpolate } from './view.js'

export function plot(x, y, w, h, domain, range, settings = {}) {
  const X = (v) => x + (w * (v - domain[0])) / (domain[1] - domain[0]),
    Y = (u) => y + h - (h * (u - range[0])) / (range[1] - range[0])
  const p = (a, b) => [X(a), Y(b)]
  let { xt = [], yt = [], xlabel = null, ylabel = null, labelSize = 22, background = null } = settings
  if (background) filled(x, y, w, h, background)
  for (const i of xt) {
    let v = Array.isArray(i) ? i[0] : i,
      l = Array.isArray(i) ? i[1] : i
    line(X(v), y, X(v), y + h, color(muted, 0.25), 1.2)
    mono(l, X(v), y + h + 29, labelSize, grey, 'center')
  }
  for (const i of yt) {
    let v = Array.isArray(i) ? i[0] : i,
      l = Array.isArray(i) ? i[1] : i
    line(x, Y(v), x + w, Y(v), color(muted, v === 0 ? 0.72 : 0.38), v === 0 ? 1.7 : 1.2)
    mono(l, x - 20, Y(v), labelSize, grey, 'right')
  }
  if (ylabel) txt(ylabel, x, y - 37, 25, pale, 500)
  if (xlabel) txt(xlabel, x + w, y + h + 72, 24, pale, 400, 'right')
  function draw(xs, ys, c, until = Infinity, opts = {}) {
    const { dash = [], width = 4, dot = true, fade = 0.2 } = opts
    let seq = xs.map((v, i) => p(v, ys[i]))
    let now = Math.min(until, xs.at(-1))
    save()
    clip(x - 2, y - 5, w + 4, h + 10)
    if (fade > 0 && until < xs.at(-1)) path(seq, color(c, fade), width * 0.62, dash)
    let frame = sampleAt(now, xs)
    let value = interpolate(ys, frame)
    seq = seq.slice(0, frame[0] + 1)
    seq.push(p(now, value))
    path(seq, c, width, dash)
    back()
    if (dot) marker(X(now), Y(value), c, 5)
    return value
  }
  function guide(v, c = white) {
    line(X(v), y, X(v), y + h, color(c, 0.42), 2, [4, 6])
  }
  return { X, Y, p, x, y, w, h, l: x, r: x + w, b: y + h, draw, guide }
}

export function bar(x, y, w, h, value, max, c, label = '', valueText = '', opts = {}) {
  filled(x, y, w, h, opts.bg || color(grey, 0.13))
  filled(x, y, clamp(value / max) * w, h, c)
  if (label) txt(label, x, y - 31, 27, pale, 500)
  if (valueText) num(valueText, x + w, y - 32, 33, c, 'right', 650)
}
export function opposite(x, y, w, value, max, c, detail) {
  const delta = w * 0.5 * clamp(value / max, -1, 1)
  const origin = x + w / 2
  line(x, y, x + w, y, color(grey, 0.18), 21)
  if (Math.abs(delta) > 0.5) filled(delta < 0 ? origin + delta : origin, y - 10.5, Math.abs(delta), 21, c)
  line(origin, y - 20, origin, y + 20, white, 2)
  if (detail) num(detail, value >= 0 ? x : x + w, y - 35, 28, c, value >= 0 ? 'left' : 'right')
}
export function key(x, y, title, c = sea, size = 26) {
  line(x, y + 2, x + 29, y + 2, c, 5)
  return txt(title, x + 42, y, size, pale, 500)
}
export function countRow(x, y, w, name, a, b, max, c = sea, unit = '', factor = 1) {
  txt(name, x, y, 28, pale, 500, 'left', 210)
  const p = x + 229,
    k = w - 374
  if (a !== null) {
    bar(p, y - 15, k, 11, a * factor, max, muted)
    bar(p, y + 4, k, 12, b * factor, max, c)
  } else bar(p, y - 8, k, 16, b * factor, max, c)
  num(b + unit, x + w, y, 36, c, 'right')
}
export function progressCells(x, y, n, total, columns, size, c, empty = '#294355') {
  for (let i = 0; i < total; i++) {
    filled(
      x + (i % columns) * size,
      y + Math.floor(i / columns) * size,
      size - 3,
      size - 3,
      i < n ? c : empty,
    )
  }
}
