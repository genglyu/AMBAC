import {
  T,
  V,
  Qi,
  file,
  render,
  pose,
  rigs,
  points,
  optics,
  sampleAt,
  interpolate,
} from '../lab.js'
import {
  g,
  save,
  back,
  clip,
  path,
  line,
  txt,
  mono,
  circ,
  color,
  glow,
  beam,
  filled,
  gradient,
  format,
  white,
  sea,
  fire,
  gold,
  blue,
  grey,
  pale,
  muted,
  black,
  ticks,
  tau,
  clamp,
} from './ink.js'
export { T, V, Qi, file, pose, optics, rigs, points, sampleAt, interpolate }
export const at = (a, field) => interpolate(a.z[field], a.pair)
export const readAt = (z, key, time) => interpolate(z[key], sampleAt(time, z.t))
export function axes(lens, a, x, y, s = 46, labels = true) {
  const cam = lens.cam
  const transform = cam.quaternion.clone().invert()
  const arrows = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ]
    .map((v, i) => {
      const b = V(v).applyQuaternion(a.hull.quaternion).applyQuaternion(transform)
      const r = V(v).applyQuaternion(transform)
      return {
        end: [b.x, -b.y],
        old: [r.x, -r.y],
        depth: b.z,
        c: [fire, sea, blue][i],
        label: 'xyz'[i],
      }
    })
    .sort((a, b) => a.depth - b.depth)
  circ(x, y, s + 18, color(black, 0.57))
  for (let r of arrows)
    line(x, y, x + s * r.old[0], y + s * r.old[1], color(grey, 0.75), 1.5, [4, 4])
  for (let r of arrows) {
    const [u, v] = r.end
    beam(x, y, x + s * u, y + s * v, r.c, 3, s * 0.2)
    if (labels && Math.hypot(u, v) > 0.5)
      mono(r.label, x + (s + 14) * u, y + (s + 14) * v, 20, r.c, 'center')
  }
  circ(x, y, 4, white)
}
export function plane(lens, opts = {}) {
  let {
    r = 12,
    z = -9,
    center = [0, 0, 0],
    step = 0,
    c = '#7ebacb',
    alpha = 1,
    polar = true,
  } = opts
  save(alpha)
  const project = (x, y) => lens.project([x + center[0], y + center[1], z + center[2]])
  if (step > 0)
    for (let j = -Math.floor(r / step); j <= r / step; j++) {
      const t = j * step,
        u = Math.sqrt(r * r - t * t)
      for (let seg of [
        [-u, t, u, t],
        [t, -u, t, u],
      ])
        path(
          [project(...seg), project(...seg.slice(2))],
          color(c, j ? 0.17 : 0.51),
          j ? 1.25 : 1.75,
        )
    }
  if (polar) {
    for (let f of [0.5, 1])
      path(
        ticks(145, (i) =>
          project(f * r * Math.cos((i * tau) / 144), f * r * Math.sin((i * tau) / 144)),
        ),
        color(c, f === 1 ? 0.59 : 0.31),
        1.6,
      )
    for (let i = 0; i < 72; i++) {
      const a = (i * tau) / 72
      const p = (l) => project(r * l * Math.cos(a), r * l * Math.sin(a))
      path([p(i % 9 === 0 ? 0.9 : 0.969), p(1)], color(c, 0.57), i % 9 === 0 ? 2.4 : 1.2)
    }
  }
  back()
}
export function shade(x, y, w, h, c = sea, alpha = 0.18) {
  save()
  g.translate(x + w * 0.5, y + h * 0.5)
  g.scale(w * 0.5, h * 0.5)
  glow(0, 0, 1, color(c, alpha), color(c, 0))
  back()
}
export function backdrop(x, y, w, h) {
  const sky = gradient(0, y, 0, y + h, [
    [0, '#102534'],
    [0.5, '#152f43'],
    [1, '#0b2032'],
  ])
  filled(x, y, w, h, sky)
}
export async function draw(s, o = {}) {
  const { x = 0, y = 0, w = 1920, h = 1080, alpha = 1, dial = null, halo = null, shadow = true } = o
  const a = await pose(s)
  const tgt = o.target ?? rigs[s.key]?.at ?? [0, 0, 0]
  const target = typeof tgt === 'function' ? tgt(a) : tgt
  const lens = optics({
    w,
    h,
    x: o.cx ?? w / 2,
    y: o.cy ?? h / 2,
    span: o.span ?? rigs[s.key]?.size ?? 25,
    axis: o.axis,
    target,
    turn: o.turn,
    roll: o.roll,
    ortho: o.ortho,
    fov: o.fov,
  })
  save(alpha)
  g.translate(x, y)
  clip(0, 0, w, h)
  if (halo) shade(0, 0, w, h, halo, o.haze ?? 0.1)
  if (o.plane) plane(lens, o.plane)
  if (o.behind) o.behind(a, lens, w, h)
  const img = render(a, lens, { shadows: shadow, exposure: o.exposure })
  g.drawImage(img, 0, 0)
  if (o.after) o.after(a, lens, w, h)
  if (dial) axes(lens, a, ...dial)
  back()
  return { a, lens }
}
// All route positions are measured. The tick marks are fixed in world space.
export function rail(lens, a, opts = {}) {
  const { height = -10, step = 10, long = 175, wide = 20, tone = blue, alpha = 1 } = opts
  const proj = lens.project,
    u = a.origin[0]
  const c = Math.floor(u / step) * step
  const n = Math.floor(long / step)
  const point = (p, q, z = height) => proj([p, q, z])
  save(alpha)
  for (let i = -n; i <= n; i++) {
    const p = c + i * step
    const f = clamp(1 - Math.abs(p - u) / long)
    const major = Math.abs(Math.round(p / step)) % 5 === 0
    const v = major ? wide : wide * 0.63
    const l = point(p, -v),
      r = point(p, v)
    if (Math.max(l[2], r[2]) > 1) continue
    path([l, r], color(tone, f * (major ? 0.62 : 0.32)), major ? 1.8 : 1)
    path([point(p, 0, height - 1), point(p, 0, height + 1)], color(pale, f * 0.75), 1.7)
    if (major && f > 0.05 && opts.labels !== false) {
      const [x, y] = point(p, 0, height - 1.7)
      mono(`${p} m`, x, y, 23, color(pale, f), 'center')
    }
    if (i === n) continue
    for (let j = -2; j <= 2; j++) {
      let l = point(p, j * wide * 0.3),
        r = point(p + step, j * wide * 0.3)
      if (Math.max(l[2], r[2]) < 1)
        path([l, r], color(tone, f * (j === 0 ? 0.69 : 0.23)), j === 0 ? 2.2 : 1.2)
    }
  }
  back()
}
export function trail(lens, z, t, series, c = sea, opts = {}) {
  const {
    start = z.t[0],
    stop = z.t.at(-1),
    ahead = false,
    prior = Infinity,
    width = 4,
    dash = [],
  } = opts
  const left = Math.max(start, t - prior),
    right = ahead ? stop : Math.min(t, stop)
  if (right <= left) return
  const p = lens.project
  const pair = sampleAt(left, z.t)
  let points = [p(interpolate(series, pair))]
  for (let i = pair[1]; i < z.t.length && z.t[i] < right; i++) points.push(p(series[i]))
  points.push(p(interpolate(series, sampleAt(right, z.t))))
  points = points.filter((v) => v[2] < 1 && v[2] > -1)
  path(points, c, width, dash)
}
export function reticle(x, y, c = sea, r = 13) {
  circ(x, y, r, '#07131a83')
  circ(x, y, r, c, 2)
  for (const [u, v] of [
    [1, 0],
    [0, 1],
    [-1, 0],
    [0, -1],
  ])
    line(x + r * 0.65 * u, y + r * 0.65 * v, x + (r + 6) * u, y + (r + 6) * v, c, 1.8)
  circ(x, y, 3, c)
}
export function hullBearing(lens, a, scale, c = sea, opts = {}) {
  const { along = [1, 0, 0], point = a.origin, offset = [0, 0] } = opts
  const [x, y] = lens.project(point)
  const end = lens.project(
    V(along).applyQuaternion(a.hull.quaternion).multiplyScalar(scale).add(V(point)),
  )
  beam(x + offset[0], y + offset[1], end[0] + offset[0], end[1] + offset[1], c, 5, 18)
  reticle(x + offset[0], y + offset[1], white, 9)
}
export const fitRigs = {
  rx78: { span: 25, plane: { z: -10.9, r: 12 } },
  zaku: { span: 25, plane: { z: -10.5, r: 12 } },
  ball: { span: 28, plane: { z: -8, r: 12 } },
  zeong: { span: 27, plane: { z: -8, r: 12 } },
  oggo: { span: 24, plane: { z: -10, r: 10 } },
}
export function id(key, x, y, c = sea, short = false) {
  const u = txt(rigs[key].name, x, y, 36, white, 700)
  if (!short) mono(rigs[key].model, x + u + 21, y + 3, 25, c)
}
export function readout(x, y, w, label, value, c = sea) {
  txt(label, x, y, 26, pale)
  mono(value, x + w, y + 2, 30, c, 'right', 700)
}
export function halfLine(x = 960, y = 146, h = 764) {
  line(
    x,
    y,
    x,
    y + h,
    gradient(x, y, x, y + h, [
      [0, color(muted, 0)],
      [0.17, color(muted, 0.58)],
      [0.8, color(muted, 0.58)],
      [1, color(muted, 0)],
    ]),
    1.6,
  )
}
export function scaleRuler(x, y, w, extent, its, opts = {}) {
  const { step = 1, main = 5, mark = null, c = sea } = opts
  line(x, y, x + w, y, lineColor(), 2)
  const f = (t) => x + w * clamp(t / extent)
  for (let i = 0; i <= extent + 0.001; i += step) {
    const major = i % main < 1e-5
    const u = f(i)
    line(u, y - 4, u, y + (major ? 12 : 5), major ? grey : muted, major ? 2 : 1)
    if (major) mono(format(i, step === 1 ? 0 : 1), u, y + 31, 22, grey, 'center')
  }
  if (mark) {
    const u = f(mark[0])
    line(u, y - 18, u, y + 12, gold, 2.3)
    txt(mark[1], u - 13, y - 25, 23, gold, 500, 'right')
  }
  for (let [i, it] of its.entries()) {
    const yy = y - (i + 1) * 9
    line(x, yy, f(it.value), yy, it.c || c, 4)
    circ(f(it.value), yy, 5, it.c || c)
  }
  function lineColor() {
    return '#526b80'
  }
}

import { frame as calibrate } from '../lab.js'
const fits = new Map()
export async function fitted(s, opts, duration, n = 10, fill = 0.83) {
  const {
    x = 0,
    y = 0,
    w,
    h,
    axis,
    target = rigs[s.key]?.at || [0, 0, 0],
    span = rigs[s.key]?.size || 26,
    ortho = true,
  } = opts
  const tag = JSON.stringify([
    w,
    h,
    axis,
    target,
    s.key,
    s.which,
    s.mode,
    s.mechanics,
    s.armMask,
    duration,
    fill,
    n,
  ])
  if (!fits.has(tag)) {
    const lens = await calibrate({
      ...s,
      mechanics: s.which?.startsWith('observed-') ? s.mechanics : false,
      span,
      target,
      w,
      h,
      axis,
      ortho,
      fill,
      fitTimes: ticks(n + 1, (i) => (i * duration) / n),
    })
    fits.set(tag, { cx: lens.x, cy: lens.y, span: lens.span, target, axis, ortho })
  }
  return draw(s, { ...opts, x, y, ...fits.get(tag) })
}
