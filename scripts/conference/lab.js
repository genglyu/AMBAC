// Physical poses come from the trial files. Keep the inertial origin independent
// of the moving torso; presentation lights and the lens do not affect dynamics.
import * as T from 'three'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { vehicle } from './mobile.js'
import { coupling } from './line.js'
import { missingArm } from '../../viewer/twin/ms/absence.js'
import { webgl, machine, rigid, file, V, Qi, interpolate, sampleAt } from '../documentary/studio.js'

export const W = 1920,
  H = 1080
export const kit = webgl
const gl = kit.getContext(),
  ext = gl.getExtension('WEBGL_debug_renderer_info')
window.device = ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : 'WebGL2'
window.healthy = () => !gl.isContextLost()
kit.toneMapping = T.ACESFilmicToneMapping
kit.shadowMap.enabled = true
kit.shadowMap.type = T.PCFShadowMap
kit.setClearColor(0, 0)
const scene = new T.Scene()
const env = new RoomEnvironment()
const capture = new T.PMREMGenerator(kit)
scene.environment = capture.fromScene(env, 0.06, 0.1, 100, { size: 128 }).texture
env.dispose()
capture.dispose()
const sky = new T.HemisphereLight(0xd0e7fc, 0x847f80, 0.74)
const sun = new T.DirectionalLight(0xfff1da, 2.9)
sun.shadow.mapSize.set(2048, 2048)
sun.shadow.bias = -0.00017
sun.shadow.normalBias = 0.03
const rim = new T.DirectionalLight(0x9cdeff, 3.8)
const soft = new T.DirectionalLight(0x99b5ff, 0.85)
sky.position.set(0, 0, 1)
scene.add(sky, sun, sun.target, rim, rim.target, soft, soft.target)
const calibrated = new WeakSet()
export const up = V([0, 0, 1])
export const craft = ['rx78', 'zaku', 'ball', 'zeong', 'oggo']
export const rigs = {
  rx78: { size: 23, at: [0, 0, -1.25], name: '高达', model: 'RX-78-2' },
  zaku: { size: 23, at: [0, 0, -1.25], name: '扎古', model: 'MS-06' },
  ball: { size: 26, at: [3, 0, 0], name: '铁球', model: 'RB-79' },
  zeong: { size: 28, at: [0, 0, 1.1], name: '吉翁号', model: 'MSN-02' },
  oggo: { size: 20, at: [0, 0, -3.2], name: '食人魔机动舱', model: 'MP-02A' },
}
export async function actor(key) {
  const p = await machine(key)
  if (!p.data.latest.film.rated)
    Object.assign(p.data.latest.film, await file('new/' + key + '.json'))
  return p
}
export async function prepare(keys) {
  for (const k of keys) {
    if (k.startsWith('mech-')) await rigid(k.slice(5))
    else if (craft.includes(k)) await actor(k)
    else await file(k)
  }
}
export async function pose(s) {
  const { key, which = 'rated', time = 0, mode = 'study' } = s
  if (mode === 'line') return coupling(which, time)
  if (mode === 'space' || mode === 'ground') return (await vehicle(key, which, mode)).pose(time)
  if (key.startsWith('mech-')) {
    const a = (await rigid(key.slice(5))).pose(time)
    return { ...a, origin: interpolate(a.z.com, a.pair), hull: a.members[0], time }
  }
  const p = await actor(key)
  if (key === 'rx78' && (which === 'early' || which === 'on-time'))
    p.data.latest.film[which] ||= await file('new/' + which + '.json')
  if (mode === 'study' && which === 'closed')
    p.data.latest.film.closed ||= await file('new/closed-' + key + '.json')
  if (mode === 'study' && /^repeat[36]$/.test(which))
    p.data.latest.film[which] ||= await file('new/repeat-' + key + '-' + which.at(-1) + '.json')
  if (mode === 'study' && (which === 'budget' || which === 'rotors'))
    p.data.latest.film[which] ||= await file('new/' + which + '-' + key + '.json')
  if (mode === 'study' && which.startsWith('fuel-'))
    p.data.latest.film[which] ||= (await file('new/fuel-' + key + '.json'))[which.slice(5)]
  if (mode === 'study' && which.startsWith('observed-'))
    p.data.latest.film[which] ||= await file('new/' + which + '.json')
  const removed = mode === 'study' ? p.data.latest.film[which]?.absent : null
  let omit = null
  if (removed?.length && !s.mechanics) {
    omit = ['l', 'r'].find(
      (side) =>
        removed.length === 2 &&
        removed.includes('upper_' + side) &&
        removed.includes('fore_' + side),
    )
    if (!s.armMask || !omit || !['ball', 'zeong'].includes(key))
      throw Error('Unsupported skin for detached links')
  }
  missingArm(p.skin.group, p.data, omit)
  const a = p.pose(mode, which, time, s)
  if (s.mechanics) {
    const absent = a.z?.absent || []
    for (const group of a.hull.children) {
      if (!group.children.some((c) => c.name === 'fore_l')) continue
      for (const part of group.children) part.visible = !absent.includes(part.name)
    }
  }
  const position = s.at || (a.z?.world ? interpolate(a.z.world, a.pair) : [0, 0, 0])
  a.hull.position.fromArray(position)
  const origin = a.z?.com
    ? interpolate(a.z.com, a.pair)
    : a.z?.tracks
      ? interpolate(a.z.tracks[0], a.pair)
      : [0, 0, 0]
  const shield = a.plate
    ? V(a.plate.slice(0, 3)).applyQuaternion(a.hull.quaternion).add(a.hull.position).toArray()
    : null
  return { ...a, origin, time, shield }
}
export function optics({
  w = W,
  h = H,
  x = w / 2,
  y = h / 2,
  span = 26,
  axis = [1, -0.77, 0.28],
  target = [0, 0, 0],
  fov = 22,
  roll = 0,
  turn = 0,
  ortho = false,
} = {}) {
  const cam = ortho
    ? new T.OrthographicCamera(
        ((-w / h) * span) / 2,
        ((w / h) * span) / 2,
        span / 2,
        -span / 2,
        0.02,
        5000,
      )
    : new T.PerspectiveCamera(fov, w / h, 0.08, 9000)
  const center = V(target)
  const dir = V(axis).normalize().applyAxisAngle(up, turn)
  const dist = ortho ? span * 4 : span / (2 * Math.tan((Math.PI * fov) / 360))
  cam.position.copy(center).addScaledVector(dir, dist)
  cam.up.copy(up)
  cam.lookAt(center)
  cam.rotateZ(roll)
  cam.setViewOffset(w, h, w / 2 - x, h / 2 - y, w, h)
  cam.updateProjectionMatrix()
  cam.updateMatrixWorld()
  function project(point) {
    const v = (point.isVector3 ? point.clone() : V(point)).project(cam)
    return [(v.x + 1) * w * 0.5, (1 - v.y) * h * 0.5, v.z]
  }
  return { cam, project, center, span, w, h }
}
function setup(o) {
  if (calibrated.has(o)) return
  o.traverse((child) => {
    if (!child.isMesh) return
    const m = child.material
    if (m.isMeshStandardMaterial || m.isMeshPhysicalMaterial) {
      child.castShadow = true
      child.receiveShadow = true
      m.side = T.DoubleSide
      m.roughness = Math.min(0.84, Math.max(0.42, m.roughness))
      m.metalness = 0.14
    }
  })
  calibrated.add(o)
}
export function render(a, lens, opts = {}) {
  const { cam, center, w, h, span } = lens
  const { lit = 'space', shadows = true, exposure = 1.31 } = opts
  setup(a.object)
  const shadow = shadows && lit !== 'flat'
  if (kit.domElement.width !== w || kit.domElement.height !== h) kit.setSize(w, h, false)
  const white = lit === 'paper'
  kit.toneMappingExposure = exposure
  scene.environmentIntensity = white ? 0.58 : 0.31
  sky.intensity = white ? 0.89 : 0.51
  sun.intensity = white ? 3.1 : 3.25
  rim.intensity = white ? 1.1 : 4.3
  soft.intensity = white ? 0.64 : 0.39
  if (sun.castShadow !== shadow) sun.castShadow = shadow
  for (const [light, dir] of [
    [sun, [-0.71, 0.95, 1.12]],
    [rim, [0.77, 0.58, -1.2]],
    [soft, [0.92, -0.48, 0.82]],
  ]) {
    light.target.position.copy(center)
    light.position
      .copy(V(dir).normalize().applyQuaternion(cam.quaternion))
      .multiplyScalar(span * 2.3)
      .add(center)
  }
  if (shadow) {
    const r = span * 0.72
    Object.assign(sun.shadow.camera, {
      left: -r,
      right: r,
      bottom: -r,
      top: r,
      near: 0.02,
      far: span * 5,
    })
    sun.shadow.camera.updateProjectionMatrix()
  }
  scene.add(a.object)
  kit.render(scene, cam)
  scene.remove(a.object)
  if (gl.isContextLost()) throw Error('Lost 3D context')
  return kit.domElement
}
export function points(a, lens) {
  const center = V(a.origin),
    origin = a.hull.position,
    project = lens.project
  const tip = (v) => project(V(v).applyQuaternion(a.hull.quaternion).add(origin))
  return {
    com: project(center),
    root: project(origin),
    basis: [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ].map(tip),
    links: Object.fromEntries(
      Array.from(a.frames || []).map(([k, m]) => [
        k,
        tip(new T.Vector3().setFromMatrixPosition(m).toArray()),
      ]),
    ),
    ports: (a.ports || []).map((v) => ({
      label: v.v.name,
      value: v.raw,
      p: project(v.mouth.clone().add(origin)),
    })),
  }
}
// Check the actual silhouette in the framebuffer, not the many hidden
// alternates and accessory meshes which also contribute to a Box3.
const scratch = new Map()
export function silhouette() {
  const w = gl.drawingBufferWidth,
    h = gl.drawingBufferHeight,
    length = w * h * 4
  if (!scratch.has(length)) scratch.set(length, new Uint8Array(length))
  const rgba = scratch.get(length)
  gl.readPixels(0, 0, w, h, gl.RGBA, gl.UNSIGNED_BYTE, rgba)
  let l = w,
    r = 0,
    t = h,
    b = 0,
    n = 0
  for (let y = 0; y < h; y++)
    for (let x = 0, j = (h - 1 - y) * w * 4 + 3; x < w; x++, j += 4) {
      if (rgba[j] < 14) continue
      l = Math.min(l, x)
      r = Math.max(r, x + 1)
      t = Math.min(t, y)
      b = Math.max(b, y + 1)
      n++
    }
  if (!n) throw Error('Empty view')
  return { l, r, t, b, coverage: n / (w * h), clip: l === 0 || t === 0 || r === w || b === h }
}
export async function frame(s) {
  const { w, h } = s
  const ht = 264,
    wd = Math.round((ht * w) / h)
  const poses = s.fitTimes || [s.time ?? 0]
  const fill = s.fill || 0.89
  let span = s.span * 1.5,
    x = wd / 2,
    y = ht / 2
  for (let i = 0; i < 6; i++) {
    let l = wd,
      r = 0,
      t = ht,
      b = 0,
      clip = false
    for (const time of poses) {
      const a = await pose({ ...s, time })
      render(a, optics({ ...s, w: wd, h: ht, x, y, span }), { ...s, shadows: false })
      const bb = silhouette()
      l = Math.min(l, bb.l)
      r = Math.max(r, bb.r)
      t = Math.min(t, bb.t)
      b = Math.max(b, bb.b)
      clip = clip || bb.clip
    }
    if (clip) {
      span *= 1.4
      x = wd / 2
      y = ht / 2
      continue
    }
    const ratio = Math.max((r - l) / wd, (b - t) / ht) / fill
    if (Math.abs(ratio - 1) < 0.01 && Math.abs(l + r - wd) < 3 && Math.abs(t + b - ht) < 3) break
    x = wd / 2 + (x - (l + r) / 2) / ratio
    y = ht / 2 + (y - (t + b) / 2) / ratio
    span *= ratio
  }
  return { ...s, x: (x * w) / wd, y: (y * h) / ht, span }
}
export async function plate(s) {
  const config = {
    target: rigs[s.key]?.at || [0, 0, 0],
    ...s,
    w: s.w || 1600,
    h: s.h || 1600,
    span: s.span || rigs[s.key]?.size || 26,
  }
  const { span, x, y, target } = s.fit || s.fitTimes ? await frame(config) : config
  const lens = optics({ ...config, x, y, span })
  const a = await pose(s)
  const canvas = render(a, lens, { lit: 'paper', ...s })
  return {
    url: canvas.toDataURL('image/png'),
    ...points(a, lens),
    bounds: silhouette(),
    lens: { span, x, y, target },
  }
}
export { T, file, V, Qi, interpolate, sampleAt }
