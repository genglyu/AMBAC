import * as T from 'three'
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js'
import { bind, transforms, handFrames, positionBlocks, makeBlocks } from '../../viewer/twin/ms/model.js'
import { dashRig } from '../../viewer/twin/ms/rush.js'

export const W = 1920,
  H = 1080,
  fps = 30,
  PI = Math.PI
const canvas = document.createElement('canvas')
canvas.width = W
canvas.height = H
document.body.appendChild(canvas)
export const g = canvas.getContext('2d', { alpha: false })
export const jpeg = (q) => canvas.toDataURL('image/jpeg', q)
export const webgl = new T.WebGLRenderer({
  alpha: true,
  antialias: true,
  powerPreference: 'high-performance',
  preserveDrawingBuffer: true,
})
webgl.setSize(W, H, false)
const gl = webgl.getContext(),
  ext = gl.getExtension('WEBGL_debug_renderer_info')
window.device = ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : 'WebGL 2'
webgl.toneMapping = T.ACESFilmicToneMapping
webgl.toneMappingExposure = 1.21
const world = new T.Scene()
window.healthy = () => !gl.isContextLost()
const sky = new T.HemisphereLight(0xd6e9ff, 0x8492a6, 0.76)
sky.position.set(0, 0, 1)
const light = (color, strength) => new T.DirectionalLight(color, strength)
const key = light(0xfff2db, 2.48),
  rim = light(0x90ddff, 3.85),
  fill = light(0x98bbff, 1.05)
world.add(sky, key, rim, fill)
export const V = (a) => new T.Vector3(...a),
  Qi = (a) => new T.Quaternion(a[1], a[2], a[3], a[0]).normalize()
export const clamp = (a, l = 0, h = 1) => Math.min(h, Math.max(l, a)),
  lerp = (a, b, f) => a + (b - a) * f
export const mix = (a, b, f) => a.map((x, i) => lerp(x, b[i], f)),
  smooth = (t) => clamp(t) ** 2 * (3 - 2 * clamp(t))
export const phase = (x, a, b) => smooth((x - a) / (b - a))
const up = V([0, 0, 1]),
  yaxis = V([0, 1, 0])
const store = new Map()
export function file(path) {
  if (!store.has(path))
    store.set(
      path,
      fetch('/' + path).then((x) => {
        if (!x.ok) throw Error('Missing file ' + path)
        return x.json()
      }),
    )
  return store.get(path)
}
async function payload(name) {
  const req = await fetch('/assets/' + name)
  if (!req.ok) throw Error(name)
  return req.arrayBuffer()
}
export function sampleAt(t, times) {
  let a = 0,
    b = times.length - 1
  while (a + 1 < b) {
    let m = (a + b) >> 1
    if (times[m] <= t) a = m
    else b = m
  }
  return [a, b, clamp((t - times[a]) / (times[b] - times[a] || 1))]
}
export function interpolate(values, pair) {
  const [a, b, f] = pair
  return typeof values[a] === 'number' ? lerp(values[a], values[b], f) : mix(values[a], values[b], f)
}
const locQuat = (a, b, t) => [
  ...mix(a.slice(0, 3), b.slice(0, 3), t),
  ...new T.Quaternion()
    .fromArray(a, 3)
    .slerp(new T.Quaternion().fromArray(b, 3), t)
    .normalize()
    .toArray(),
]

export function draw3(
  object,
  {
    x = 960,
    y = 514,
    span = 26,
    axis = [1, 0.58, 0.18],
    target = [0, 0, 0],
    fov = 23,
    roll = 0,
    turn = 0,
    opacity = 1,
    clip = null,
    tint = 1,
  } = {},
) {
  const cam = new T.PerspectiveCamera(fov, W / H, 0.08, 12000)
  const center = V(target),
    toward = V(axis).normalize().applyAxisAngle(up, turn)
  cam.position.copy(center).addScaledVector(toward, span / (2 * Math.tan((fov * PI) / 360)))
  cam.up.copy(up)
  cam.lookAt(center)
  cam.rotateZ(roll)
  cam.setViewOffset(W, H, W / 2 - x, H / 2 - y, W, H)
  cam.updateProjectionMatrix()
  cam.updateMatrixWorld()
  key.position.set(-0.76, 1.06, 0.92).applyQuaternion(cam.quaternion)
  rim.position.set(0.55, 0.53, -0.82).applyQuaternion(cam.quaternion)
  fill.position.set(0.85, -0.51, 0.67).applyQuaternion(cam.quaternion)
  world.add(object)
  webgl.toneMappingExposure = 1.15 * tint
  webgl.render(world, cam)
  if (gl.isContextLost()) throw Error('3D context unavailable')
  world.remove(object)
  g.save()
  if (clip) {
    g.beginPath()
    g.rect(...clip)
    g.clip()
  }
  g.globalAlpha = opacity
  g.drawImage(webgl.domElement, 0, 0)
  g.restore()
  return (a) => {
    const v = (a.isVector3 ? a.clone() : V(a)).project(cam)
    return [((1 + v.x) * W) / 2, ((1 - v.y) * H) / 2]
  }
}
function plume() {
  const obj = new T.Group()
  for (const [len, w, opacity, c] of [
    [1, 1, 0.16, 0x388bff],
    [0.69, 0.69, 0.32, 0x40d4ff],
    [0.39, 0.48, 0.83, 0xbbf9ff],
    [0.21, 0.32, 0.98, 0xffffff],
  ]) {
    const geom = new T.CylinderGeometry(0.001, w, len, 22, 1, true)
    geom.translate(0, len * 0.5, 0)
    const mat = new T.MeshBasicMaterial({
      color: c,
      transparent: true,
      depthWrite: false,
      opacity,
      blending: T.AdditiveBlending,
      side: T.DoubleSide,
    })
    obj.add(new T.Mesh(geom, mat))
  }
  return obj
}
function cable(color) {
  const line = new T.Mesh(
    new T.CylinderGeometry(0.047, 0.047, 1, 12),
    new T.MeshBasicMaterial({ color }),
  )
  line.setEnds = (a, b) => {
    const x = V(a),
      y = V(b)
    line.position.copy(x).lerp(y, 0.5)
    line.scale.y = x.distanceTo(y)
    line.visible = line.scale.y > 0.1
    line.quaternion.setFromUnitVectors(yaxis, y.sub(x).normalize())
  }
  return line
}
const actors = new Map()
export async function machine(k) {
  if (actors.has(k)) return actors.get(k)
  const data = await file(k + '.json')
  const gear = data.latest.equipment
  const src = { read: (key, item) => payload((item ? gear : data).member), hasGear: () => !!gear }
  if (data.latest.shieldRig) src.readShield = () => payload(data.latest.shieldRig.member)
  const skin = await bind(k, data, src)
  const base = new T.Group(),
    hull = new T.Group()
  base.add(hull)
  hull.add(skin.group)
  const blocks = makeBlocks({ ...data, ...data.latest })
  hull.add(blocks)
  const rods = { l: cable(0xffbd68), r: cable(0x71def9) }
  hull.add(rods.l, rods.r)
  const fire = []
  let blade = null,
    bladeKey = ''
  function pose(
    mode = 'still',
    which = '',
    time = 0,
    { mechanics = false, fixed = false, bare = false, thrust = true, side = null } = {},
  ) {
    const old = Object.hasOwn(data.series, mode)
    const p = old ? data : { ...data, ...data.latest }
    const dash = mode === 'rush' || mode === 'retimed',
      armed = mode === 'armed',
      guard = mode === 'guard'
    let z = old ? p.series[mode] : mode === 'study' ? p.film[which] : p[mode]?.[which]
    if (armed) z = z[side || 'throw']
    const draw = dash && z.q[0].length === 22
    if (guard || dash || armed) p.joints = draw ? p.drawRig.arm : p.arm
    const pair = z ? sampleAt(time, z.t) : [0, 0, 0],
      [a, b, f] = pair
    const i = f === 1 ? b : a
    if (mode === 'study' && z.ports) p.ports = z.ports
    const q = z?.q ? interpolate(z.q, pair) : p.pose
    if (q.length !== p.joints.length)
      throw Error('Unmatched joints ' + k + mode + q.length + ' vs ' + p.joints.length)
    const frames = transforms(p, q)
    const pods = {}
    for (const s of ['l', 'r']) {
      let rod = rods[s],
        v = z?.lines?.[s]
      rod.visible = !!v
      if (v) rod.setEnds(interpolate(v.start, pair), interpolate(v.end, pair))
      const pa = z?.pods?.[s]
      if (pa) pods[s] = [locQuat(pa[a], pa[b], f)]
    }
    const hands = handFrames(p, frames, 'mounted', pods)
    const pointing =
      z?.ids?.length && (z.gimbal || z.mouths)
        ? new Map(
            z.ids.map((j, l) => [
              p.ports[j].name,
              z.mouths ? z.aim[l] : mix(z.gimbal[a][l], z.gimbal[b][l], f),
            ]),
          )
        : null
    const item =
      dash || armed
        ? p.equipment.items[armed ? which : 'rifle']
        : mode === 'gear'
          ? p.equipment.items[which]
          : null
    const plate = z?.plate ? locQuat(z.plate[a], z.plate[b], f) : null
    hull.quaternion.identity()
    if (z?.base && !fixed) hull.quaternion.copy(Qi(z.base[a]).slerp(Qi(z.base[b]), f))
    hull.position.set(0, 0, 0)
    skin.group.visible = !mechanics
    blocks.visible = mechanics
    if (!mechanics)
      skin.rebind(
        frames,
        mode === 'exit' ? p.cant || 0 : 0,
        hands,
        pointing,
        z?.summary.mounts,
        bare ? null : item,
        plate,
        dash,
        z?.grasped?.[i],
      )
    else positionBlocks(blocks, frames, false, hands)
    if (blade) blade.group.visible = false
    if (dash) {
      if (!blade || bladeKey !== String(draw)) {
        if (blade) hull.remove(blade.group)
        blade = dashRig(draw ? p.drawRig.rack : p.leftHilt, draw ? p.drawRig : null)
        hull.add(blade.group)
        bladeKey = String(draw)
      }
      blade.group.visible = true
      blade.update(frames, true, false, z.lit[i], [], z.grasped?.[i])
    }
    let n = 0
    const ports = []
    for (const [j, v] of (mode === 'exit' && p.aimed ? p.aimed : p.ports).entries()) {
      const unit = p.marks.find((m) => m.name === v.name)
      const link = z?.summary.mounts?.[v.name] || v.link
      const frame = (unit?.independent && hands[v.name.at(-1)]?.matrix) || frames.get(link)
      if (!frame) continue
      const raw = z?.u?.[i]?.[j] || 0,
        idx = pointing ? z.ids.indexOf(j) : -1
      const position =
        idx >= 0 && z.mouths
          ? z.mouths[idx]
          : idx >= 0 && z.lip
            ? mix(z.lip[a][idx], z.lip[b][idx], f)
            : v.pos
      const vec = V(pointing?.get(v.name) || v.axis).transformDirection(frame)
      const mouth = V(position).applyMatrix4(frame)
      ports.push({
        v,
        unit,
        mouth: mouth.clone().applyQuaternion(hull.quaternion),
        vec: vec.clone().applyQuaternion(hull.quaternion),
        raw,
      })
      if (!thrust || raw <= 0.001) continue
      if (!fire[n]) {
        fire[n] = plume()
        hull.add(fire[n])
      }
      const obj = fire[n++]
      obj.visible = true
      obj.position.copy(mouth).addScaledVector(vec, unit?.exit_extension_m || 0)
      obj.quaternion.setFromUnitVectors(yaxis, vec.negate())
      const size =
        (v.group === 'main' ? 1 : v.group === 'rcs' ? 0.38 : 0.62) *
        (0.25 + 0.75 * Math.sqrt(clamp((raw * 1000) / v.limit)))
      obj.scale.set(0.56 * size, 8.6 * size, 0.56 * size)
    }
    fire.slice(n).forEach((x) => (x.visible = false))
    return { object: base, hull, z, p, i, pair, plate, frames, ports, hands, fire }
  }
  const entry = { data, object: base, hull, skin, pose }
  actors.set(k, entry)
  return entry
}

// Measured rigid transforms come straight from MuJoCo. Rounded edges and
// the +X nose on the rotor are cosmetic. No state is inferred from pixels.
function geometry(part) {
  const [x, y, z] = part.size
  if (part.kind === 6) return new RoundedBoxGeometry(x * 2, y * 2, z * 2, 2, Math.min(x, y, z) * 0.14)
  if (part.kind === 2) return new T.SphereGeometry(x, 24, 16)
  const geo =
    part.kind === 3 ? new T.CapsuleGeometry(x, 2 * y, 8, 24) : new T.CylinderGeometry(x, x, 2 * y, 40)
  return geo.rotateX(PI * 0.5)
}
const mechModels = new Map()
export async function rigid(k) {
  if (mechModels.has(k)) return mechModels.get(k)
  const z = await file('mech-' + k + '.json'),
    object = new T.Group()
  const members = z.body[0].map(() => new T.Group())
  object.add(...members)
  const colors = {
    grey: 0x496079,
    orange: 0xff8a39,
    black: 0x182f40,
    white: 0xc5d9e7,
    visor: 0x37e4f1,
    trunk: 0x6b829a,
    rotor: 0x15354f,
    hull: 0xbad1d5,
  }
  for (let part of z.geometry) {
    const geo = geometry(part)
    let color = colors[part.paint] ?? (part.paint.endsWith('_l') ? 0x40cdb9 : 0x7c9dc7)
    if (k === 'wheel' && part.kind === 6) color = part.paint === 'rotor' ? 0xff9b38 : 0x47f2df
    const material = new T.MeshStandardMaterial({ color, roughness: 0.46, metalness: 0.17 })
    if (part.paint === 'visor') material.emissive.setHex(0x168eae)
    const mesh = new T.Mesh(geo, material)
    mesh.position.set(...part.pos)
    mesh.quaternion.copy(Qi(part.quat))
    members[part.body].add(mesh)
  }
  if (k === 'wheel') {
    const hoop = new T.Mesh(
      new T.TorusGeometry(1.61, 0.024, 8, 80),
      new T.MeshBasicMaterial({ color: 0x72ddd8 }),
    )
    hoop.position.z = 0.21
    members[1].add(hoop)
  }
  const plumes = (z.f?.[0] || []).map(() => plume())
  if (plumes.length) object.add(...plumes)
  const floor = new T.GridHelper(220, 110, 0x5dcfd8, 0x335777)
  floor.rotation.x = PI / 2
  floor.material.transparent = true
  floor.material.opacity = 0.48
  if (k === 'surface') object.add(floor)
  function pose(time, jet = true) {
    const pair = sampleAt(time, z.t),
      [a, b, f] = pair
    for (const [i, m] of members.entries()) {
      const u = z.body[a][i],
        v = z.body[b][i]
      m.position.fromArray(u).lerp(V(v.slice(0, 3)), f)
      m.quaternion.copy(
        new T.Quaternion(u[4], u[5], u[6], u[3])
          .normalize()
          .slerp(new T.Quaternion(v[4], v[5], v[6], v[3]).normalize(), f),
      )
    }
    for (let i = 0; i < plumes.length; i++) {
      const o = plumes[i],
        v = V(z.f[a][i]),
        force = v.length()
      o.visible = jet && force > 1 && time < z.end
      if (!o.visible) continue
      o.scale.set(0.24, (3.9 * force) / 1000, 0.24)
      o.position.copy(V(mix(z.nozzles[a][i], z.nozzles[b][i], f)))
      o.quaternion.setFromUnitVectors(yaxis, v.normalize().negate())
    }
    return { object, members, pair, z }
  }
  const result = { object, members, z, pose }
  mechModels.set(k, result)
  return result
}

export function mapSphere(data, craft, mode = 'swing') {
  const vals = data.craft[craft].maps[mode],
    ramp = ['#203563', '#276496', '#1a928f', '#54d9b3', '#fbe78c', '#ff7945'].map((c) => new T.Color(c))
  const domain = [0, 0.18, 0.36, 0.65, 2, 8]
  const col = (val) => {
    let i = 1
    while (i < domain.length - 1 && domain[i] < val) i++
    return ramp[i - 1].clone().lerp(ramp[i], clamp((val - domain[i - 1]) / (domain[i] - domain[i - 1])))
  }
  const geo = new T.BufferGeometry().setFromPoints(data.direction.map(V))
  geo.setIndex(data.faces.flat())
  geo.setAttribute(
    'color',
    new T.Float32BufferAttribute(
      vals.flatMap((v) => col(v).toArray()),
      3,
    ),
  )
  const body = new T.Mesh(
    geo,
    new T.MeshBasicMaterial({ side: T.DoubleSide, vertexColors: true, toneMapped: false }),
  )
  const ball = new T.Group()
  ball.add(body)
  const mat = new T.LineBasicMaterial({
    color: 0xace5fd,
    transparent: true,
    opacity: 0.42,
    toneMapped: false,
  })
  function arc(fn) {
    const geo = new T.BufferGeometry().setFromPoints(
      Array.from({ length: 129 }, (_, j) => V(fn((2 * PI * j) / 128)).multiplyScalar(1.004)),
    )
    ball.add(new T.Line(geo, mat))
  }
  for (let i = 0; i < 6; i++)
    arc((a) => [Math.cos((i * PI) / 6) * Math.cos(a), Math.sin((i * PI) / 6) * Math.cos(a), Math.sin(a)])
  for (let i = -2; i <= 2; i++) {
    const r = Math.cos((i * PI) / 6)
    arc((a) => [r * Math.cos(a), r * Math.sin(a), Math.sin((i * PI) / 6)])
  }
  const indices = [vals.indexOf(Math.max(...vals)), vals.indexOf(Math.min(...vals))]
  for (const [j, id] of indices.entries()) {
    const dot = new T.Mesh(
      new T.SphereGeometry(0.031, 12, 8),
      new T.MeshBasicMaterial({ color: j ? 0xc8e7ff : 0xffffff, toneMapped: false }),
    )
    dot.position.copy(V(data.direction[id]).multiplyScalar(1.009))
    ball.add(dot)
  }
  return { ball, indices }
}

// Isolated, unshaded background for compositing the report cover.
// webgl contains just the lit geometry of the latest camera, before any text.
export const transparentView = () => webgl.domElement.toDataURL('image/webp', 0.97)
