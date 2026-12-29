// Every joint and floating base transform comes from the forward simulation.
// The terrain, distance markers, sunlight, dust and camera live in world space.
import * as T from 'three'
import { bind, handFrames, transforms } from '../../viewer/twin/ms/model.js'
const W = 1920,
  H = 1080
const renderer = new T.WebGLRenderer({
  antialias: true,
  preserveDrawingBuffer: true,
  powerPreference: 'high-performance',
})
renderer.setSize(W, H)
renderer.shadowMap.enabled = true
renderer.shadowMap.type = T.PCFShadowMap
renderer.toneMapping = T.ACESFilmicToneMapping
renderer.toneMappingExposure = 1.19
const gl = renderer.getContext(),
  debug = gl.getExtension('WEBGL_debug_renderer_info')
const canvas = document.createElement('canvas')
canvas.width = W
canvas.height = H
document.body.append(canvas)
const ctx = canvas.getContext('2d', { alpha: false, willReadFrequently: true })
const scene = new T.Scene(),
  cam = new T.PerspectiveCamera(43, W / H, 0.15, 1800)
cam.up.set(0, 0, 1)
scene.background = new T.Color(0xb6dbe9)
scene.fog = new T.FogExp2(0xc0d7e2, 0.004)
const v = (x, y, z) => new T.Vector3(x, y, z)
const mix = (a, b, t) => a + (b - a) * t
const clamp = (t) => Math.max(0, Math.min(t, 1))
function smooth(a, b, x) {
  const t = clamp((x - a) / (b - a))
  return t * t * (3 - 2 * t)
}
let seed = 344
function rand() {
  seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0
  return seed / 4294967296
}
const main = new T.DirectionalLight(0xffebcc, 3.65)
main.castShadow = true
main.shadow.mapSize.set(2048, 2048)
Object.assign(main.shadow.camera, { left: -39, right: 39, top: 36, bottom: -36, near: 3, far: 155 })
main.shadow.normalBias = 0.036
main.shadow.bias = -0.00014
main.shadow.radius = 2.25
const hemi = new T.HemisphereLight(0xd8f0ff, 0xd1b390, 1.6)
hemi.position.set(0, 0, 1)
const rim = new T.DirectionalLight(0xb5e5ff, 1.62)
rim.position.set(-0.61, 0.96, 0.48)
scene.add(hemi, main, main.target, rim)
const steel = 0x455564,
  asphalt = 0x55616a,
  concrete = 0x91a0a8,
  cream = 0xe2e8df,
  amber = 0xfc721a,
  ink = 0x1c2a36
const meshes = new Map(),
  cube = new T.BoxGeometry()
function instance(x, y, z, l, w, h, c, q) {
  if (!meshes.has(c)) meshes.set(c, [])
  meshes.get(c).push(new T.Matrix4().compose(v(x, y, z), q || new T.Quaternion(), v(l, w, h)))
}
function spar(a, b, thick, c) {
  const d = b.clone().sub(a)
  const q = new T.Quaternion().setFromUnitVectors(v(0, 0, 1), d.clone().normalize())
  instance(...a.clone().lerp(b, 0.5).toArray(), thick, thick, d.length(), c, q)
}
function batch() {
  for (const [c, list] of meshes) {
    const obj = new T.InstancedMesh(
      cube,
      new T.MeshStandardMaterial({ color: c, roughness: 0.87 }),
      list.length,
    )
    list.forEach((m, i) => obj.setMatrixAt(i, m))
    obj.castShadow = true
    obj.receiveShadow = true
    scene.add(obj)
  }
}
function panel(label, x, y, z, angle, s, bg = '#223447', fg = '#ffffff') {
  const t = document.createElement('canvas')
  t.width = 512
  t.height = 192
  const g = t.getContext('2d', { willReadFrequently: true })
  g.fillStyle = bg
  g.fillRect(0, 0, 512, 192)
  g.fillStyle = fg
  g.textAlign = 'center'
  g.textBaseline = 'middle'
  g.font = 'bold 154px "DejaVu Sans"'
  g.fillText(label, 256, 104, 463)
  const map = new T.CanvasTexture(t)
  map.colorSpace = T.SRGBColorSpace
  map.anisotropy = 8
  const mesh = new T.Mesh(
    new T.PlaneGeometry((s * 8) / 3, s),
    new T.MeshBasicMaterial({ map, toneMapped: false }),
  )
  mesh.position.set(x, y, z)
  mesh.rotation.set(Math.PI / 2, 0, angle, 'ZXY')
  scene.add(mesh)
}
function horizon() {
  const dome = new T.Mesh(
    new T.SphereGeometry(1100, 48, 32),
    new T.ShaderMaterial({
      side: T.BackSide,
      depthWrite: false,
      vertexShader: `
   varying vec3 ray;
   void main(){ray=position; gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}
   `,
      fragmentShader: `
   varying vec3 ray;
   float hash(vec2 p){return fract(sin(dot(p,vec2(127.1,311.7)))*4375.5453);}
   float n(vec2 p){
     vec2 i=floor(p),f=fract(p); f=f*f*(3.-2.*f);
     return mix(mix(hash(i),hash(i+vec2(1.,0.)),f.x),mix(hash(i+vec2(0.,1.)),hash(i+1.),f.x),f.y);
   }
   void main(){
    vec3 r=normalize(ray);
    float h=max(r.z,.005);
    vec3 c=mix(vec3(.72,.83,.88),vec3(.054,.29,.53),1.-exp(-h*4.5));
    vec2 u=vec2(1.2,2.)*r.xy/h;
    float z=n(u)*.54+n(u*2.1)*.24+n(u*5.1)*.14+n(u*11.3)*.08;
    float cloud=smoothstep(.53,.78,z)*smoothstep(.04,.21,h)*.71;
    gl_FragColor=vec4(mix(c,vec3(.96,.98,1.),cloud),1.);
   }`,
    }),
  )
  scene.add(dome)
  for (let ring = 0; ring < 3; ring++) {
    const g = new T.PlaneGeometry(1, 1, 550, 12),
      a = g.attributes.position
    for (let i = 0; i < a.count; i++) {
      const s = (a.getX(i) + 0.5) * Math.PI * 2
      const b = a.getY(i) + 0.5
      const d = 136 + ring * 100 + b * 90 + rand() * 10
      const h =
        14 +
        ring * 13 +
        8 * Math.sin(5 * s + ring * 4) +
        7 * Math.sin(13 * s) +
        4 * Math.sin(39 * s + ring) +
        3 * rand()
      a.setXYZ(i, 80 + Math.cos(s) * d, Math.sin(s) * d, b * (h + rand() * 7) - 6)
    }
    g.computeVertexNormals()
    scene.add(
      new T.Mesh(
        g,
        new T.MeshStandardMaterial({
          color: [0x6c7b76, 0x64788a, 0x66788c][ring],
          flatShading: true,
          side: T.DoubleSide,
        }),
      ),
    )
  }
  return dome
}
const sky = horizon()
function track() {
  const tex = document.createElement('canvas')
  tex.width = tex.height = 1024
  const g = tex.getContext('2d', { willReadFrequently: true })
  const id = g.createImageData(1024, 1024)
  for (let i = 0; i < id.data.length; i += 4) {
    const b = 121 + rand() * 24
    id.data.set([b - 11, b, b + 6, 255], i)
  }
  g.putImageData(id, 0, 0)
  for (let i = 0; i < 350; i++) {
    const y = rand() * 1024
    g.fillStyle = 'rgba(25,35,42,.042)'
    g.fillRect(rand() * 900, y, rand() * 480, rand() * 9)
  }
  g.strokeStyle = '#424e54'
  g.lineWidth = 3
  g.strokeRect(0, 0, 1024, 1024)
  for (const x of [21, 1003])
    for (const y of [21, 1003]) {
      g.beginPath()
      g.arc(x, y, 6, 0, 2 * Math.PI)
      g.fillStyle = '#4d585f'
      g.fill()
    }
  const map = new T.CanvasTexture(tex)
  map.colorSpace = T.SRGBColorSpace
  map.wrapS = map.wrapT = T.RepeatWrapping
  map.repeat.set(60, 4)
  map.anisotropy = 16
  const road = new T.Mesh(
    new T.PlaneGeometry(480, 32),
    new T.MeshStandardMaterial({ map, roughness: 0.83 }),
  )
  road.position.set(80, 0, 0)
  road.receiveShadow = true
  scene.add(road)
  instance(80, 0, -0.56, 960, 730, 1, 0xa69e87)
  for (const s of [-1, 1]) {
    instance(80, s * 9, 0.004, 460, 0.15, 0.006, cream)
    instance(80, s * 9.46, 0.004, 460, 0.31, 0.005, amber)
    instance(80, s * 13, 0.001, 460, 3, 0.02, asphalt)
    for (let x = -90; x <= 260; x += 2) {
      const major = x % 10 === 0
      instance(
        x,
        s * (8.9 - (major ? 0.7 : 0.29)),
        0.01,
        major ? 0.22 : 0.11,
        major ? 1.4 : 0.58,
        0.009,
        cream,
      )
      if (major) {
        instance(x, s * 12, 0.022, 5, 0.1, 0.012, cream)
        instance(x, 0, 0.006, 3, 0.13, 0.008, 0xe4dfcc)
      }
    }
  }
  for (let d = -100; d <= 280; d += 20) {
    const x = d + data.com[0][0]
    instance(x, 16.1, 2.55, 0.23, 0.3, 5.1, ink)
    instance(x, 16, 5.8, 5.7, 0.26, 2.34, ink)
    instance(x, 16, 7.02, 5.65, 0.26, 0.2, amber)
    panel((d < 0 ? '−' : '') + String(Math.abs(d)).padStart(3, '0'), x, 15.84, 5.8, 0, 2.08)
    instance(x, -11.2, 0.45, 0.32, 0.32, 0.9, amber)
    instance(x, -11.2, 0.64, 0.33, 0.33, 0.17, cream)
  }
  for (let x = -110; x < 290; x += 7) {
    instance(x, 16.65, 0.57, 6.92, 0.65, 1.14, concrete)
    instance(x, 16.28, 0.86, 5.92, 0.1, 0.14, cream)
    instance(x - 3, 16.28, 0.86, 0.47, 0.1, 0.14, amber)
  }
  for (let j = 0; j < 130; j++) {
    const x = -110 + rand() * 410,
      y = 22 + rand() * 42,
      h = 2.5 + rand() * 0.25
    const c = [steel, 0x8b3b25, 0xa8acab, 0x496778][j % 4]
    instance(x, y, h / 2, 6, 2.5, h, c)
    for (let a = -2.8; a <= 2.8; a += 0.43) instance(x + a, y - 1.26, h / 2, 0.07, 0.12, h * 0.92, c)
  }
  for (let x = -100; x < 320; x += 60) {
    const y = 31
    instance(x, y, 11.5, 0.42, 0.42, 23, steel)
    for (let u = -2; u <= 2; u++) {
      instance(x + u, y, 22.75, 0.96, 0.47, 1.8, ink)
      instance(x + u, y - 0.26, 22.75, 0.8, 0.07, 1.62, cream)
    }
    instance(x, y, 21.63, 5.72, 0.9, 0.24, steel)
    if (x % 120 === 20) continue
    for (const s of [-1, 1]) {
      instance(x + s * 22, 67, 10, 2.3, 3, 20, amber)
      for (let j = 0; j < 6; j++)
        spar(v(x + s * 22, 65, j * 3), v(x + s * 22, 70, (j + 1) * 3), 0.47, amber)
    }
    instance(x, 67, 21, 52, 4, 2, amber)
    instance(x, 67, 22.45, 53, 4, 0.45, ink)
    instance(x + 8, 67, 18, 5, 3, 4, steel)
    instance(x + 8, 65.44, 18, 4.4, 0.13, 1.4, ink)
    for (const dx of [7, 9]) instance(x + dx, 67, 12, 0.089, 0.089, 9, ink)
    instance(x + 8, 67, 7.5, 3, 1, 0.57, amber)
  }
  for (let x = -130; x < 355; x += 62) {
    const h = 13 + rand() * 14
    instance(x, 101, h / 2, 58, 34, h, 0x88979e)
    instance(x, 101, h, 59, 35, 1, steel)
    instance(x, 83, h * 0.5, 36, 3, h * 0.88, ink)
    for (let j = -22; j <= 22; j += 4) instance(x + j, 81, h - 0.84, 0.42, 0.4, 1.56, cream)
    for (let j = -17; j < 18; j += 3.5) instance(x + j, 81.45, h * 0.38, 3.42, 0.2, h * 0.72, steel)
  }
}

function obstacle([x, d, h]) {
  instance(x, 0, h / 2, d, 15, h, steel)
  instance(x, 0, h - 0.16, d + 0.02, 15, 0.32, amber)
  instance(x, 0, 0.25, d + 0.02, 15, 0.5, ink)
  for (let y = -7.3; y <= 7.3; y += 1.35) {
    for (const a of [-1, 1]) {
      const s = x + a * (d / 2 + 0.015)
      spar(v(s, y - 0.48, 0.51), v(s, y + 0.48, h - 0.32), 0.15, concrete)
    }
  }
  for (const s of [-1, 1]) {
    instance(x, 7.4 * s, h / 2, d + 0.03, 0.3, h, amber)
    for (let a = 0.3; a < h; a += 0.55) instance(x, 7.4 * s, a, d + 0.06, 0.33, 0.23, ink)
  }
  panel('3 M', x, -7.6, 1.52, 0, 0.46)
}
// Ground-anchored cues only. Each puff starts on a measured loading edge.
// No per-frame randomness, so scrubbing or changing cameras gives the same trail.
const dust = []
function footfalls() {
  const c = document.createElement('canvas')
  c.width = c.height = 96
  const g = c.getContext('2d'),
    fade = g.createRadialGradient(48, 48, 0, 48, 48, 48)
  fade.addColorStop(0, '#fff')
  fade.addColorStop(0.55, 'rgba(255,255,255,.52)')
  fade.addColorStop(1, 'rgba(255,255,255,0)')
  g.fillStyle = fade
  g.fillRect(0, 0, 96, 96)
  const map = new T.CanvasTexture(c)
  for (const side of [0, 1]) {
    let last = -1
    data.t.forEach((t, i) => {
      if (data.loads[i][side] < 0.25 || t - last < 0.6) return
      last = t
      const [x, y] = data.soles[i][side]
      const strength = clamp(Math.max(...data.loads.slice(i, i + 28).map((f) => f[side])) / 5)
      for (let j = 0; j < 12; j++) {
        const angle = ((j + rand()) * Math.PI) / 6
        const sprite = new T.Sprite(
          new T.SpriteMaterial({ map, color: 0xe2d7c5, transparent: true, depthWrite: false }),
        )
        scene.add(sprite)
        const speed = 2 + rand() * 3,
          height = 0.35 + rand(),
          size = 1 + rand()
        dust.push((now) => {
          const u = (now - t) / 0.76
          sprite.visible = u >= 0 && u < 1
          if (!sprite.visible) return
          const r = 1 + speed * u
          sprite.position.set(
            x + Math.cos(angle) * (r + 1) - u,
            y + Math.sin(angle) * r,
            0.12 + height * u,
          )
          const diameter = size * (0.9 + 2 * u)
          sprite.scale.set(diameter, diameter * 0.63, 1)
          sprite.material.opacity = (0.22 + 0.32 * strength) * (1 - u) ** 2 * smooth(0, 0.08, u)
        })
      }
    })
  }
}
// Both anchor points are the MuJoCo spatial tendon endpoints.
function makeBrace(group, b) {
  const mesh = (geometry, color) => {
    const m = new T.Mesh(
      geometry,
      new T.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.28 }),
    )
    m.castShadow = true
    group.add(m)
    return m
  }
  const barrel = mesh(new T.CylinderGeometry(0.27, 0.27, 1, 18), 0x323d49)
  const rod = mesh(new T.CylinderGeometry(0.16, 0.16, 1, 18), 0xb4bfc7)
  const cap = mesh(new T.SphereGeometry(0.41, 20, 16), 0x29353b)
  return (tr) => {
    const p = v(...b.pad).applyMatrix4(tr.get('upper_r'))
    const q = v(...b.band).applyMatrix4(tr.get('fore_r'))
    const delta = q.clone().sub(p)
    const length = delta.length()
    barrel.position.copy(p).lerp(q, 0.28)
    rod.position.copy(p).lerp(q, 0.74)
    barrel.scale.y = length * 0.56
    rod.scale.y = length * 0.53
    barrel.quaternion.setFromUnitVectors(v(0, 1, 0), delta.normalize())
    rod.quaternion.copy(barrel.quaternion)
    cap.position.copy(p)
  }
}
let data, model, skin, root, key, fixed, item, brace
async function start(name, locked) {
  key = name.split('-')[0]
  fixed = locked
  const load = async (path) => (await fetch(path)).json()
  const path = name === key ? key : 'armed/' + name
  ;[data, model] = await Promise.all([load('state/' + path + '.json'), load('survey/' + key + '.json')])
  const binary = async (meta) => (await fetch('assets/' + meta.member)).arrayBuffer()
  const { equipment, shieldRig } = model.latest
  item = data.mount ? { ...equipment.items[data.mount.item], ...data.mount } : null
  skin = await bind(key, model, {
    read: (k, gear) => binary(gear ? equipment : model),
    hasGear: () => !!item,
    readShield: item?.plate ? () => binary(shieldRig) : null,
  })
  root = new T.Group()
  root.add(skin.group)
  if (item?.brace) brace = makeBrace(root, item.brace)
  root.traverse((o) => {
    if (o.isMesh) {
      o.castShadow = true
      o.receiveShadow = true
    }
  })
  scene.add(root)
  track()
  obstacle(data.wall)
  footfalls()
  batch()
  await document.fonts.ready
  return [data.t.at(-1), debug ? gl.getParameter(debug.UNMASKED_RENDERER_WEBGL) : 'WebGL']
}
function shot(t) {
  let i = Math.min(Math.floor(t * 120), data.q.length - 2)
  while (i > 0 && t < data.t[i]) i--
  while (i < data.t.length - 2 && t > data.t[i + 1]) i++
  const w = clamp((t - data.t[i]) / (data.t[i + 1] - data.t[i]))
  const value = (table) => table[i].map((a, j) => mix(a, table[i + 1][j], w))
  const a = data.q[i],
    b = data.q[i + 1],
    q = value(data.q)
  const quat = (r) => new T.Quaternion(r[4], r[5], r[6], r[3]).normalize()
  root.position.fromArray(q)
  root.quaternion.copy(quat(a)).slerp(quat(b), w)
  const tr = transforms(model, q.slice(7))
  if (brace) brace(tr)
  const fore = tr.get('fore_l')
  const plate = item?.plate
    ? [
        ...v(...item.plate)
          .applyMatrix4(fore)
          .toArray(),
        ...new T.Quaternion().setFromRotationMatrix(fore).toArray(),
      ]
    : null
  skin.rebind(tr, 0, handFrames(model, tr, 'mounted'), null, null, item, plate)
  const p = value(data.com),
    speed = value(data.v),
    loads = value(data.loads)
  const progress = p[0] - data.com[0][0]
  // The camera tracks along a dolly parallel to the course. It has its own
  // smooth trajectory, so the runner visibly rises, compresses and lands.
  const centre = 10 * t + (3 * (Math.max(0, t - 8.11) ** 2 - Math.max(0, t - 9.3) ** 2)) / 1.19 - 1.83
  const flight = smooth(2.2, 3.8, t) - smooth(5.25, 6.8, t),
    sprint = smooth(7.25, 10.5, t)
  const angle = item
    ? mix(0.84, 0.08, smooth(0, 3.55, t)) - 0.19 * smooth(4.8, 6.7, t) + 2.0 * smooth(6.85, 13.48, t)
    : key === 'rx78'
      ? mix(0.74, 0.08, smooth(0.3, 3.4, t)) - 0.23 * smooth(4.8, 7, t) + 0.88 * smooth(7.2, 12.7, t)
      : mix(-0.54, 0.14, smooth(0, 3.9, t)) + 0.79 * smooth(7, 13, t)
  const target = v(centre + 2.1, 0, 7.6 + 1.94 * flight - 0.3 * sprint)
  const radius = (item ? 35 + 4 * sprint : 33) + 5 * flight - 2 * sprint
  if (item) target.add(v(1.7, 0, 1.0 + 1.25 * sprint))
  cam.position.set(
    target.x + Math.sin(angle) * radius,
    target.y - Math.cos(angle) * radius,
    5.4 + 3.8 * flight - 1.55 * sprint + (item ? 11.2 * sprint : 0),
  )
  if (fixed) {
    cam.position.set(44, -49, 6)
    target.set(44, 0, 9)
  }
  cam.lookAt(target)
  sky.position.copy(cam.position)
  main.position.set(p[0] + 36, -41, 55)
  main.target.position.set(p[0], 0, 4)
  for (const update of dust) update(t)
  renderer.render(scene, cam)
  if (gl.isContextLost()) throw Error('WebGL context lost')
  ctx.drawImage(renderer.domElement, 0, 0)
  let error
  if (item) {
    const axis = new T.Vector3(...item.axis.map((row) => row[0]))
      .transformDirection(tr.get('fore_r'))
      .applyQuaternion(root.quaternion)
    error = (Math.atan2(Math.hypot(axis.y, axis.z), axis.x) * 180) / Math.PI
  }
  labels(t, progress, speed[0], loads, error)
}
function labels(t, d, speed, f, error) {
  ctx.save()
  const white = '#f8fbff',
    mint = '#88f5de',
    gold = '#ffbc68',
    night = 'rgba(8,24,38,.85)'
  const box = (x, y, w, h, c) => {
    ctx.fillStyle = c
    ctx.fillRect(x, y, w, h)
  }
  function text(
    word,
    x,
    y,
    size,
    color = white,
    weight = 600,
    align = 'left',
    family = '"Noto Sans CJK SC", sans-serif',
  ) {
    ctx.textAlign = align
    ctx.font = weight + ' ' + size + 'px ' + family
    ctx.fillStyle = color
    ctx.fillText(word, x, y)
  }
  const number = (word, x, y, size, color = white) =>
    text(word, x, y, size, color, 700, 'right', '"DejaVu Sans Mono", monospace')
  const title =
    t < 3.15
      ? '连续跑步'
      : t < 3.68
        ? '单脚起跳'
        : t < 5.48
          ? '腾空越障'
          : t < 6.15
            ? '落地缓冲'
            : t < 7.88
              ? '接步'
              : t < 9.45
                ? '前倾加速'
                : '冲刺'
  box(55, 51, 476, 76, night)
  box(55, 51, 7, 76, mint)
  text(key === 'rx78' ? 'RX-78-2' : 'MS-06S', 86, 102, 35, white, 720)
  text(title, 338, 101, 32, mint, 620)
  box(W - 361, 51, 306, 76, night)
  text('地球重力', W - 336, 100, 29)
  text('1× 实时', W - 198, 100, 28, mint)
  box(55, H - 142, 870, 90, night)
  number(speed.toFixed(1), 194, H - 80, 46)
  text('m/s', 210, H - 81, 26, mint)
  number(d.toFixed(1), 443, H - 80, 44)
  text('m', 459, H - 81, 26, mint)
  number(t.toFixed(2), 662, H - 80, 42)
  text('s', 675, H - 81, 26, mint)
  for (const x of [293, 512, 726]) box(x, H - 123, 2, 50, '#657483')
  for (let k = 0; k < 2; k++) {
    const x = 762 + 80 * k
    const color = f[k] > 0.03 ? gold : '#afbac1'
    text(k ? '右' : '左', x, H - 84, 27, color)
    box(x + 37, H - 121, 9, 48, '#566874')
    const h = 48 * clamp(f[k] / 4)
    box(x + 37, H - 73 - h, 9, h, color)
  }
  if (item) {
    const equip =
      (item.item === 'launcher' ? '肩扛火箭筒' : key === 'rx78' ? '光束步枪' : '机枪') +
      (item.plate ? ' ＋ 盾牌' : '')
    box(55, 129, 476, 63, night)
    text(equip, 85, 173, 30, white, 600)
    box(W - 437, H - 142, 382, 90, night)
    text('指向偏差', W - 409, H - 84, 30, mint)
    number(error.toFixed(2) + '°', W - 80, H - 80, 41, white)
  }
  ctx.restore()
}
window.start = start
window.capture = (t) => {
  shot(t)
  return canvas.toDataURL('image/jpeg', 0.967)
}
