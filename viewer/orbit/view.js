import * as T from 'three'
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js'
import { bind, handFrames, transforms } from '../twin/ms/model.js'
import { clamp } from './mechanics.js'
import { skybox } from './sky.js'
import { range } from './range.js'
import { gates } from './sortie.js'

const V = (...v) => new T.Vector3(...v)
const basis = new T.Quaternion().setFromRotationMatrix(
  new T.Matrix4().makeBasis(V(0, -1, 0), V(0, 0, 1), V(-1, 0, 0)),
)
const offsets = { rx78: 43, zaku: 43, ball: 34, zeong: 49, oggo: 34 }
const hull = new T.Group()
const cache = new Map()
async function craft(src) {
  if (!cache.has(src.name)) {
    const bytes = async () => {
      const b = atob(document.querySelector('#mesh-' + src.name).textContent.trim())
      const v = new Uint8Array(b.length)
      for (let i = 0; i < b.length; i++) v[i] = b.charCodeAt(i)
      return v.buffer
    }
    cache.set(
      src.name,
      bind(src.name, src.visual, { read: bytes, hasGear: () => false }).then((skin) => {
        skin.group.traverse((mesh) => {
          if (!mesh.isMesh) return
          mesh.castShadow = true
          mesh.receiveShadow = true
          if (mesh.material.map) mesh.material.map.anisotropy = 4
          if (mesh.material.roughness !== undefined)
            mesh.material.roughness = Math.max(0.46, mesh.material.roughness)
        })
        return skin
      }),
    )
  }
  return cache.get(src.name)
}
function lens(camera, v, world = false) {
  const p = v.clone()
  if (world) p.sub(camera.position)
  p.applyQuaternion(camera.quaternion.clone().invert())
  const d = Math.max(1e-6, -p.z) * Math.tan((camera.fov * Math.PI) / 360)
  if (p.z >= 0 && p.x * p.x + p.y * p.y < 1e-10) p.x = 0.1
  return { x: p.x / (d * camera.aspect), y: -p.y / d, behind: p.z >= 0 }
}
function nozzles(src) {
  const group = new T.Group()
  const layers = [
    [0.35, 1.36, 0x398aff, 0.26],
    [0.235, 1.13, 0x6edaff, 0.56],
    [0.12, 0.86, 0xd6fbff, 0.87],
  ]
  const cone = new T.ConeGeometry(1, 1, 14, 1, true)
  cone.translate(0, 0.5, 0)
  const y = V(0, 1, 0)
  const textures = layers.map(
    ([_, __, color, opacity]) =>
      new T.MeshBasicMaterial({
        color,
        opacity,
        transparent: true,
        depthWrite: false,
        toneMapped: false,
        blending: T.AdditiveBlending,
      }),
  )
  const valves = src.ports.map((port) => {
    const nozzle = new T.Group()
    for (const [i, [r, h]] of layers.entries()) {
      const element = new T.Mesh(cone, textures[i])
      element.scale.set(r, h, r)
      nozzle.add(element)
    }
    group.add(nozzle)
    return nozzle
  })
  return {
    group,
    dispose() {
      cone.dispose()
      textures.forEach((t) => t.dispose())
    },
    draw(p) {
      for (const [i, n] of valves.entries()) {
        const a = p.manifold.ports[i]
        n.visible = a.force > 20
        if (!n.visible) continue
        const factor = Math.sqrt(a.force / a.cap)
        const reach = 0.65 + factor * 4.1 + 0.08 * Math.sin(p.time * 38 + i)
        n.position.copy(a.at)
        n.quaternion.setFromUnitVectors(y, a.f.clone().negate())
        n.scale.set(0.27 + factor, reach, 0.27 + factor)
      }
    },
  }
}

function lamp(scene, intensity, color, xyz) {
  const light = new T.DirectionalLight(color, intensity)
  light.position.set(...xyz)
  scene.add(light, light.target)
  return light
}

export class View {
  constructor(canvas) {
    const scene = (this.scene = new T.Scene())
    this.camera = new T.PerspectiveCamera(53, 1, 0.45, 52000)
    const gl = (this.gl = new T.WebGLRenderer({
      canvas,
      antialias: true,
      alpha: false,
      powerPreference: 'high-performance',
    }))
    gl.toneMapping = T.ACESFilmicToneMapping
    gl.toneMappingExposure = 1.05
    gl.shadowMap.enabled = true
    gl.shadowMap.type = T.PCFShadowMap
    const env = new RoomEnvironment()
    const pm = new T.PMREMGenerator(gl)
    scene.environment = pm.fromScene(env, 0.1, 0.1, 100, { size: 128 }).texture
    scene.environmentIntensity = 0.83
    env.dispose()
    pm.dispose()
    this.sky = skybox(scene)
    this.mark = range(scene)
    const key = (this.sun = lamp(scene, 3.15, 0xffe8ce, [-42, 42, 54]))
    key.castShadow = true
    key.shadow.mapSize.set(1024, 1024)
    Object.assign(key.shadow.camera, { near: 20, far: 130, top: 19, bottom: -19, left: -19, right: 19 })
    key.shadow.normalBias = 0.042
    key.shadow.bias = -0.00022
    key.shadow.camera.updateProjectionMatrix()
    lamp(scene, 3.2, 0x9edfff, [24, -24, 6])
    lamp(scene, 0.9, 0x72aaf1, [-8, -12, -14])
    const hemi = new T.HemisphereLight(0xcde6fc, 0x5897c6, 0.78)
    hemi.position.set(0, 0, 1)
    scene.add(hemi, hull)
    this.zoom = 1
    this.sharp = true
    this.resize()
  }
  resize() {
    const w = innerWidth,
      h = innerHeight
    this.gl.setPixelRatio(
      this.sharp ? Math.min(devicePixelRatio || 1, 1.75) : Math.min(devicePixelRatio || 1, 0.88),
    )
    this.gl.setSize(w, h, false)
    this.gl.shadowMap.enabled = this.sharp
    this.camera.aspect = w / h
    this.camera.updateProjectionMatrix()
  }
  async load(src) {
    const skin = await craft(src)
    hull.clear()
    this.exhaust?.dispose()
    this.exhaust = nozzles(src)
    hull.add(skin.group, this.exhaust.group)
    this.skin = skin
  }
  draw(s) {
    const p = s.pilot,
      a = s.src,
      q = s.camera,
      cam = this.camera
    const d = offsets[a.name] * this.zoom * (cam.aspect < 1 ? 1.27 : 1)
    cam.quaternion.copy(q).multiply(basis)
    const portrait = cam.aspect < 0.85
    const side = portrait ? cam.aspect * 0.137 : clamp(cam.aspect * 0.223, 0.14, 0.42)
    cam.position
      .set(-d, -side * d, (portrait ? 0.143 : 0.068) * d)
      .applyQuaternion(q)
      .add(p.xyz)
    cam.updateMatrixWorld(true)
    this.sky.position.copy(cam.position)
    this.sun.position.copy(p.xyz).add(V(-42, 42, 54))
    this.sun.target.position.copy(p.xyz)
    hull.position.copy(p.chain.com).applyQuaternion(p.R).negate().add(p.xyz)
    hull.quaternion.copy(p.R)
    const f = transforms(a.visual, p.q)
    this.skin.rebind(f, 0, handFrames(a.visual, f, 'mounted'))
    this.exhaust.draw(p)
    this.mark(s.gate)
    this.gl.render(this.scene, cam)
    const gate = gates[s.gate],
      ray = V(1, 0, 0).applyQuaternion(p.R)
    const roll = V(0, 1, 0).applyQuaternion(p.R).applyQuaternion(q.clone().invert())
    return {
      nose: lens(cam, ray),
      roll: Math.atan2(roll.z, roll.y),
      gate: gate ? lens(cam, gate.center, true) : null,
      distance: gate ? p.xyz.distanceTo(gate.center) : null,
      anchor: s.position ? lens(cam, s.position, true) : null,
      drift: p.velocity.length() > 0.05 ? lens(cam, p.velocity) : null,
    }
  }
}
