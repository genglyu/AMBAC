// Render the user's measured payloads in the same frames used by Equipped.
import * as T from 'three'
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js'
import { View as Range } from './view.js'
import { exhaust } from './exhaust.js'
import { clamp } from './mechanics.js'

const V = (...a) => new T.Vector3(...a),
  M = () => new T.Matrix4(),
  one = V(1, 1, 1)
const cache = new Map()
function decode(data) {
  const s = atob(data),
    a = new Uint8Array(s.length)
  for (let i = 0; i < s.length; i++) a[i] = s.charCodeAt(i)
  return a.buffer
}
async function load(id) {
  const bytes = decode(document.getElementById(id).textContent.trim())
  const glb = await new GLTFLoader().parseAsync(bytes, '')
  glb.scene.traverse((o) => {
    if (!o.isMesh) return
    o.frustumCulled = false
    o.castShadow = o.receiveShadow = true
    if ('metalness' in o.material) o.material.metalness = 0.12
    if (o.material.map) o.material.map.anisotropy = 4
  })
  return glb.scene
}
function mount(item, shield = false) {
  const a = item.scale
  const scaled = M().set(0, 0, a, 0, a, 0, 0, 0, 0, a, 0, 0, 0, 0, 0, 1)
  const t = shield
    ? M().makeTranslation(...item.mount_to_center_m.map((x) => -x))
    : M().setFromMatrix3(new T.Matrix3().set(...item.axis.flat()))
  return t.multiply(scaled).multiply(M().makeTranslation(...item.origin.map((x) => -x)))
}

function blade(item) {
  const root = new T.Group()
  root.name = 'beam'
  const { start_m, length_m, radius_m } = item.beam
  root.position.set(start_m, 0, 0)
  for (const [r, opacity, color] of [
    [1, 0.98, 0xfff5fc],
    [1.35, 0.56, 0xff4994],
    [2.4, 0.17, 0xff367f],
    [3.5, 0.07, 0xff2d79],
  ]) {
    const m = new T.MeshBasicMaterial({
      color,
      transparent: true,
      opacity,
      depthWrite: r === 1,
      blending: r === 1 ? T.NormalBlending : T.AdditiveBlending,
      toneMapped: false,
    })
    const g = new T.CapsuleGeometry(radius_m * r, length_m, 6, 16)
      .rotateZ(-Math.PI / 2)
      .translate(length_m / 2, 0, 0)
    const tube = new T.Mesh(g, m)
    tube.renderOrder = r === 1 ? 0 : 1
    root.add(tube)
  }
  return root
}

function mirrored(skin, kit) {
  const rack = kit.items.saber.survey,
    candidates = []
  skin.group.traverse((o) => {
    if (o.isSkinnedMesh && o.geometry.getAttribute('position').count === rack.count)
      candidates.push(o)
  })
  const selected = candidates.find(
    (m) =>
      m.geometry.index.count ===
      (decode(kit.shapes.saber.triangles).byteLength +
        decode(kit.shapes.socket.triangles).byteLength) /
        2,
  )
  if (
    !selected ||
    candidates.filter((m) => m.geometry.index.count === selected.geometry.index.count).length !== 1
  )
    throw Error('找不到与原刀柄测绘一致的表面')
  const make = (name) => {
    const piece = kit.shapes[name],
      g = new T.BufferGeometry()
    g.setAttribute('position', new T.BufferAttribute(new Float32Array(decode(piece.vertices)), 3))
    g.setIndex(new T.BufferAttribute(new Uint16Array(decode(piece.triangles)), 1))
    for (const key of ['uv', 'uv1', 'color']) {
      const a = selected.geometry.getAttribute(key)
      if (a) g.setAttribute(key, a.clone())
    }
    g.computeVertexNormals()
    const obj = new T.Mesh(g, selected.material)
    obj.name = name
    obj.castShadow = obj.receiveShadow = true
    return obj
  }
  return { post: make('saber'), socket: make('socket') }
}

async function payloads(src, skin) {
  const group = new T.Group(),
    kit = src.equipment
  group.name = 'onboard-equipment'
  if (!kit) return { group, draw() {} }
  const art = new Map()
  const scene = await load('gear-' + src.name)
  let beam
  for (const [name, item] of Object.entries(kit.items)) {
    const slot = new T.Group()
    slot.name = 'mount-' + name
    slot.matrixAutoUpdate = false
    if (name === 'saber') {
      const { post, socket } = mirrored(skin, kit)
      beam = blade(item)
      group.add(socket)
      slot.add(post, beam)
    } else {
      const shield = name === 'shield'
      const body = shield
        ? await load('gear-shield')
        : scene.children.find((x) => x.name === item.root)
      if (!body) throw Error('缺少装备 ' + name)
      const g = new T.Group()
      g.matrixAutoUpdate = false
      g.matrix.copy(mount(item, shield))
      g.add(body)
      slot.add(g)
    }
    group.add(slot)
    art.set(name, slot)
  }
  group.visible = false
  return {
    group,
    art,
    beam,
    draw(pilot, hull) {
      const c = pilot.chain
      group.visible = !!c.kit
      if (!c.kit) return
      if (c.loose) hull.updateWorldMatrix(true, false)
      for (const [key, g] of art) {
        if (key === 'shield' && c.loose) {
          g.matrix
            .copy(hull.matrixWorld)
            .invert()
            .multiply(M().compose(c.loose.x, c.loose.R, one))
        } else {
          const frame = c.items.get(key)
          g.matrix.compose(frame.p, frame.R, one)
        }
        g.matrixWorldNeedsUpdate = true
      }
      if (beam) {
        const t = c.progress('saber', 0).position
        beam.scale.x = clamp(1 - t * 7, 0, 1)
        beam.visible = beam.scale.x > 1e-4
      }
    },
  }
}

export class View extends Range {
  async load(src) {
    const job = (this.loadingJob = {})
    // The base viewer owns a common hull. Finish any pending skin loads
    // in order, so a late parse cannot replace a newer selection.
    this.pendingSkin = (this.pendingSkin || Promise.resolve())
      .catch(() => {})
      .then(() => {
        if (job === this.loadingJob) return super.load(src)
      })
    await this.pendingSkin
    if (job !== this.loadingJob) return
    const base = this.skin
    if (!cache.has(src.name)) cache.set(src.name, payloads(src, base))
    const gear = await cache.get(src.name)
    if (job !== this.loadingJob) return
    const hull = base.group.parent
    this.exhaust.group.removeFromParent()
    this.exhaust.dispose()
    this.exhaust = exhaust(src)
    hull.add(gear.group, this.exhaust.group)
    this.equipment = gear
    this.skin = {
      ...base,
      rebind: (pose, cant, hands) => {
        const p = this.active
        if (this.observing) {
          // Orbit around the machine when inspecting it. The normal camera
          // looks past the right shoulder so the reticle is unobstructed.
          const cam = this.camera
          const depth = cam.position
            .clone()
            .sub(p.xyz)
            .applyQuaternion(cam.quaternion.clone().invert()).z
          cam.position.set(0, 0, depth).applyQuaternion(cam.quaternion).add(p.xyz)
          if (p.chain.kit?.items.launcher) {
            const f = clamp(1 - p.chain.progress('launcher', 0).position, 0, 1)
            cam.position.add(V(2.3 * f * f * (3 - 2 * f), 0, 0).applyQuaternion(p.R))
          }
          cam.updateMatrixWorld(true)
          this.sky.position.copy(cam.position)
        }
        base.rebind(pose, 0, hands, p.manifold.pointing, null, p.chain.wrist)
        gear.draw(p, hull)
      },
    }
  }
  draw(s) {
    this.active = s.pilot
    this.observing = s.free
    return super.draw(s)
  }
}
