// Non-colliding fixed reference structures. Passage is scored at the ring plane.
import * as T from 'three'
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js'
import { gates } from './sortie.js'
import { sequence } from './sky.js'

const V = (...x) => new T.Vector3(...x)
const pi = Math.PI
const alloy = (color, metalness = 0.39, roughness = 0.56) =>
  new T.MeshStandardMaterial({ color, metalness, roughness })
const pale = alloy(0xb8c7cb),
  white = alloy(0xe2e9ea),
  dark = alloy(0x253343, 0.62),
  graphite = alloy(0x111b29)
const yellow = alloy(0xe4973b),
  brown = alloy(0xa0502f),
  copper = alloy(0xc88d55)
const beam = new T.MeshBasicMaterial({ color: 0x97e5ff, toneMapped: false })
const orange = new T.MeshBasicMaterial({ color: 0xffac52, toneMapped: false })
const dummy = new T.Object3D()

class Kit {
  constructor() {
    this.batch = new Map()
  }
  part(geo, material, pos, quat = null, scale = null) {
    const parts = this.batch.get(material) || []
    dummy.position.copy(pos)
    dummy.quaternion.copy(quat || new T.Quaternion())
    dummy.scale.copy(scale || V(1, 1, 1))
    dummy.updateMatrix()
    geo.applyMatrix4(dummy.matrix)
    parts.push(geo.index ? geo.toNonIndexed() : geo)
    this.batch.set(material, parts)
  }
  box(s, p, m, q) {
    this.part(new T.BoxGeometry(...s), m, p, q)
  }
  bar(a, b, width, material, taper = 1, sides = 8) {
    const delta = b.clone().sub(a),
      q = new T.Quaternion().setFromUnitVectors(V(0, 1, 0), delta.clone().normalize())
    const g = new T.CylinderGeometry(taper * width, width, delta.length(), sides)
    this.part(g, material, a.clone().lerp(b, 0.5), q)
  }
  finish(parent, shadow = false) {
    for (const [material, geos] of this.batch) {
      const geo = mergeGeometries(geos, false)
      const mesh = new T.Mesh(geo, material)
      mesh.castShadow = mesh.receiveShadow = shadow
      parent.add(mesh)
      geos.forEach((g) => g.dispose())
    }
  }
}

function stencil(name) {
  const canvas = document.createElement('canvas')
  canvas.width = 256
  canvas.height = 128
  const ctx = canvas.getContext('2d')
  ctx.fillStyle = '#172431'
  ctx.fillRect(0, 0, 256, 128)
  ctx.fillStyle = '#ecf8ff'
  ctx.font = '900 105px sans-serif'
  ctx.textAlign = 'center'
  ctx.fillText(name, 128, 102)
  const map = new T.CanvasTexture(canvas)
  map.colorSpace = T.SRGBColorSpace
  return new T.MeshBasicMaterial({ map, toneMapped: false, side: T.DoubleSide })
}

function hoop(gate, i) {
  const { center, normal, radius: r } = gate
  const root = new T.Group()
  const kit = new Kit(),
    q = new T.Quaternion(),
    x = V(1, 0, 0)
  const strip = new T.MeshBasicMaterial({ color: 0xffbb63, toneMapped: false })
  const at = (angle, radius = r, s = 0) => V(s, radius * Math.cos(angle), radius * Math.sin(angle))
  for (let j = 0; j < 36; j++) {
    const a = (j * pi) / 18,
      b = ((j + 1) * pi) / 18
    const mid = (a + b) / 2
    q.setFromAxisAngle(x, mid)
    const marker = j % 3 === 0
    kit.box([2.2, 2.1, 5.41], at(mid, r + 1.68), j % 3 === 1 ? dark : pale, q)
    kit.box([2.4, 0.52, 5.32], at(mid, r + 0.4), graphite, q)
    kit.box([0.18, 0.44, 4.86], at(mid, r + 0.48, -1.24), strip, q)
    kit.box([0.16, 0.12, 4.8], at(mid, r + 2.1, -1.16), white, q)
    kit.bar(at(a, r + 3, 1), at(b, r + 3, 1), 0.19, graphite)
    if (marker) {
      q.setFromAxisAngle(x, a)
      kit.box([3.6, 4, 1.46], at(a, r + 2), dark, q)
      kit.box([3.7, 1.77, 1.62], at(a, r + 2.7), j % 9 === 0 ? yellow : white, q)
      kit.box([3.75, 0.44, 1.56], at(a, r + 1), strip, q)
      kit.box([1.4, 1, 0.54], at(a, r + 4.3), strip, q)
    }
  }
  const face = new T.Quaternion().setFromRotationMatrix(
    new T.Matrix4().makeBasis(V(0, -1, 0), V(0, 0, 1), V(-1, 0, 0)),
  )
  kit.box([4, 11.5, 6], V(0, 0, r + 4.1), dark)
  kit.part(
    new T.PlaneGeometry(10, 5),
    stencil(String(i + 1).padStart(2, '0')),
    V(-2.05, 0, r + 4.1),
    face,
  )
  for (const sign of [-1, 1]) kit.box([4, 1.2, 5.8], V(0, sign * 6.4, r + 4.1), yellow)
  kit.finish(root)
  root.quaternion.setFromUnitVectors(x, normal)
  root.position.copy(center)
  return { root, strip }
}

function arrayFinish() {
  const c = document.createElement('canvas')
  c.width = 256
  c.height = 512
  const g = c.getContext('2d')
  g.fillStyle = '#081425'
  g.fillRect(0, 0, 256, 512)
  const rand = sequence(492)
  for (let i = 0; i < 8; i++)
    for (let j = 0; j < 16; j++) {
      g.fillStyle = 'hsl(' + (213 + rand() * 11) + ' 50% ' + (18 + rand() * 13) + '%)'
      g.fillRect(i * 32 + 1, j * 32 + 1, 30, 30)
      g.fillStyle = 'rgba(171,194,218,.4)'
      g.fillRect(i * 32 + 2, j * 32 + 16, 28, 1.7)
      g.fillRect(i * 32 + 16, j * 32 + 2, 1, 28)
    }
  const map = new T.CanvasTexture(c)
  map.anisotropy = 4
  map.colorSpace = T.SRGBColorSpace
  return new T.MeshStandardMaterial({
    map,
    metalness: 0.18,
    roughness: 0.46,
    side: T.DoubleSide,
    emissive: 0x071225,
  })
}

function station() {
  const kit = new Kit(),
    hub = new T.Group()
  const surface = arrayFinish()
  const tube = (a, b, r, m, s = 1) => kit.bar(V(0, 0, a), V(0, 0, b), r, m, s, 24)
  tube(-50, 48, 1.4, dark)
  const rng = sequence(230)
  for (let z = -36; z <= 36; z += 12) {
    tube(z - 5, z + 5, 5.1, white)
    tube(z - 5.2, z - 4.1, 5.29, dark)
    tube(z + 2.3, z + 3.4, 5.27, z % 24 === 0 ? copper : pale)
    tube(z + 4.6, z + 5.25, 5.37, graphite)
    tube(z - 6, z - 5.2, 3.87, dark)
    for (let i = 0; i < 12; i++) {
      const a = (i * pi) / 6,
        q = new T.Quaternion().setFromAxisAngle(V(0, 0, 1), a)
      kit.box(
        [0.52, 1.22, 3.2 + rng()],
        V(5.03 * Math.cos(a), 5.03 * Math.sin(a), z - 1),
        i % 4 === 0 ? dark : pale,
        q,
      )
      kit.box(
        [0.22, 0.85, 0.22],
        V(5.31 * Math.cos(a), 5.31 * Math.sin(a), z),
        i % 4 === 0 ? beam : dark,
        q,
      )
    }
  }
  tube(40, 45, 4.8, pale, 0.53)
  tube(45, 47, 2.67, brown)
  tube(47, 55, 0.65, white)
  tube(54, 64, 0.15, copper)
  tube(63.6, 64, 0.33, beam)
  tube(-44, -40, 3.1, dark, 1.6)
  tube(-51, -44, 4, white)
  tube(-55, -51, 4.7, graphite, 0.6)
  const normal = new T.Quaternion().setFromAxisAngle(V(0, 1, 0), -pi / 2)
  for (const z of [-26, 23]) {
    for (const side of [-1, 1]) {
      const end = side * 69
      kit.bar(V(0, 0, z), V(0, end, z), 1.12, dark)
      for (let j = 0; j < 11; j++) {
        const a = side * (j * 5.9 + 4),
          b = a + side * 5.9
        for (const up of [-1, 1]) {
          kit.bar(V(0, a, z + 2 * up), V(0, b, z + 2 * up), 0.24, white)
          kit.bar(V(0, a, z + 2 * up), V(0, b, z - 2 * up), 0.19, j % 2 ? copper : pale)
        }
        kit.box([2.9, 1.4, 5.12], V(0, a, z), j % 3 !== 0 ? pale : yellow)
      }
      for (let j = 0; j < 6; j++) {
        const y = (14 + j * 9.6) * side
        for (const up of [-1, 1]) {
          const center = V(0, y, z + up * 11.1)
          kit.box([0.63, 9.31, 16.49], center, graphite)
          kit.part(new T.PlaneGeometry(16.12, 9.07), surface, center.clone().add(V(-0.34, 0, 0)), normal)
          kit.box([0.88, 0.24, 16.62], center.clone().add(V(0, 4.58, 0)), copper)
          kit.box([0.82, 9.39, 0.19], center.clone().add(V(0, 0, up * 8.16)), white)
        }
      }
      kit.box([2.9, 1.78, 4.81], V(0, end, z), dark)
      kit.box([3, 1.9, 0.71], V(0, end, z), orange)
    }
  }
  kit.bar(V(0, 0, 0), V(-7, 13, 3), 1.42, dark)
  kit.bar(V(-7, 13, 3), V(-9, 15, 5), 1, white, 7.5, 24)
  kit.bar(V(-9, 15, 5), V(-11, 17, 7), 0.16, pale)
  kit.bar(V(-11, 17, 7), V(-11.5, 17.5, 7.5), 0.58, dark)
  kit.finish(hub)
  return hub
}

export function range(scene) {
  const relay = station()
  relay.position.set(235, -179, 28)
  relay.rotation.set(-0.28, 0.23, -0.86, 'ZYX')
  scene.add(relay)
  const far = relay.clone()
  far.scale.setScalar(0.58)
  far.position.set(510, 303, 128)
  far.rotation.set(0.52, -0.55, 1.1)
  scene.add(far)
  const rings = gates.map(hoop)
  rings.forEach((r) => scene.add(r.root))
  const kit = new Kit()
  // Markers at fixed 25 m intervals provide nearby translational parallax.
  for (let i = -4; i <= 38; i++) {
    const x = i * 25,
      high = i % 4 === 0
    for (const sign of [-1, 1]) {
      const c = V(x, sign * 46, -29)
      kit.box([1.1, 1.1, high ? 4.6 : 2.1], c, high ? pale : dark)
      kit.box([1.25, 1.25, 0.56], c.clone().add(V(0, 0, high ? 1.82 : 0.6)), sign > 0 ? beam : orange)
      if (high) {
        kit.box([2.8, 2.8, 0.36], c.clone().add(V(0, 0, -1.88)), pale)
        kit.box([1.2, 1.2, 0.82], c, graphite)
      }
    }
  }
  kit.finish(scene)
  return (id) => {
    rings.forEach((r, i) => {
      r.root.visible = i <= id + 1 || id === gates.length
      r.strip.color.setHex(i === id ? 0xffbc65 : i < id ? 0x6cdbbe : 0x89b4ca)
    })
  }
}
