// Render the collision shapes of the small-angle simulation directly from
// the recorded world-space matrices. Linkage radii show the contact mode.
import * as T from 'three'
import { file, V, Qi, interpolate, sampleAt } from '../documentary/studio.js'

const archive = new Map()
function surface(color, metalness = 0.16, roughness = 0.53) {
  return new T.MeshStandardMaterial({ color, metalness, roughness })
}

export async function coupling(name, time) {
  if (!archive.has(name)) {
    const z = await file('new/response-' + name + '.json')
    const root = new T.Group()
    const blocks = z.boxes.map((spec) => {
      const box = new T.Mesh(
        new T.BoxGeometry(...spec.size),
        surface(
          spec.name === 'fore_r'
            ? 0xeeae53
            : spec.name === 'upper_r'
              ? 0xbce3df
              : spec.name === 'hull'
                ? 0x7f9cb4
                : 0x9baec5,
        ),
      )
      box.add(
        new T.LineSegments(
          new T.EdgesGeometry(box.geometry),
          new T.LineBasicMaterial({ color: 0xc2dbea, transparent: true, opacity: 0.57 }),
        ),
      )
      root.add(box)
      return box
    })
    const push = z.scene.attachment.kind === 'push'
    const mass = new T.Mesh(new T.SphereGeometry(z.radius, 32, 24), surface(0xf19c55, 0.14, 0.45))
    const hook = new T.Mesh(new T.SphereGeometry(0.11, 24, 16), surface(0xf5e4b6))
    const shaft = new T.Mesh(
      new T.CylinderGeometry(push ? 0.061 : 0.028, push ? 0.061 : 0.028, 1, 20),
      surface(push ? 0xefa349 : 0x57cabe),
    )
    root.add(mass, hook, shaft)
    const strut = push ? new T.Mesh(new T.CylinderGeometry(0.093, 0.093, 1, 20), surface(0xc7d7e6)) : null
    if (strut) root.add(strut)
    archive.set(name, { z, root, blocks, mass, hook, shaft, strut })
  }
  const { z, root, blocks, mass, hook, shaft, strut } = archive.get(name)
  const pair = sampleAt(time, z.t),
    [l, r, t] = pair
  for (let i = 0; i < blocks.length; i++) {
    const p = z.q[l][i],
      q = z.q[r][i],
      box = blocks[i]
    box.quaternion.copy(Qi(p.slice(3))).slerp(Qi(q.slice(3)), t)
    box.position.fromArray(p).lerp(V(q.slice(0, 3)), t)
  }
  mass.position.fromArray(interpolate(z.cargo, pair))
  hook.position.fromArray(interpolate(z.anchor, pair))
  const axis = mass.position.clone().sub(hook.position)
  shaft.scale.y = axis.length()
  shaft.position.copy(hook.position).lerp(mass.position, 0.5)
  shaft.quaternion.setFromUnitVectors(new T.Vector3(0, 1, 0), axis.normalize())
  if (strut) {
    strut.scale.y = shaft.scale.y * 0.52
    strut.position.copy(hook.position).lerp(mass.position, 0.26)
    strut.quaternion.copy(shaft.quaternion)
  }
  return { object: root, hull: blocks[0], z, pair, time, origin: interpolate(z.com, pair) }
}
