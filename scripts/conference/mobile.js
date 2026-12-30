// Direct playback of measured world positions, mounted equipment and held valves.
import * as T from 'three'
import { bind, handFrames, transforms } from '../../viewer/twin/ms/model.js'
import { file, V, sampleAt, Qi, interpolate } from '../documentary/studio.js'

const assets = new Map()
const axis = V([0, 1, 0])

function strut(root, b) {
  const support = (radius, color) => {
    const mesh = new T.Mesh(
      new T.CylinderGeometry(radius, radius, 1, 18),
      new T.MeshStandardMaterial({ roughness: 0.61, metalness: 0.32, color }),
    )
    root.add(mesh)
    return mesh
  }
  const tube = support(0.27, 0x263942),
    shaft = support(0.16, 0xafc2c5)
  return (tr) => {
    const p = V(b.pad).applyMatrix4(tr.get('upper_r')),
      q = V(b.band).applyMatrix4(tr.get('fore_r'))
    const direction = q.clone().sub(p),
      length = direction.length()
    tube.position.copy(p).lerp(q, 0.28)
    shaft.position.copy(p).lerp(q, 0.77)
    tube.scale.y = length * 0.56
    shaft.scale.y = length * 0.46
    tube.quaternion.setFromUnitVectors(axis, direction.normalize())
    shaft.quaternion.copy(tube.quaternion)
  }
}
function jet(root, port, id) {
  const nozzle = new T.Group()
  for (const [size, mult, color, opacity] of [
    [0.52, 1, 0x238de0, 0.42],
    [0.36, 0.75, 0x8ae2f9, 0.65],
    [0.23, 0.51, 0xffffff, 0.98],
  ]) {
    const plume = new T.Mesh(
      new T.ConeGeometry(size, mult, 20),
      new T.MeshBasicMaterial({
        color,
        transparent: true,
        opacity,
        depthWrite: false,
        toneMapped: false,
        blending: T.AdditiveBlending,
      }),
    )
    plume.position.y = mult * 0.5
    nozzle.add(plume)
  }
  root.add(nozzle)
  return (tr, z, i) => {
    const duty = z.power?.[i]?.[id] || 0
    nozzle.visible = duty > 0.001
    if (nozzle.visible) {
      const m = tr.get(port.link)
      const main = port.group === 'main'
      const dir = V(z.axes[port.name] || port.axis)
        .transformDirection(m)
        .negate()
      nozzle.position.copy(V(main ? z.sites[id / 3] : port.pos).applyMatrix4(m))
      nozzle.scale.y = (main ? 15 : 9) * Math.sqrt(duty)
      nozzle.quaternion.setFromUnitVectors(axis, dir)
    }
  }
}
export async function vehicle(key, which, mode) {
  const name = [key, which, mode].join('/')
  if (assets.has(name)) return assets.get(name)
  if (!['ground', 'space'].includes(mode)) throw Error('Unknown vehicle replay')
  const path = which === 'bare' ? key : 'armed/' + key + '-' + which
  const extra =
    mode === 'ground' && (which === 'lunar' || which.endsWith('-off') || /(follow|sensed)$/.test(which))
  const location =
    mode === 'space' ? 'new/route-' + which : extra ? 'new/' + key + '-' + which : 'course/' + path
  const [z, p] = await Promise.all([file(location + '.json'), file(key + '.json')])
  if ((z.key && z.key.split('-')[0] !== key) || z.q[0].length !== p.joints.length + 7)
    throw Error('Wrong chassis')
  const { equipment, shieldRig } = p.latest
  const item = z.mount ? { ...equipment.items[z.mount.item], ...z.mount } : null
  const binary = async (m) => {
    const resp = await fetch('assets/' + m.member)
    if (!resp.ok) throw Error('Missing mesh')
    return resp.arrayBuffer()
  }
  const skin = await bind(key, p, {
    read: (_, gear) => binary(gear ? equipment : p),
    hasGear: () => !!item,
    readShield: item?.plate ? () => binary(shieldRig) : null,
  })
  const hull = new T.Group(),
    object = new T.Group()
  object.add(hull)
  hull.add(skin.group)
  const brace = item?.brace && strut(hull, item.brace)
  const jets = z.power ? p.latest.ports.slice(0, 6).map((v, i) => jet(hull, v, i)) : []
  const axes = z.axes ? new Map(Object.entries(z.axes)) : null
  function pose(time) {
    const pair = sampleAt(time, z.t),
      [a, b, f] = pair,
      i = f === 1 ? b : a
    const q = interpolate(z.q, pair)
    hull.position.fromArray(q)
    hull.quaternion.copy(Qi(z.q[a].slice(3, 7))).slerp(Qi(z.q[b].slice(3, 7)), f)
    const frames = transforms(p, q.slice(7))
    if (brace) brace(frames)
    const fore = frames.get('fore_l')
    const plate = item?.plate
      ? [
          ...V(item.plate).applyMatrix4(fore).toArray(),
          ...new T.Quaternion().setFromRotationMatrix(fore).toArray(),
        ]
      : null
    skin.rebind(frames, 0, handFrames(p, frames, 'mounted'), axes, null, item, plate)
    for (const burn of jets) burn(frames, z, i)
    return {
      object,
      hull,
      z,
      p,
      i,
      frames,
      pair,
      time,
      origin: interpolate(z.com, pair),
      velocity: interpolate(z.v, pair),
    }
  }
  const value = { pose, z }
  assets.set(name, value)
  return value
}
