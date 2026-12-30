// A single skinned mesh may contain both arms and the chassis. Suppress only
// triangles whose nonzero influences belong entirely to the missing branch.
// Leave the original geometry, rest transforms and physics records untouched.
const variants = new WeakMap()

function armBones(root, data, side) {
  const indices = [data.pivots['shoulder_' + side]]
  const cap = data.armour?.[side]
  if (cap) indices.push(cap.bone)
  const bones = new Set()
  for (const i of indices) {
    const node = root.getObjectByName('Bone_' + i)
    if (!node) throw Error('No shoulder node ' + i)
    node.traverse((n) => bones.add(n))
  }
  return bones
}

export function excluding(geometry, bones, removed) {
  const ids = geometry.getAttribute('skinIndex')
  const weights = geometry.getAttribute('skinWeight')
  if (
    !ids ||
    !weights ||
    ids.count !== weights.count ||
    ids.itemSize !== 4 ||
    weights.itemSize !== 4
  )
    throw Error('Missing skin influences')
  const absent = new Uint8Array(ids.count)
  for (let v = 0; v < ids.count; v++) {
    let live = false,
      lost = false
    for (let i = 0; i < 4; i++) {
      if (weights.getComponent(v, i) <= 0) continue
      const bone = bones[ids.getComponent(v, i)]
      if (!bone) throw Error('Unknown bone influence')
      if (removed.has(bone)) lost = true
      else live = true
    }
    if (live === lost) throw Error('Cannot attribute vertex to a single part')
    absent[v] = Number(lost)
  }
  if (!absent.some(Boolean)) return geometry
  const src = geometry.getIndex()
  const n = src?.count ?? ids.count
  if (n % 3 || geometry.groups.length || geometry.drawRange.start || geometry.drawRange.count < n)
    throw Error('Expected one complete triangle primitive')
  const remaining = []
  for (let i = 0; i < n; i += 3) {
    const a = src ? src.getX(i) : i
    const b = src ? src.getX(i + 1) : i + 1
    const c = src ? src.getX(i + 2) : i + 2
    if (
      a >= absent.length ||
      b >= absent.length ||
      c >= absent.length ||
      absent[a] !== absent[b] ||
      absent[a] !== absent[c]
    )
      throw Error('Triangle crosses the attachment')
    if (!absent[a]) remaining.push(a, b, c)
  }
  const result = geometry.clone()
  result.setIndex(remaining)
  result.setDrawRange(0, remaining.length)
  return result
}

export function missingArm(root, data, side = null) {
  let entry = variants.get(root)
  if (!side && !entry) return
  if (side !== null && side !== 'l' && side !== 'r') throw Error('Unexpected missing limb')
  if (!entry) {
    const parts = []
    const scene = root.children[0]
    scene.traverse((mesh) => {
      if (mesh.isSkinnedMesh) parts.push({ mesh, original: mesh.geometry })
    })
    if (!parts.length) throw Error('No skinned model')
    entry = { parts, side: null }
    variants.set(root, entry)
  }
  if (side === entry.side) return
  if (side && !entry[side]) {
    const nodes = armBones(root, data, side)
    const list = entry.parts.map(({ mesh, original }) =>
      excluding(original, mesh.skeleton.bones, nodes),
    )
    if (!list.some((g, i) => g !== entry.parts[i].original)) throw Error('No missing triangles')
    entry[side] = list
  }
  entry.parts.forEach(({ mesh, original }, i) => {
    mesh.geometry = side ? entry[side][i] : original
  })
  entry.side = side
}
