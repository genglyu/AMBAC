// Build-time access to the very same manifest used by ambac.twin.fleet.
import { createHash } from 'node:crypto'
import { readFileSync } from 'node:fs'
import { resolve } from 'node:path'
import { isDeepStrictEqual as equal } from 'node:util'
import { fileURLToPath } from 'node:url'
import { checkInstallation } from './validate.mjs'

const root = fileURLToPath(new URL('../../', import.meta.url))
const file = (name) => readFileSync(resolve(root, name))
export const catalogue = JSON.parse(file('models/fleet.json'))
if (catalogue.schema !== 'ambac.fleet/1') throw Error('模型清单版本不兼容')
const checksum = (bytes) => createHash('sha256').update(bytes).digest('hex')
const assets = new Map(
  file(catalogue.assets_sha256)
    .toString()
    .trim()
    .split(/\r?\n/)
    .map((line) => {
      const [hash, name] = line.split('  ')
      return [name, hash]
    }),
)

function checked({ path, sha256 }) {
  const bytes = file(path)
  if (checksum(bytes) !== sha256) throw Error('模型记录不一致 ' + path)
  return bytes
}

export function source(member, hash) {
  const path = catalogue.assets + '/' + member
  if (!hash || assets.get(path) !== hash) throw Error('未登记的模型 ' + member)
  return { path, bytes: checked({ path, sha256: hash }) }
}

function verifyGear(key, ref, gear) {
  const loadout = catalogue.loadouts[key]
  if (!loadout && !gear) return
  if (!loadout || !gear || !equal(loadout.order, gear.order)) throw Error('装备清单不匹配 ' + key)
  const inventory = new Set([...loadout.order, ...Object.keys(loadout.mass_overrides_kg)])
  if (!equal(inventory, new Set(Object.keys(gear.items)))) throw Error('装备数量不匹配 ' + key)
  const reg = JSON.parse(checked(ref.weapons))
  for (const field of ['member', 'sha256', 'socket', 'elbow', 'wrist', 'wrist_m', 'anchor_m'])
    if (!equal(reg[field], gear[field])) throw Error('握持点不匹配 ' + key + ' / ' + field)
  for (const [name, item] of Object.entries(gear.items)) {
    const mass = loadout.mass_overrides_kg[name] ?? reg.load_kg
    const total = item.boxes.reduce((sum, b) => sum + b.mass, 0)
    if (!(item.name === name && Math.abs(item.mass - mass) < 1e-8 && Math.abs(total - mass) < 1e-8))
      throw Error('装备质量不匹配 ' + name)
  }
  if (ref.rack && !equal(JSON.parse(checked(ref.rack)), gear.items.saber.survey))
    throw Error('军刀架不匹配')
  if (ref.shield) {
    const shield = JSON.parse(checked(ref.shield)),
      item = gear.items.shield
    if (
      item.member !== shield.member ||
      item.sha256 !== shield.sha256 ||
      !equal(item.held_m, shield.center_m) ||
      !equal(item.boxes[0].size, shield.size_m)
    )
      throw Error('盾牌不匹配')
  }
  if (ref.shoulder) checked(ref.shoulder)
}

export function verify(src) {
  const ref = catalogue.vehicles[src.name]
  if (
    !ref ||
    ref.appearance !== src.visual.member ||
    src.survey !== catalogue.survey.sha256 ||
    src.installation !== catalogue.installation
  )
    throw Error('机体与总表不相符 ' + src.name)
  checked(catalogue.survey)
  checked(ref.urdf)
  const rig = JSON.parse(checked(ref.physics))
  const hash = ref.urdf.sha256
  checkInstallation(src, rig, hash)
  verifyGear(src.name, ref, src.equipment)
  return { rig, hash }
}
