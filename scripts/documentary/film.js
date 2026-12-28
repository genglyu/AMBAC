import {
  draw3,
  transparentView,
  g,
  clamp,
  file,
  jpeg,
  machine,
  rigid,
  mapSphere,
  phase,
} from './studio.js'
import { box, strap, keys, strains } from './draw.js'
import { principle } from './principle.js'
import { methods } from './methods.js'
import { fleet } from './fleet.js'
import { engines } from './engines.js'
import { operations } from './operations.js'
import { surface, preload, earthshots } from './ground.js'
import { balance } from './balance.js'
import { jumps } from './jump.js'
import { special } from './special.js'
import { ending } from './ending.js'
const scenes = {
  ...ending,
  ...special,
  ...jumps,
  ...balance,
  ...surface,
  ...principle,
  ...methods,
  ...fleet,
  ...engines,
  ...operations,
}
const needs = {
  ...earthshots,
  open: ['rx78'],
  origin: ['rx78'],
  momentum: ['@reciprocal'],
  reverse: ['@reciprocal'],
  loop: ['@limbs'],
  analog: ['@wheel', '@platform'],
  target: ['@time'],
  solver: ['@time'],
  verify: ['@fuel'],
  coverage: [],
  scores: ['@time'],
  limits: ['@fuel'],
  race: strains.map((n) => '@' + n),
  scoresheet: [],
  holding: ['@load', '@work'],
  strength: [],
  fleet: keys,
  method: ['rx78'],
  transfer: ['ball'],
  envelope: ['rx78'],
  dryfleet: keys,
  decisions: [],
  maps: [],
  exhaust: [],
  flow: ['rx78'],
  strong: ['rx78'],
  retreat: ['rx78'],
  radius: [],
  spin: ['@spin_on', '@spin_off'],
  impact: ['zeong'],
  recovery: ['ball'],
  surface: ['@surface'],
  deploy: ['zeong'],
  wire: ['zeong'],
  winding: ['zeong'],
  guard: ['rx78'],
  throw: ['rx78'],
  draw: ['rx78'],
  readiness: ['rx78'],
  boundaries: ['oggo'],
  close: ['rx78'],
  credits: [],
}
let shot,
  model = {},
  body = {},
  data,
  maps = {}
window.ready = async (s) => {
  shot = s
  if (!data) data = await file('measurements.json')
  const id = s.id
  for (const k of needs[id] || [id]) {
    if (k.startsWith('@')) body[k.slice(1)] = await rigid(k.slice(1))
    else model[k] = await machine(k)
  }
  await preload(id, model, data)
  if (keys.includes(id) || ['maps', 'envelope'].includes(id)) {
    for (const k of id === 'maps' ? keys : [id === 'envelope' ? 'rx78' : id]) {
      if (!maps[k]) maps[k] = mapSphere(data, k)
    }
  }
  await document.fonts.ready
}
window.shoot = (t, q) => {
  const sec = shot.frames / 30,
    u = clamp(t / sec)
  if (!scenes[shot.id]) throw Error('No composition for ' + shot.id)
  g.save()
  scenes[shot.id]({ shot, t, u, sec, voice: shot.voice, d: data, b: body, m: model, maps })
  g.restore()
  const dark =
    shot.id === 'open' ? 1 - phase(t, 0, 0.46) : shot.id === 'credits' ? phase(t, sec - 1.0, sec) : 0
  if (dark) {
    g.globalAlpha = dark
    box(0, 0, 1920, 1080, '#030710')
    g.globalAlpha = 1
  }
  return jpeg(q)
}
window.strap = strap

// Same asset registration as the film. These illustrations do not drive the dynamics.
window.portrait = async ({ key, opts, pose = [] }) => {
  const actor = await machine(key)
  const view = actor.pose(...pose)
  draw3(view.object, { y: 540, ...opts })
  return transparentView()
}
