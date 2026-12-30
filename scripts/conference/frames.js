import { plate } from './lab.js'
import { sky, g, jpeg, filled, captions, phase } from './cinema/ink.js'
import * as opening from './cinema/opening.js'
import * as economy from './cinema/economy.js'
import * as memory from './cinema/memory.js'
import { play } from './cinema/sortie.js'
import * as cycles from './cinema/cycles.js'
import * as solve from './cinema/solve.js'
import * as races from './cinema/races.js'
import * as thrust from './cinema/thrust.js'
import * as joint from './cinema/joint.js'
import * as choices from './cinema/choices.js'
import * as feedback from './cinema/feedback.js'
import * as learn from './cinema/learn.js'
import * as systems from './cinema/systems.js'
import * as surface from './cinema/surface.js'
import * as ending from './cinema/ending.js'
import * as training from './cinema/training.js'

window.plate = plate
const catalogue = {
  ...opening,
  ...economy,
  ...memory,
  play,
  ...cycles,
  ...solve,
  ...races,
  ...thrust,
  ...joint,
  ...choices,
  ...feedback,
  ...learn,
  ...systems,
  ...surface,
  ...ending,
  ...training,
  path: cycles.pathOrder,
  return: races.repeat,
  draw: systems.dash,
  finale: ending.close,
}
window.shots = Object.keys(catalogue)
window.shot = async ({ cut: c, frame, quality = 0.966, subs = true }) => {
  const render = catalogue[c.id]
  if (!render) throw Error('Unknown scene ' + c.id)
  if (!Number.isInteger(frame) || frame < 0 || frame >= c.frames)
    throw Error('Invalid frame ' + frame)
  const t = frame / 30
  sky()
  g.save()
  await render(c, t, frame)
  if (subs) captions(c, t)
  g.restore()
  let level = 1 - phase(frame, 0, 9) * phase(c.frames - frame, 1, 10)
  if (level) filled(0, 0, 1920, 1080, 'rgba(4,10,17,' + level + ')')
  if (!window.healthy()) throw Error('WebGL context lost')
  return quality ? jpeg(quality) : g.canvas.toDataURL('image/png')
}
