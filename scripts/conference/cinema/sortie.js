// Render the same controls, multibody solver, mesh bindings and course as orbit.html.
// The film adds larger instrument labels for viewing at a distance.
import { View } from '../../../viewer/orbit/view.js'
import { Sortie, capture } from '../../../viewer/orbit/sortie.js'
import { demonstrate, trainingTicks } from '../../../viewer/orbit/demonstration.js'
import { rad } from '../../../viewer/orbit/mechanics.js'
import { file } from './view.js'
import {
  g,
  save,
  back,
  header,
  filled,
  gradient,
  txt,
  num,
  mono,
  tag,
  line,
  circ,
  path,
  format,
  color,
  stamp,
  white,
  sea,
  pale,
  gold,
  grey,
  black,
} from './ink.js'

let world,
  run,
  peak = 0,
  model
async function ready(c) {
  const z = await file('new/play.json')
  if (c.frames !== z.frames || c.frames * 4 !== trainingTicks)
    throw Error('Changed input clip length')
  if (!world) {
    const visual = z.model.visual
    const req = await fetch('/assets/' + visual.member)
    if (!req.ok) throw Error('No flight mesh')
    const reader = new FileReader()
    const data = await new Promise((resolve, reject) => {
      reader.onload = () => resolve(reader.result)
      reader.onerror = reject
      req
        .blob()
        .then((blob) => reader.readAsDataURL(blob))
        .catch(reject)
    })
    const source = document.createElement('script')
    source.type = 'application/octet-stream'
    source.id = 'mesh-' + z.model.name
    source.textContent = data.slice(data.indexOf(',') + 1)
    document.body.appendChild(source)
    const el = document.createElement('canvas')
    world = new View(el)
    model = z.model
    await world.load(model)
    source.remove()
    if (el.width !== 1920 || el.height !== 1080) throw Error('Mismatched flight viewport')
  }
  return z
}
function hud(p, s, m) {
  const center = [960, 540],
    ray = [960 + 960 * m.nose.x, 540 + 540 * m.nose.y]
  save()
  g.shadowColor = '#061524'
  g.shadowBlur = 6
  if (!m.nose.behind && Math.hypot(center[0] - ray[0], center[1] - ray[1]) > 66) {
    line(...center, ...ray, color(sea, 0.79), 2, [5, 9])
  }
  circ(960, 540, 15, '#0c1b23af')
  circ(960, 540, 3, white)
  for (const [x, y] of [
    [0, 1],
    [1, 0],
    [-1, 0],
    [0, -1],
  ])
    line(960 + 12 * x, 540 + 12 * y, 960 + 26 * x, 540 + 26 * y, white, 3)
  if (!m.nose.behind && Math.abs(m.nose.x) < 0.94 && Math.abs(m.nose.y) < 0.71) {
    g.translate(...ray)
    g.rotate(m.roll)
    path(
      [
        [-63, 0],
        [-37, 0],
        [-27, 9],
      ],
      sea,
      4,
    )
    path(
      [
        [27, 9],
        [37, 0],
        [63, 0],
      ],
      sea,
      4,
    )
    line(0, 30, 0, 44, sea, 4)
  }
  back()
  filled(
    0,
    690,
    1920,
    390,
    gradient(0, 690, 0, 1080, [
      [0, '#05111d00'],
      [0.57, '#061321cd'],
      [1, '#050f19ed'],
    ]),
  )
  const active = s.position
    ? '制动与位置保持'
    : s.locked
      ? '姿态保持，视野自由'
      : s.pressed.has('boost')
        ? '本体坐标系加速'
        : '机身跟随准星'
  tag(active, 76, 806, sea)
  num(format(p.velocity.length(), 1) + ' m/s', 76, 893, 65, white)
  for (const [i, [label, value, col]] of [
    ['角速率', format(p.w.length() / rad, 1) + '°/s', pale],
    [
      s.position ? '距锁定点' : '距航环',
      format(s.position ? p.xyz.distanceTo(s.position) : m.distance, 1) + ' m',
      gold,
    ],
  ].entries()) {
    const y = 819 + i * 75
    txt(label, 1445, y, 29, grey, 500)
    mono(value, 1841, y, 34, col, 'right', 700)
  }
  const left = [
    ['W', s.pressed.has('forward')],
    ['Shift', s.pressed.has('boost')],
    ['F', s.locked],
    ['C', !!s.position],
    ['H', s.seconds >= 18.3],
  ]
  for (const [i, [key, lit]] of left.entries()) {
    const x = 603 + i * 145,
      y = 856
    const c = lit ? (key === 'H' ? gold : sea) : grey
    filled(x, y - 41, 123, 82, lit ? c : color(black, 0.74))
    line(x, y + 39, x + 123, y + 39, c, 2)
    mono(key, x + 61, y, 32, lit ? black : white, 'center', 600)
  }
  txt(
    '前进             加速              稳姿              定位              改键',
    953,
    934,
    23,
    pale,
    500,
    'center',
    695,
  )
}
export async function play(c, t, frame) {
  const z = await ready(c)
  if (!run || run.frames >= (frame + 1) * 4) {
    run = new Sortie(model)
    peak = 0
  }
  while (run.frames < (frame + 1) * 4) {
    demonstrate(run)
    if (run.position) peak = Math.max(peak, run.pilot.xyz.distanceTo(run.position))
  }
  const meta = world.draw(run)
  if (world.gl.getContext().isContextLost()) throw Error('Orbit view failed')
  g.drawImage(world.gl.domElement, 0, 0)
  hud(run.pilot, run, meta)
  filled(
    0,
    0,
    1920,
    144,
    gradient(0, 0, 0, 144, [
      [0, '#041524b5'],
      [1, '#05111d00'],
    ]),
  )
  header(c, '网页同一模型   /   120 Hz   /   ' + stamp(run.seconds))
  if (frame === c.frames - 1) {
    const p = run.pilot
    if (run.gate !== 1 || Math.abs(peak - z.peak_m) > 1e-6 || p.xyz.distanceTo(run.position) > 0.05)
      throw Error('Changed position hold or gate')
    for (const [i, agent] of run.flights.entries()) {
      const now = capture(agent)
      for (const label of ['xyz_m', 'xyzw', 'w_rad_s', 'q_rad', 'v_m_s']) {
        if (
          now[label].some(
            (v, j) => !Number.isFinite(v) || Math.abs(v - z.finish[i][label][j]) > 1e-6,
          )
        )
          throw Error('Unexpected final ' + label)
      }
    }
  }
}
