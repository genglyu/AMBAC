// Side-by-side recordings from two live, independent pilots. The
// summary is only a label; no samples from it drive either machine.
async function comparisonScene(cfg) {
  const f = window.flightTest
  await f.load(cfg.key)
  await new Promise(requestAnimationFrame)
  const s = f.s,
    v = f.view
  const reset = () => s.reset(true, false, cfg.axis, cfg.angle, cfg.window)
  const clock = () => {
    while (!s.testDone) s.tick()
  }
  reset()
  clock()
  const expected = s.comparison()
  const pilots = () => [s.flights[0], s.shadows[0].other, s.shadows[1].other, s.flights[1]]
  const ids = [cfg.left, cfg.right]
  const labels = ['协同  /  综合权衡', '协同  /  Shift', '纯 AMBAC', '仅喷口']
  const colors = ['#79efdd', '#ffc373', '#9ebdff', '#ffac84']
  const results = ids.map((i) => expected[i])
  if (!results.every((r) => r.settled_s > 0)) throw Error('An illustrated comparison must finish')
  const endAt = Math.max(...results.map((x) => x.settled_s))
  const fps = 30
  const start = 1.4,
    after = 3.2
  const frames = Math.ceil((start + endAt / cfg.speed + after) * fps)
  reset()
  const scene = document.createElement('canvas')
  scene.width = 1920
  scene.height = 1080
  const g = scene.getContext('2d', { alpha: false })
  const card = '#091623',
    paper = '#f4f7fc',
    muted = '#b2c6d9',
    stroke = '#2b4558'
  const text = (s, x, y, size = 24, color = paper, w = 500, align = 'left', numbers = false) => {
    g.fillStyle = color
    g.textAlign = align
    g.font =
      w +
      ' ' +
      size +
      'px ' +
      (numbers ? '"DejaVu Sans Mono",' : '') +
      '"Noto Sans CJK SC", sans-serif'
    g.fillText(s, x, y)
  }
  const rect = (x, y, w, h, color) => {
    g.fillStyle = color
    g.fillRect(x, y, w, h)
  }
  const line = (x, y, x2, y2, color, w = 1) => {
    g.beginPath()
    g.strokeStyle = color
    g.lineWidth = w
    g.moveTo(x, y)
    g.lineTo(x2, y2)
    g.stroke()
  }
  const clamp = (x) => Math.min(1, Math.max(0, x))
  const smooth = (x) => clamp(x) ** 2 * (3 - 2 * clamp(x))
  const fixed = (x, d = 2) => x.toFixed(d)
  const sectionH = 690,
    sectionW = 958
  v.gl.setPixelRatio(1)
  v.gl.setSize(sectionW * cfg.resolution, sectionH * cfg.resolution, false)
  v.camera.aspect = sectionW / sectionH
  v.camera.updateProjectionMatrix()
  v.zoom = cfg.zoom
  const lens = s.camera.clone(),
    adjust = lens.clone(),
    vec = s.pilot.xyz.clone()
  let prior = -1
  function draw(frame) {
    if (frame < prior) throw Error('unsorted timeline')
    prior = frame
    const t = frame / fps
    const u = Math.max(0, t - start)
    const target = Math.min(cfg.window * 120, Math.round(u * 120 * cfg.speed))
    while (s.frames < target) s.tick()
    const elapsed = s.frames / 120
    const motion = smooth(frame / frames)
    lens
      .setFromAxisAngle(vec.set(0, 0, 1), cfg.yaw + cfg.pan * motion)
      .multiply(adjust.setFromAxisAngle(vec.set(0, 1, 0), cfg.pitch))
    rect(0, 0, 1920, 1080, card)
    g.save()
    g.translate(70, 59)
    g.rotate(-0.61)
    g.beginPath()
    g.strokeStyle = '#ffb657'
    g.lineWidth = 4
    g.ellipse(0, 0, 33, 14, 0, 0, 2 * Math.PI)
    g.stroke()
    g.beginPath()
    g.ellipse(0, 0, 21, 21, 0, 0, 2 * Math.PI)
    g.stroke()
    g.beginPath()
    g.fillStyle = '#ffb657'
    g.arc(26, -8, 6, 0, 2 * Math.PI)
    g.fill()
    g.restore()
    text('AMBAC', 121, 70, 36, paper, 800)
    line(291, 32, 291, 83, stroke, 2)
    text(cfg.name + '   /   ' + cfg.detail, 330, 74, 42, paper, 700)
    text('0' + cfg.number + '   /   05', 1870, 48, 26, '#9ec0dc', 600, 'right', true)
    text(cfg.speed + '×  回放    ·    120 Hz 动力学', 1870, 85, 21, muted, 400, 'right')
    const actors = pilots()
    for (const [j, index] of ids.entries()) {
      const p = actors[index],
        a = colors[index],
        r = expected[index]
      const x = j * 962
      const delta = p.deviation.read()
      v.draw({ src: s.src, gate: 0, position: null, pilot: p, free: true, camera: lens })
      g.drawImage(v.gl.domElement, x, 114, sectionW, sectionH)
      const fade = g.createLinearGradient(0, 114, 0, 804)
      fade.addColorStop(0, '#04101cef')
      fade.addColorStop(0.19, '#06111f25')
      fade.addColorStop(0.68, '#07172800')
      fade.addColorStop(1, '#061320f5')
      rect(x, 114, sectionW, sectionH, fade)
      rect(x, 111, sectionW, 4, a)
      text(labels[index], x + 46, 172, 34, a, 700)
      const status =
        elapsed >= r.settled_s + 0.5
          ? fixed(r.settled_s, 3) + ' s  停稳'
          : elapsed <= 0
            ? '静止初态'
            : p.manifold.total > 1
              ? p.dq.some((z) => Math.abs(z) > 1e-5)
                ? '摆肢 + 喷射'
                : '喷射'
              : p.dq.some((z) => Math.abs(z) > 1e-5)
                ? '摆动肢体'
                : p.w.length() > 0.00873
                  ? '惯性旋转'
                  : p.pulse?.plan || p.strokes.search
                    ? '推演中'
                    : '保持观测'
      text(status, x + 914, 172, 28, paper, 600, 'right')
      for (const [at, num, title, unit] of [
        [44, fixed((p.turnError * 180) / Math.PI, 2), '姿态角差', '°'],
        [262, fixed((p.w.length() * 180) / Math.PI, 2), '角速率', '°/s'],
        [486, fixed(p.power.positiveJ / 1000, 0), '关节正功', 'kJ'],
        [720, fixed(p.impulse / p.src.propellant.effective_m_s, 3), '等效推进剂', 'kg'],
      ]) {
        text(title + '  ' + unit, x + at, 855, 24, muted)
        text(num, x + at, 916, 42, paper, 600, 'left', true)
      }
      // Both panels show lengths against the same physical limits.
      const b = x + 45
      text('附加位移', b, 744, 22, muted)
      const displacement = delta ? Math.hypot(...delta.extra_m) : 0
      rect(b + 113, 731, 220, 7, stroke)
      rect(b + 113, 731, 220 * clamp(displacement / 0.5), 7, a)
      text(fixed(displacement, 3) + ' m', b + 350, 744, 22, paper, 500, 'left', true)
      text('附加速率', b, 781, 22, muted)
      const speed = delta?.terminal_m_s ?? 0
      rect(b + 113, 768, 220, 7, stroke)
      rect(b + 113, 768, 220 * clamp(speed / 0.3), 7, a)
      line(b + 113 + 220 / 6, 761, b + 113 + 220 / 6, 782, '#ffe09d', 2)
      text(fixed(speed, 3) + ' m/s', b + 350, 781, 22, paper, 500, 'left', true)
      text(
        '总推力  ' + fixed(p.manifold.total / 1000, 1) + ' kN',
        x + 914,
        744,
        22,
        muted,
        500,
        'right',
      )
      text(
        '关节正功率  ' + fixed(p.power.total / 1000, 1) + ' kW',
        x + 914,
        781,
        22,
        muted,
        500,
        'right',
      )
    }
    rect(0, 948, 1920, 4, stroke)
    rect(0, 948, 1920 * clamp(elapsed / endAt), 4, '#6ed8d5')
    text(fixed(elapsed, 2) + ' s', 44, 1029, 35, '#a0e7f0', 650, 'left', true)
    const final = elapsed >= endAt + 0.5
    text(final ? cfg.result : cfg.note, 260, 1028, 30, final ? '#ffcf83' : paper, 500)
    return scene.toDataURL('image/jpeg', 0.974).split(',')[1]
  }
  window.captureComparison = draw
  window.comparisonLog = () => {
    clock()
    if (JSON.stringify(s.comparison()) !== JSON.stringify(expected)) throw Error('run diverged')
    return s.report()
  }
  return { expected, frames }
}
