// Motion and numbers come from the five qualified flights. This canvas
// contains presentation only and is never installed in the pilot.
async function titles(cfg) {
  const cover = cfg.part === 'cover'
  const c = document.createElement('canvas')
  c.width = 1920
  c.height = 1080
  const ctx = c.getContext('2d', { alpha: false })
  const bg = '#081624',
    bright = '#f1f8ff',
    cool = '#78ede0',
    warm = '#ffc373',
    gray = '#b3cde2'
  const words = (s, x, y, size, color = bright, weight = 500, align = 'left', digits = false) => {
    ctx.fillStyle = color
    ctx.font =
      weight +
      ' ' +
      size +
      'px ' +
      (digits ? '"DejaVu Sans Mono",' : '') +
      '"Noto Sans CJK SC", sans-serif'
    ctx.textAlign = align
    ctx.fillText(s, x, y)
  }
  const fill = (x, y, w, h, color) => {
    ctx.fillStyle = color
    ctx.fillRect(x, y, w, h)
  }
  const band = (a, b) => {
    words('AMBAC', 108, 112, 40, warm, 800)
    fill(298, 74, 2, 44, '#567181')
    words(a, 335, 109, 33, gray)
    words(b, 1806, 108, 28, gray, 500, 'right')
  }
  const f = window.flightTest
  if (cover) {
    await f.load('zaku')
    await new Promise(requestAnimationFrame)
    const v = f.view
    v.gl.setPixelRatio(1)
    v.gl.setSize(1250 * cfg.resolution, 1080 * cfg.resolution, false)
    v.camera.aspect = 1250 / 1080
    v.camera.updateProjectionMatrix()
    v.zoom = 0.78
  }
  const s = f.s,
    v = f.view,
    lens = s.camera.clone(),
    vec = s.pilot.xyz.clone(),
    adjust = lens.clone()
  const ease = (u) => u * u * (3 - 2 * u)
  function draw(i) {
    const progress = ease(i / (cfg.frames - 1))
    fill(0, 0, 1920, 1080, bg)
    if (cover) {
      lens
        .setFromAxisAngle(vec.set(0, 0, 1), 2.33 + progress * 0.79)
        .multiply(adjust.setFromAxisAngle(vec.set(0, 1, 0), -0.14))
      v.draw({ src: s.src, gate: 0, position: null, pilot: s.pilot, free: true, camera: lens })
      ctx.drawImage(v.gl.domElement, 670, 0, 1250, 1080)
      const gradient = ctx.createLinearGradient(670, 0, 1360, 0)
      gradient.addColorStop(0, bg)
      gradient.addColorStop(1, '#08162400')
      fill(670, 0, 690, 1080, gradient)
      band('轨道试飞场    /    五机转姿实验    /    120 Hz', '')
      words('摆肢与喷射', 102, 327, 108, bright, 800)
      words('怎样配合？', 102, 464, 108, cool, 800)
      words('同一机体，从相同初态转向同一目标。', 110, 578, 38)
      words('综合模式比较四项归一化代价', 110, 713, 32, gray)
      let x = 110
      for (const [idx, k] of ['停稳时间', '姿态偏离', '关节正功', '推进剂'].entries()) {
        const w = cfg.weights[idx]
        const tint = ['#78ede0', '#a9c8ff', '#a69dec', '#ffc373'][idx]
        fill(x, 757, 188, 5, tint)
        words(k, x, 811, 29, gray)
        words(Math.round(w * 100) + '%', x, 880, 48, tint, 700, 'left', true)
        x += 218
      }
      words('按住 Shift 后，只比较可行方案的预计用时。', 110, 993, 34, warm, 600)
    } else {
      const { base, fast, beats, works, tries, held } = cfg.summary
      band('同条件对照', '5 台机体    ×    26 个方向    /    转角 30°')
      words('提速需要多少推进剂？', 103, 251, 77, bright, 800)
      for (const [j, entry] of [base, fast].entries()) {
        const x = 1030 + j * 480,
          a = j === 0 ? cool : warm
        words(j === 0 ? '协同   /   综合权衡' : '协同   /   Shift', x, 360, 34, a, 650, 'right')
        for (const [i, [key, dec]] of [
          ['settled_s', 3],
          ['deviation_deg', 2],
          ['work_kJ', 0],
          ['propellant_kg', 3],
          ['loss', 3],
        ].entries()) {
          words(entry[key].toFixed(dec), x, 456 + 85 * i, 46, a, 600, 'right', true)
        }
      }
      for (const [i, k] of [
        '停稳时间     s',
        '最大姿态偏离     °',
        '关节正功     kJ',
        '等效推进剂     kg',
        '综合损失',
      ].entries()) {
        fill(110, 391 + i * 85, 1690, 1, '#30495c')
        words(k, 113, 455 + 85 * i, 35)
      }
      fill(110, 817, 1690, 2, '#466175')
      words(
        '两组各 ' +
          works +
          ' / ' +
          tries +
          ' 项停稳。Shift 快 ' +
          beats.left_lower +
          ' 项，持平 ' +
          beats.equal +
          ' 项，慢 ' +
          beats.right_lower +
          ' 项。',
        111,
        902,
        38,
        bright,
        650,
      )
      words(
        '表中为全组均值。实际同时摆肢和喷射的有 ' +
          held[0] +
          ' 和 ' +
          held[1] +
          ' 项。其余任务均可关阀完成。',
        111,
        978,
        31,
        gray,
      )
    }
    return c.toDataURL('image/jpeg', 0.98).split(',')[1]
  }
  window.captureTitle = draw
}
