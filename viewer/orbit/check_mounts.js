// Called from Playwright on an instrumented build only. Use GLTFLoader's
// actual skinned vertices, and the actual local matrix of each rendered plume.
async function inspectMounts(key) {
  const f = window.flightTest
  await f.load(key)
  const { s, view } = f,
    src = s.src
  const out = []
  const check = (phase) => {
    const p = s.pilot,
      c = p.chain,
      e = p.manifold,
      ports = e.ports
    view.draw(s)
    const pose = new Map(
      src.shell.frames.slice(0, c.base.bodyMass.length).map((link, i) => {
        let b = c.parts[i]
        return [link, view.skin.group.matrix.clone().compose(b.p, b.R, b.p.clone().setScalar(1))]
      }),
    )
    const data = src.visual.latest
    const marks = ports.map((port) => {
      const m = data.marks.find((t) => t.name === port.name)
      const q = c.parts[port.link].R
      return { p: port, m, holder: { position: port.seat, quaternion: q }, flange: port.flange }
    })
    const hands = { l: { visible: true }, r: { visible: true } }
    const residual = Object.fromEntries(
      marks.map((a) => [a.p.name, view.skin.check([a], pose, hands).peak]),
    )
    const report = view.skin.check(marks, pose, hands)
    let plume = 0,
      on = 0
    for (let i = 0; i < ports.length; i++) {
      const jet = view.exhaust.jets[i],
        port = ports[i]
      if (jet.visible !== !!port.force || jet.name !== port.name) throw Error('Flame mismatch')
      if (!jet.visible) continue
      on++
      plume = Math.max(
        plume,
        port.at.clone().setFromMatrixPosition(jet.matrix).distanceTo(port.at),
        port.f.clone().setFromMatrixColumn(jet.matrix, 2).normalize().add(port.f).length(),
      )
    }
    const axes = ports.filter((x) => x.drive === 'bell').map((x) => x.servo.toArray())
    let mount = 0
    if (c.kit)
      for (const [name, object] of view.equipment.art) {
        const origin = c.com.clone().setFromMatrixPosition(object.matrix)
        if (name === 'shield' && c.loose) {
          const expected = c.loose.x
          mount = Math.max(
            mount,
            origin.applyMatrix4(view.skin.group.parent.matrixWorld).distanceTo(expected),
          )
        } else mount = Math.max(mount, origin.distanceTo(c.items.get(name).p))
      }
    let shoulder = null,
      grab = null
    if (c.kit?.transfer) {
      const point = c.wristCenter
        .clone()
        .fromArray(c.kit.anchor_m)
        .sub(c.wristCenter)
        .applyQuaternion(c.wristFrame.R)
        .add(c.wristFrame.p)
      for (const [name, obj] of c.items)
        if (name !== 'shield' && !obj.stowed) {
          if (grab) throw Error('Both weapons in one hand')
          const at = point.clone().setFromMatrixPosition(view.equipment.art.get(name).matrix)
          grab = { name, error: at.distanceTo(point) }
        }
    }
    if (c.shouldered) {
      // The GLB indices were measured on the original hand weapon. Sample
      // the rendered triangles, including the file's own local transforms.
      const g = view.equipment.art.get('launcher'),
        item = c.kit.items.launcher
      const hull = view.skin.group.parent.matrixWorld.clone().invert()
      const origin = c.com.clone().setFromMatrixPosition(g.matrix)
      let count = 0
      shoulder = {}
      g.traverse((mesh) => {
        if (!mesh.isMesh) return
        const end = count + mesh.geometry.getAttribute('position').count
        for (const [mark, i] of Object.entries(item.markers)) {
          if (i < count || i >= end) continue
          const vertex = mesh
            .getVertexPosition(i - count, origin.clone())
            .applyMatrix4(mesh.matrixWorld)
            .applyMatrix4(hull)
            .sub(origin)
          shoulder[mark] = vertex.toArray()
          mount = Math.max(mount, vertex.distanceTo(origin.clone().fromArray(item.landmarks[i])))
        }
        count = end
      })
    }
    out.push({
      phase,
      mount,
      residual,
      peak: report.peak,
      n: report.count,
      grip: report.gripError,
      plume,
      on,
      axes,
      bell_N: ports.filter((x) => x.drive === 'bell').map((x) => x.force),
      bell_load: ports.filter((x) => x.drive === 'bell').map((x) => x.force / x.cap),
      shoulder,
      grab,
    })
  }
  check('cold')
  s.press('forward')
  for (const n of [26, 70, 185]) {
    f.step(n)
    check('burn' + n)
  }
  s.gaze(0.41, -0.21)
  s.press('rollRight')
  for (const n of [75, 100, 127]) {
    f.step(n)
    check('roll' + n)
  }
  // A moment-free cruise from rest may use only the sole banks.
  // Check two-axis vectoring while the main outlets are really firing.
  for (const direction of ['forward', 'left', 'up']) {
    s.reset()
    s.press(direction)
    s.press('boost')
    for (const tick of [27, 633]) {
      f.step(tick)
      check(direction + tick)
    }
  }
  if (s.pilot.chain.kit) {
    // Sample the first live over-rated gimballed firing. Use the actual
    // valve and two-axis deflection, not a canned animation time.
    s.reset()
    s.press('boost')
    s.press('up')
    if (key === 'zaku') s.press('forward')
    for (let i = 0; i < 720; i++) {
      f.step(1)
      if (
        s.pilot.manifold.ports.some(
          (port) =>
            port.drive === 'bell' &&
            port.force > port.cap &&
            Math.min(Math.abs(port.servo.x), Math.abs(port.servo.y)) > 0.001,
        )
      ) {
        check('peak')
        break
      }
    }
    s.reset()
    for (const phase of ['weapon', 'return']) {
      const from = s.pilot.chain.hand
      s.press('weapon')
      s.release('weapon')
      let n = 0
      while (s.pilot.chain.change && n++ < 44) {
        f.step(48)
        if (s.pilot.chain.change) check(phase + '-' + n)
      }
      if (s.pilot.chain.change || s.pilot.chain.hand === from) throw Error('Failed weapon change')
      f.step(200)
      check(phase)
    }
    if (s.pilot.chain.shield) {
      s.press('shield')
      f.step(250)
      if (!s.pilot.chain.loose) throw Error('Shield not released')
      check('release')
    }
  }
  return out
}
