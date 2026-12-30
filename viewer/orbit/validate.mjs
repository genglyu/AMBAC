import { isDeepStrictEqual as equal } from 'node:util'

// The release builder must not silently accept a stale export, an extra
// actuator or a repositioned valve with a legitimate name.
export function checkInstallation(src, rig, hash) {
  const near = (a, b) => Number.isFinite(a) && Number.isFinite(b) && Math.abs(a - b) < 1e-9
  const matches = (a, b) =>
    Array.isArray(a) &&
    Array.isArray(b) &&
    a.length === b.length &&
    a.every((v, i) => near(v, b[i]))
  const ok = (test, what) => {
    if (!test) throw Error('共用测绘构型不匹配 ' + src.name + ' / ' + what)
  }
  ok(
    !src.jets &&
      rig.key === src.name &&
      hash === src.urdfHash &&
      src.installation === rig.installation,
    'URDF',
  )
  ok(
    rig.survey_sha256 === src.survey &&
      rig.glb_sha256 === src.skinHash &&
      rig.source_profile === src.profile,
    '测绘版本',
  )
  ok(
    near(src.supply, rig.budgets.total_N) &&
      near(src.manifold, rig.budgets.rcs_total_N) &&
      equal(src.hands, rig.independent_N) &&
      equal(src.inhibited, rig.inhibited),
    '供给与禁用清单',
  )
  ok(
    rig.ports.length === src.ports.length &&
      rig.ports.length === rig.registration.length &&
      new Set(src.ports.map((p) => p.name)).size === src.ports.length,
    '安装数量',
  )
  for (const [i, p] of src.ports.entries()) {
    const j = rig.ports[i],
      m = rig.registration[i],
      name = j.name
    ok(
      p.name === name &&
        name === m.name &&
        p.mount === j.link &&
        j.link === m.link &&
        p.bone === m.bone &&
        src.shell.frames[p.link] === j.link &&
        src.shell.frames.indexOf(j.link) === p.link &&
        p.source === j.source &&
        p.source.startsWith('GLB') &&
        !Object.hasOwn(rig.inhibited, name),
      name + ' 挂点',
    )
    ok(
      matches(p.offset, j.pos) &&
        matches(p.dir, j.axis) &&
        matches(p.offset, m.local_m) &&
        matches(p.dir, m.axis) &&
        matches(
          p.lip,
          p.offset.map((x, k) => x + (m.exit_extension_m || 0) * p.dir[k]),
        ) &&
        near(p.radius, m.radius_m),
      name + ' 口沿',
    )
    const hand = rig.hand_vectoring[name]
    const feed = hand ? hand.feed : j.group
    ok(p.feed === feed && p.aux === (feed === 'rcs') && p.cap === j.limit, name + ' 限额')
    const mode = hand
      ? 'hand'
      : (src.name === 'zaku' || src.name === 'rx78') && j.group === 'main'
        ? 'bell'
        : src.name === 'zeong'
          ? name.startsWith('chest_')
            ? 'pitch'
            : 'skirt'
          : 'fixed'
    ok(p.drive === mode, name + ' 偏转机构')
    const limits = rig.vectoring[name]
    ok(limits?.drive === mode, name + ' 安装方式')
    for (const field of [
      'speed',
      'cone',
      'pitchMax',
      'pitchMin',
      'sideSlope',
      'sideGain',
      'spread',
    ])
      ok(
        field in limits ? near(p[field], limits[field]) : !Object.hasOwn(p, field),
        name + ' ' + field,
      )
    if (mode === 'bell') ok(matches(p.pivot, m.pivot_m), name + ' 转轴')
    if (hand)
      ok(
        near(hand.rate_deg_s, p.speed) &&
          near(hand.cone_deg, p.cone) &&
          near(hand.spread_deg, p.spread),
        name + ' 独立供给',
      )
  }
}
