// Pack a solved trajectory relative to its measured initial rotation.
import recipes from './recipes.json' with { type: 'json' }

export function pack(name, b, R) {
  const { sample, pace, forecast, launch, lateCost, decision, path, servo, forces } = b
  const a = {
    sample,
    pace,
    forecast,
    launch,
    lateCost,
    decision,
    path,
    servo,
    forces,
    terminal: R ? R.clone().invert().multiply(b.terminal).toArray() : b.terminal.toArray(),
    normal: b.normal.toArray(),
  }
  // Refer to existing nominal motions. Only keep values actually
  // changed by fitting, never copy an entire recipe bank.
  for (const [code, seeds] of Object.entries(recipes[name].poses)) {
    const index = seeds.findIndex((x) => x.sample === sample)
    if (index < 0) continue
    for (const key of ['path', 'forces', 'servo']) {
      if (JSON.stringify(seeds[index][key]) === JSON.stringify(a[key])) {
        a.seed = [code, index]
        delete a[key]
      }
    }
    break
  }
  return a
}
