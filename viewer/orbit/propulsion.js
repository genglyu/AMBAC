// Experimental boundary conditions. No asset, surveyed aperture, gimbal
// rate, mass, time step, specific impulse or joint drive is rescaled.
export const thrustScales = Object.freeze([1, 2, 4])
const base = new WeakMap()

export function propulsion(src, scale) {
  if (!thrustScales.includes(scale)) throw Error('未知推力档位')
  const installed = base.get(src) || src
  const rated = { ...installed, thrustScale: scale }
  if (scale !== 1) {
    rated.supply *= scale
    rated.manifold *= scale
    rated.hands = Object.fromEntries(
      Object.entries(installed.hands).map(([name, n]) => [name, n * scale]),
    )
    rated.ports = installed.ports.map((p) => ({ ...p, cap: p.cap * scale }))
  }
  base.set(rated, installed)
  return rated
}
