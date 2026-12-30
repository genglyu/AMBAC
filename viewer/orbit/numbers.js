// Values fed back into saturated actuators must not depend on how a
// particular browser rounds its transcendental functions. The reductions
// below use powers of two, elementary arithmetic and IEEE square roots.
export function cubeRoot(x) {
  if (x === 0) return 0
  if (!(x > 0 && Number.isFinite(x))) throw Error('无效的功率与惯量比')
  let k = 1
  while (x >= 8) {
    x *= 0.125
    k *= 2
  }
  while (x < 1) {
    x *= 8
    k *= 0.5
  }
  let y = 1 + (x - 1) / 7
  for (let i = 0; i < 6; i++) y = (2 * y + x / (y * y)) / 3
  return k * y
}
export function saturation(x) {
  if (Math.abs(x) > 19) return Math.sign(x)
  let t = x,
    k = 0
  while (Math.abs(t) > 0.25) {
    t *= 0.5
    k++
  }
  // sinh/cosh at small t, then the tanh double-angle identity.
  const s = t * t
  let a = 1,
    b = 1
  for (let j = 7; j >= 1; j--) {
    a = 1 + (s * a) / (2 * j * (2 * j + 1))
    b = 1 + (s * b) / (2 * j * (2 * j - 1))
  }
  t = (t * a) / b
  while (k-- > 0) t = (2 * t) / (1 + t * t)
  return t
}
export function uniformLog(x) {
  if (!(x > 0 && x <= 1)) throw Error('无效的随机采样')
  let k = 0
  while (x < Math.SQRT1_2) {
    x *= 2
    k--
  }
  const y = (x - 1) / (x + 1)
  let sum = 0
  for (let i = 23; i > 0; i -= 2) sum = 1 / i + sum * y * y
  return k * Math.LN2 + 2 * y * sum
}
