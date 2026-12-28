// Files are supplied by twin_reference.py. Input is arrays, never executable JS.
import { readFileSync, writeFileSync } from 'node:fs';
import { MeshoptSimplifier as dec } from 'three/addons/libs/meshopt_simplifier.module.js';
await dec.ready;
const [input, output] = process.argv.slice(2);
const parts = JSON.parse(readFileSync(input, 'utf8'));
const solved = parts.map(({ xyz, faces, locked, ratio, tolerance }) => {
  const positions = Float32Array.from(xyz);
  const indices = Uint32Array.from(faces);
  const target = Math.max(12, Math.floor((indices.length / 3) * ratio)) * 3;
  if (indices.length < 72 || indices.length <= target) return { faces, error: 0 };
  const [compact, error] = dec.simplifyWithAttributes(
    indices,
    positions,
    3,
    new Float32Array(),
    0,
    [],
    Uint8Array.from(locked),
    target,
    tolerance,
    ['ErrorAbsolute', 'LockBorder'],
  );
  return { faces: Array.from(compact), error };
});
writeFileSync(output, JSON.stringify(solved));
