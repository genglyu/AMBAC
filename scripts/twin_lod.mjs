// Produce lighter playback/URDF surfaces. No change to the full-resolution GLB.
import { MeshoptSimplifier as M } from 'three/addons/libs/meshopt_simplifier.module.js';
import { readFileSync, writeFileSync } from 'node:fs';
const root = process.argv[2] + '/';
await M.ready;
for (const [id, ratio, err, tex] of JSON.parse(readFileSync(root + 'jobs.json'))) {
  const indices = new Uint32Array(readFileSync(root + id + '.indices').buffer.slice(0));
  const positions = new Float32Array(readFileSync(root + id + '.positions').buffer.slice(0));
  const attrs = new Float32Array(readFileSync(root + id + '.attr').buffer.slice(0));
  const [out, error] = M.simplifyWithAttributes(
    indices,
    positions,
    3,
    attrs,
    5,
    [0.04, 0.04, 0.04, tex, tex],
    null,
    Math.floor((ratio * indices.length) / 3) * 3,
    err,
    ['Permissive', 'Prune'],
  );
  writeFileSync(root + id + '.faces', out);
}
