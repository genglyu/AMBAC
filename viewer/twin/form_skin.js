// Original engineering shells. Shape, panel lines, joints and colour have no
// effect on the free-base plant. Geometry is static in each physical link.
import * as T from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';

const X = [1, 0, 0],
  Y = [0, 1, 0],
  Z = [0, 0, 1],
  V = (a) => new T.Vector3(...a),
  tau = 2 * Math.PI;
const swatches = {
  ceramic: [0xe1e5df, 0.25, 0.43],
  stone: [0x93a7b4, 0.48, 0.42],
  navy: [0x204862, 0.38, 0.38],
  black: [0x172c3d, 0.65, 0.38],
  steel: [0x607685, 0.76, 0.35],
  silver: [0xc4d5df, 0.7, 0.31],
  copper: [0xbd7745, 0.66, 0.33],
  orange: [0xf49433, 0.3, 0.45],
  amber: [0xffca57, 0.26, 0.45],
  sea: [0x168b92, 0.36, 0.34],
  violet: [0x54558a, 0.36, 0.37],
  ink: [0x0b1a26, 0.36, 0.43],
  optic: [0x0387ae, 0.42, 0.2, 0x006b95],
  neon: [0x9bfbf9, 0.1, 0.25, 0x5dcbd3],
};
const material = {};
function shell(root) {
  const chunks = {};
  const put = (geo, color, p, a = Y, s = null) => {
    if (s) geo.scale(...s);
    geo.applyQuaternion(new T.Quaternion().setFromUnitVectors(V(Y), V(a).normalize()));
    geo.translate(...p);
    (chunks[color] ??= []).push(geo.index ? geo.toNonIndexed() : geo);
  };
  const box = (p, size, color, r = 0.06) => put(new RoundedBoxGeometry(...size, 1, r), color, p);
  const tube = (p, a, r, h, c, r2 = r, n = 20) => put(new T.CylinderGeometry(r, r2, h, n), c, p, a);
  const torus = (p, a, r, t, c) => put(new T.TorusGeometry(r, t, 7, 36).rotateX(-Math.PI / 2), c, p, a);
  const ball = (p, s, c) => put(new T.SphereGeometry(1, 36, 24), c, p, Y, s);
  const rod = (start, end, r, c) => {
    const d = V(end).sub(V(start)),
      mid = V(start).addScaledVector(d, 0.5);
    tube(mid.toArray(), d.normalize().toArray(), r, V(end).distanceTo(V(start)), c, r, 12);
  };
  const finish = () => {
    for (const [name, list] of Object.entries(chunks)) {
      const [color, metalness, roughness, emissive = 0] = swatches[name];
      const mat = (material[name] ??= new T.MeshStandardMaterial({
        color,
        metalness,
        roughness,
        emissive,
      }));
      const mesh = new T.Mesh(mergeGeometries(list), mat);
      mesh.name = name;
      root.add(mesh);
      for (const g of list) g.dispose();
    }
  };
  return { box, tube, torus, ball, rod, finish };
}

function roundHull(s) {
  const { box, tube, torus, ball, rod } = s;
  ball([0, 0, 0], [3.43, 3.43, 3.38], 'ceramic');
  for (const z of [-1.64, 1.64]) torus([0, 0, z], Z, 2.96, 0.1, 'stone');
  for (const z of [-0.54, 0.54]) torus([0, 0, z], Z, 3.38, 0.065, 'black');
  tube([0, 0, 0], Z, 3.46, 0.92, 'sea', 3.46, 52);
  // Short-range inspection optics and a split protective rim.
  tube([3.2, 0, 0.22], X, 1.52, 0.6, 'black', 1.76, 16);
  torus([3.51, 0, 0.22], X, 1.42, 0.14, 'copper');
  tube([3.54, 0, 0.22], X, 1.26, 0.17, 'steel', 1.32);
  ball([3.62, 0, 0.22], [0.36, 1.17, 1.17], 'optic');
  for (let i = 0; i < 12; i++)
    tube(
      [3.62, 1.43 * Math.cos((i * tau) / 12), 0.22 + 1.43 * Math.sin((i * tau) / 12)],
      X,
      0.061,
      0.11,
      'silver',
    );
  tube([0, 0, 3.16], Z, 1.04, 0.65, 'black');
  box([0, 0, 3.98], [3.92, 1.54, 1.14], 'stone', 0.2);
  box([0.4, 0, 4.58], [2.45, 1.26, 0.34], 'ceramic');
  box([2.01, 0, 4.06], [0.24, 1.25, 0.7], 'black');
  for (const sign of [-1, 1]) {
    const y = sign * 2.2;
    box([-1.94, y, -0.66], [1.15, 1.55, 3.24], 'steel', 0.14);
    tube([-3.2, y, -0.85], Z, 0.7, 3.94, 'stone', 0.84);
    for (const z of [0.9, -1.9, -2.88]) tube([-3.2, y, z], Z, 0.875, 0.27, 'black');
    tube([-3.22, y, -3.17], Z, 0.58, 0.72, 'steel', 0.78);
    box([-0.5, sign * 3.46, 0], [1.98, 0.25, 1.38], 'navy', 0.12);
    for (let i = 0; i < 4; i++) box([-0.99 + i * 0.36, sign * 3.65, 0], [0.13, 0.15, 0.99], 'stone');
    rod([0.7, sign * 1.52, -2.16], [1.8, sign * 2.65, -3.95], 0.37, 'steel');
    rod([0.08, sign * 2.12, -2.02], [1.8, sign * 2.65, -3.95], 0.11, 'copper');
    tube([1.8, sign * 2.65, -3.93], Y, 0.51, 0.75, 'black');
    box([2.16, sign * 1.32, 2.08], [0.29, 0.85, 0.22], 'orange');
    tube([2.16, sign * 0.33, 4.05], X, 0.22, 0.18, 'optic');
    rod([-1.8, sign * 0.68, 4.46], [-1.98, sign * 0.69, 5.3], 0.042, 'steel');
  }
  tube([0, 0, -3.19], Z, 2.94, 0.77, 'black', 3.05, 24);
}

function heavyHull(s) {
  const { box, tube, torus, ball, rod } = s;
  // A broad, segmented conical service module with a sensor turret.
  tube([0, 0, -4.55], Z, 4.05, 7.5, 'navy', 6.08, 16);
  for (let i = 0; i < 16; i++) {
    const a = ((i + 0.5) * tau) / 16,
      radial = [Math.cos(a), Math.sin(a)];
    const p = (r, z) => [r * radial[0], r * radial[1], z];
    rod(p(4.08, -1.04), p(6.06, -8.08), 0.107, 'steel');
    if (i % 2) {
      rod(p(4.24, -1.43), p(5.24, -4.98), 0.15, 'stone');
      rod(p(5.34, -5.2), p(5.68, -6.3), 0.11, 'orange');
    }
  }
  for (const [z, r, c] of [
    [-1.14, 4.08, 'steel'],
    [-6.6, 5.65, 'black'],
    [-7.07, 5.74, 'copper'],
    [-8.22, 6.06, 'steel'],
  ])
    torus([0, 0, z], Z, r, 0.155, c);
  tube([0, 0, -8.44], Z, 5.96, 0.39, 'ink', 5.81, 16);
  tube([0, 0, -0.56], Z, 3.81, 1.64, 'black');
  for (const z of [-0.87, -0.38, 0.11]) torus([0, 0, z], Z, 3.78, 0.13, 'silver');
  box([0, 0, 3.38], [6.44, 7.29, 5.68], 'violet', 0.65);
  box([2.96, 0, 3.85], [1.03, 5.16, 3.88], 'navy', 0.24);
  box([3.43, 0, 3.91], [0.32, 2.05, 2.8], 'black');
  for (let i = 0; i < 5; i++) box([3.68, 0, 2.93 + 0.47 * i], [0.26, 1.72, 0.22], 'silver');
  tube([0, 0, 6.35], Z, 1.81, 0.78, 'steel');
  box([0, 0, 7.47], [3.35, 3.3, 1.68], 'stone', 0.35);
  box([1.64, 0, 7.56], [0.45, 2.46, 0.97], 'ink', 0.11);
  for (const sign of [-1, 1]) {
    tube([1.89, sign * 0.58, 7.57], X, 0.3, 0.22, 'optic');
    tube([0, sign * 4.45, 4.53], Y, 1.25, 3.5, 'black');
    box([0, sign * 4.63, 5.12], [4.85, 2.42, 3.48], 'navy', 0.36);
    box([0, sign * 4.71, 6.94], [3.81, 1.95, 0.35], 'stone');
    for (let j = 0; j < 4; j++) box([2.48, sign * 4.64, 4.35 + j * 0.45], [0.19, 1.61, 0.22], 'copper');
    ball([0, sign * 6.5, 4.53], [1.21, 1.21, 1.21], 'steel');
    box([2.86, sign * 2.68, 1.92], [0.95, 1.43, 2.24], 'stone', 0.17);
    box([-0.5, sign * 2.76, 6.62], [1.7, 0.91, 1.1], 'black');
    rod([-0.5, sign * 2.76, 6.88], [-0.5, sign * 2.76, 8.54], 0.07, 'silver');
  }
}

function drumHull(s) {
  const { tube, box, rod, torus } = s;
  box([0, 0, 0], [5.85, 5.82, 6.72], 'stone', 0.46);
  box([-2.24, 0, 0], [1.91, 6.14, 7.39], 'navy', 0.35);
  for (const sign of [-1, 1]) {
    const d = sign * 2.42;
    box([0.72, d, 0], [4.22, 0.63, 7.48], 'orange', 0.14);
    for (const z of [-2.72, 2.72]) box([0.98, d, z], [4.23, 0.75, 0.43], 'steel');
    tube([0, sign * 3.4, 0], Y, 1.4, 2.36, 'black');
    tube([0, sign * 3.55, 0], Y, 1.49, 0.29, 'copper');
    for (let j = 0; j < 5; j++) box([3, d * 0.71, 1.92 - j * 0.91], [0.32, 0.47, 0.4], 'steel');
    rod([-1.56, d, 3.1], [0.86, d, 3.84], 0.11, 'silver');
  }
  tube([2.85, 0, 0.72], X, 1.45, 0.9, 'black', 1.78, 8);
  tube([3.36, 0, 0.72], X, 1.1, 0.21, 'optic');
  torus([3.49, 0, 0.72], X, 1.14, 0.11, 'silver');
  box([2.93, 0, -1.92], [0.37, 2.31, 1.71], 'navy');
  for (let i = 0; i < 4; i++) box([3.18, 0, -2.42 + i * 0.33], [0.18, 2.08, 0.135], 'stone');
}
function sideDrum(s, sign) {
  const { tube, box, torus } = s;
  tube([0, 0, 0], Y, 2.29, 3.25, 'stone', 2.29, 20);
  for (const o of [-1.43, 1.43]) torus([0, o, 0], Y, 2.25, 0.14, 'orange');
  tube([0, sign * 1.62, 0], Y, 1.78, 0.32, 'navy');
  tube([0, sign * 1.83, 0], Y, 1.01, 0.17, 'steel');
  for (let i = 0; i < 8; i++)
    tube(
      [1.36 * Math.cos((i * tau) / 8), sign * 1.8, 1.36 * Math.sin((i * tau) / 8)],
      Y,
      0.114,
      0.2,
      'silver',
    );
  box([1.92, 0, 0], [1.21, 1.33, 1.38], 'black', 0.16);
  tube([-2.03, 0, 0], X, 1.06, 0.8, 'black', 1.27);
}
function arm(s, key, link, size) {
  const { tube, box, rod } = s;
  const lateral = key === 'oggo',
    fore = link.startsWith('fore'),
    heavy = key === 'zeong';
  const sign = link.endsWith('_l') ? 1 : -1,
    len = lateral ? size[0] : size[2],
    w = size[1],
    p = (d, y = 0, z = 0) => (lateral ? [d, y, z] : [z, y, -d]),
    axis = lateral ? X : Z;
  tube([0, 0, 0], Y, w * 0.68, w * 1.3, 'black');
  tube([0, w * 0.69 * sign, 0], Y, w * 0.44, w * 0.16, 'silver');
  tube([0, w * 0.79 * sign, 0], Y, w * 0.29, w * 0.08, 'copper');
  const inset = len * 0.14;
  rod(p(0), p(len), w * 0.33, 'steel');
  for (const a of [-1, 1])
    rod(p(inset, a * 0.39 * w, w * 0.19), p(len - inset, a * 0.39 * w, w * 0.19), w * 0.077, 'silver');
  const accent = key === 'ball' ? 'sea' : heavy ? 'violet' : 'orange';
  const L = len * (fore ? 0.69 : 0.53),
    W = w * (heavy ? 1.1 : 0.99);
  box(p(0.5 * len), lateral ? [L, W, W] : [W, W, L], fore ? 'ceramic' : accent, w * 0.13);
  tube(p(0.34 * len), axis, w * 0.73, len * 0.08, fore ? accent : 'steel', w * 0.73, 8);
  for (let i = 0; i < 3; i++)
    box(
      p(len * (0.52 + i * 0.093), sign * 0.52 * W),
      lateral ? [0.045 * len, 0.12 * w, 0.66 * w] : [0.66 * w, 0.12 * w, 0.045 * len],
      'steel',
      0.015,
    );
  if (fore) {
    tube(p(len * 0.9), axis, w * 0.56, w * 0.48, 'black');
    for (const a of [-1, 1]) {
      rod(p(len * 0.92, w * a * 0.26), p(len + w * 0.45, w * a * 0.67), 0.145 * w, 'steel');
      rod(p(len + w * 0.45, w * a * 0.67), p(len + w * 0.96, w * a * 0.35), 0.125 * w, 'silver');
    }
  }
}

// Abstract laboratory hardware for the new measured plants. Panels, rings and
// actuator caps are derived from the same local shapes used in the box view.
function instrumentation(rig, link, s) {
  const trunk = link === 'hull',
    boxes = rig.links[link].boxes;
  if (!boxes.length) return;
  const accent = link.startsWith('drum')
    ? 'orange'
    : link.startsWith('fore') || link.startsWith('shin')
      ? 'sea'
      : 'navy';
  for (const [i, b] of boxes.entries()) {
    const [x, y, z] = b.center;
    const [a, w, h] = b.size;
    const edge = Math.min(...b.size);
    if (trunk && rig.key === 'ball' && i === 0) {
      const radius = a * 0.5;
      s.ball(b.center, [radius, radius, radius], 'ceramic');
      s.torus(b.center, Z, radius, 0.085, 'navy');
      s.tube([x + radius * 0.93, y, z], X, 0.96, 0.39, 'stone', 1.21);
      s.torus([x + radius * 1.02, y, z], X, 0.92, 0.12, 'orange');
      s.tube([x + radius * 1.03, y, z], X, 0.84, 0.07, 'optic');
      continue;
    }
    const c = trunk ? ['stone', 'ceramic', 'navy', 'steel'][i % 4] : i ? 'stone' : 'ceramic';
    s.box(b.center, [a * 0.98, w * 0.98, h * 0.98], c, edge * 0.21);
    const pad = Math.min(0.09, edge * 0.08);
    s.box([x + a * 0.482, y, z], [pad, w * 0.61, h * 0.66], accent, pad * 0.48);
    const band = trunk ? 'sea' : 'orange';
    s.box(
      [x + a * 0.485 + pad * 0.51, y, z + h * 0.146],
      [pad * 0.38, w * 0.44, Math.min(h * 0.13, 0.14)],
      band,
      0.018,
    );
    s.box([x - a * 0.48, y, z], [pad, w * 0.62, h * 0.58], 'steel', pad * 0.4);
    for (const d of [-1, 1]) {
      s.box([x, y + d * w * 0.47, z], [a * 0.66, pad, h * 0.51], trunk ? 'navy' : 'stone', pad * 0.4);
    }
  }
  if (!trunk) {
    const r = Math.min(0.68, Math.min(...boxes[0].size) * 0.44);
    s.ball([0, 0, 0], [r * 1.18, r * 1.18, r * 1.18], 'black');
    s.tube([0, 0, 0], Y, r, 2.59 * r, 'steel');
    for (const d of [-1, 1]) s.tube([0, d * 1.31 * r, 0], Y, r * 0.68, 0.07, 'copper');
  }
  // Short inspection mounts connect remote control ports to the closest housing.
  for (const jet of rig.ports.filter((p) => p.link === link)) {
    const end = V(jet.pos);
    let best = Infinity,
      start;
    for (const b of boxes) {
      const r = V(b.size).multiplyScalar(0.435);
      const closest = end.clone().clamp(V(b.center).sub(r), V(b.center).add(r));
      const len = closest.distanceTo(end);
      if (len < best) {
        best = len;
        start = closest;
      }
    }
    if (best > 0.04) {
      s.rod(start.toArray(), jet.pos, jet.group === 'main' ? 0.21 : 0.064, 'steel');
      s.ball(jet.pos, [0.08, 0.08, 0.08], 'black');
    }
  }
}
export function exterior(rig, link, container) {
  const s = shell(container);
  if (rig.profile) {
    instrumentation(rig, link, s);
    s.finish();
    return;
  }
  if (link === 'hull') {
    const grouped = new Map();
    for (const nozzle of rig.ports.filter((p) => p.group === 'rcs')) {
      const octant = nozzle.pos.map(Math.sign).join(',');
      if (!grouped.has(octant)) grouped.set(octant, []);
      grouped.get(octant).push(nozzle.pos);
    }
    for (const pts of grouped.values()) {
      const end = [0, 1, 2].map((j) => pts.reduce((n, p) => n + p[j], 0) / pts.length);
      const foot =
        rig.key === 'ball'
          ? V(end).normalize().multiplyScalar(3.12).toArray()
          : rig.key === 'oggo'
            ? end.map((v) => v * 0.75)
            : [end[0] * 0.59, end[1] * 0.59, end[2] * 0.69];
      s.rod(foot, end, 0.075, 'steel');
      if (rig.key !== 'oggo') {
        s.rod([foot[0] * 0.8, foot[1] * 0.8, foot[2] * 0.48], end, 0.046, 'stone');
      }
      s.ball(end, [0.16, 0.16, 0.16], 'steel');
      for (const point of pts) s.rod(end, point, 0.085, 'stone');
    }
  }
  if (link === 'hull') ({ ball: roundHull, zeong: heavyHull, oggo: drumHull })[rig.key](s);
  if (link.startsWith('drum')) sideDrum(s, link.endsWith('_l') ? 1 : -1);
  if (link.startsWith('upper') || link.startsWith('fore'))
    arm(s, rig.key, link, rig.links[link].boxes[0].size);
  s.finish();
}
