// Independent service pod. Every component is in its parent link's SI frame.
// The short and long booms use the two experimental joint trees. They are
// alternative installations, not keyframes of an invented unfolding motion.
const X = [1, 0, 0],
  Y = [0, 1, 0],
  Z = [0, 0, 1];
const sides = [-1, 1];

function cabin(k) {
  const { block, tube, bar, ring, dock, hose, truss } = k;
  // Twelve-sided pressure shell, with a structural sill below the cabin.
  tube([-0.18, 0, 0.69], X, 2.88, 7.54, 'ocean', 2.88, 12, Math.PI / 12);
  tube([3.67, 0, 0.69], X, 2.17, 0.72, 'enamel', 2.85, 12, Math.PI / 12);
  tube([-3.97, 0, 0.69], X, 2.83, 0.74, 'nickel', 2.37, 12, Math.PI / 12);
  for (const x of [-3.68, -1.82, 1.46, 3.29]) {
    tube([x, 0, 0.69], X, 2.964, 0.177, x === 1.46 ? 'ice' : 'carbide', 2.964, 12, Math.PI / 12);
    tube([x + 0.119, 0, 0.69], X, 2.936, 0.058, 'alu', 2.936, 12, Math.PI / 12);
  }
  block([-0.2, 0, -1.79], [7.96, 3.91, 0.76], 'iron', 0.21);
  block([-0.09, 0, -2.154], [6.89, 2.66, 0.132], 'carbide', 0.04);
  for (let j = 0; j < 9; j++) block([-2.91 + 0.728 * j, 0, -2.205], [0.54, 2.28, 0.03], 'nickel');

  // Instrument hatch. The forward handrail defines Xmax = +5.70 m.
  block([4.41, 0, -0.22], [1.72, 2.64, 2.63], 'iron', 0.26);
  tube([5.04, 0, -0.22], X, 1.278, 0.35, 'fog', 1.31, 12, Math.PI / 12);
  dock([5.18, 0, -0.22], X, 1.172);
  for (const d of sides) {
    const y = 1.083 * d;
    bar([5.04, y, -0.66], [5.64, y, -0.66], 0.06, 'brass');
    bar([5.64, y, -0.66], [5.64, y, 0.22], 0.06, 'saffron');
    bar([5.04, y, 0.22], [5.64, y, 0.22], 0.06, 'brass');
    block([4.025, 1.634 * d, 0.27], [0.29, 0.44, 1.88], 'ocean', 0.08);
    block([4.182, 1.634 * d, 0.27], [0.052, 0.275, 1.6], 'carbide');
    for (let j = 0; j < 5; j++)
      block([4.214, 1.634 * d, -0.28 + j * 0.275], [0.04, 0.184, 0.182], j === 4 ? 'lamp' : 'alu');
  }
  block([4.025, 0, 1.862], [0.51, 2.89, 0.72], 'carbide', 0.118);
  block([4.284, 0, 1.89], [0.05, 2.39, 0.46], 'cell');
  for (const y of [-0.904, -0.598, 0.598, 0.904])
    tube([4.342, y, 1.883], X, 0.118, 0.08, 'lamp', 0.118, 12);
  block([4.34, 0, 1.89], [0.075, 0.656, 0.137], 'indicator');

  // Aft thermal service rack and a lower removable equipment pallet.
  tube([-4.305, 0, 0.77], X, 1.875, 0.38, 'iron', 1.738, 12, Math.PI / 12);
  tube([-4.543, 0, 0.77], X, 1.591, 0.218, 'liner', 1.581, 12, Math.PI / 12);
  ring([-4.669, 0, 0.77], X, 1.482, 0.08, 'alu');
  for (let j = -5; j <= 5; j++) {
    const y = 2 * Math.sqrt(1.36 ** 2 - (0.24 * j) ** 2);
    block([-4.69, 0, 0.77 + j * 0.24], [0.085, y, 0.117], 'nickel');
  }
  block([-5.12, 0, -2.49], [1.56, 2.9, 1.42], 'iron', 0.136);
  block([-5.758, 0, -2.411], [0.263, 2.313, 0.95], 'ocean', 0.082);
  for (const d of sides) {
    truss([-3.289, d * 1.21, -1.2], [-5.51, d * 1.21, -2.12], 0.613, Z, 'alu', 3);
    block([-5.1, d * 1.435, -2.42], [0.899, 0.03, 0.829], 'saffron');
    bar([-4.23, d * 1.017, -0.174], [-4.92, d * 1.017, -1.99], 0.118, 'nickel');
    hose(
      [
        [-3.516, d * 1.865, -0.91],
        [-4.34, d * 1.791, -1.21],
        [-5.28, d * 1.67, -1.455],
        [-5.32, d * 1.14, -1.93],
      ],
      0.078,
      'copper',
    );
  }

  // Thermal panels sit on a common roof rail, well clear of the drum axes.
  block([0.1, 0, 3.647], [5.35, 3.58, 0.662], 'iron', 0.139);
  for (const d of sides) {
    const y = d * 0.904;
    block([0.1, y, 4.119], [5.22, 1.645, 0.472], 'enamel', 0.073);
    block([0.1, y, 4.376], [4.901, 1.439, 0.163], 'carbide', 0.044);
    for (let j = 0; j < 7; j++) {
      block([-1.969 + j * 0.689, y, 4.47], [0.616, 1.339, 0.057], 'cell');
      block([-1.969 + j * 0.689, y, 4.505], [0.618, 0.022, 0.024], 'nickel');
    }
    for (const x of [-2.342, 2.542]) block([x, y, 4.466], [0.116, 1.655, 0.268], 'ice', 0.03);
    tube([-0.03, d * 2.73, 0.02], Y, 1.635, 0.683, 'iron', 1.635, 24);
    tube([0, d * 3.02, 0], Y, 1.403, 0.4, 'ocean', 1.403, 24);
    ring([0, d * 3.161, 0], Y, 1.227, 0.058, 'saffron');
    for (const x of [-2.594, 2.359]) {
      block([x, d * 2.734, 0.651], [1.337, 0.478, 2.55], 'enamel', 0.08);
      block([x, d * 2.997, 0.747], [1.1, 0.081, 1.383], 'carbide');
      for (let j = 0; j < 6; j++) block([x, d * 3.063, 0.227 + j * 0.202], [0.876, 0.09, 0.089], 'nickel');
      block([x, d * 2.984, -0.23], [1.05, 0.058, 0.206], 'ice');
    }
    bar([-3.51, d * 2.068, 2.74], [3.19, d * 2.068, 2.74], 0.09, 'alu');
    hose(
      [
        [-3.868, d * 1.839, 1.48],
        [-2.862, d * 1.98, 2.616],
        [-2.397, d * 1.843, 3.008],
        [-2.1, d * 1.482, 3.593],
      ],
      0.094,
      'brass',
    );
  }
}

function drum(k, d) {
  const { block, tube, bar, ring, tank, collar, hose } = k;
  const out = [0, d, 0];
  // Dry swivel with concentric slip rings. Its centre coincides with the
  // simulation's drum-pitch hinge, not with the offset nozzle axis.
  tube([0, -1.9 * d, 0], Y, 0.876, 2.8, 'nickel', 0.876, 20);
  for (const [a, r, w, c] of [
    [2.91, 1.203, 0.21, 'carbide'],
    [2.712, 1.123, 0.138, 'alu'],
    [2.21, 1.067, 0.179, 'ice'],
    [1.626, 1.121, 0.163, 'brass'],
    [1.308, 1.249, 0.297, 'iron'],
  ])
    tube([0, -d * a, 0], Y, r, w, c, r, 24);
  for (let j = 0; j < 8; j++) {
    const a = (j * Math.PI) / 4;
    const x = 1.012 * Math.cos(a),
      z = 1.012 * Math.sin(a);
    bar([x, -2.82 * d, z], [x, -1.31 * d, z], 0.066, 'alu');
  }
  block([-0.36, 0, 0], [7.73, 1.664, 2.178], 'iron', 0.3);
  // The two longitudinal pressure tanks make the turn of each nacelle
  // apparent even in broadside views where its centre is stationary.
  for (const h of sides) {
    tank([-0.278, 0, h * 1.292], X, 0.786, 7.783, h > 0 ? 'enamel' : 'fog');
    for (const x of [-3.023, -1.476, 1.411, 2.831])
      tube([x, 0, h * 1.292], X, 0.848, 0.218, x < 0 ? 'ocean' : 'ice');
    block([-2.14, 0.754 * d, h * 1.283], [1.211, 0.167, 1.075], 'ocean', 0.062);
    for (let i = 0; i < 4; i++)
      block([-2.528 + i * 0.262, 0.842 * d, h * 1.283], [0.158, 0.066, 0.727], 'cell');
    bar([-3.724, 0, 0.631 * h], [-3.288, 0, 1.46 * h], 0.253, 'nickel');
    hose(
      [
        [-3.82, 0.51 * d, 0.188 * h],
        [-3.63, 0.656 * d, 0.863 * h],
        [-3.29, 0.641 * d, 1.398 * h],
        [-2.96, 0.462 * d, 1.411 * h],
      ],
      0.075,
      'copper',
    );
  }
  tube([-0.068, 0.364 * d, 0], Y, 1.708, 0.952, 'ocean', 1.708, 18);
  tube([0, 0.802 * d, 0], Y, 1.548, 0.168, 'carbide', 1.548, 24);
  ring([0, 0.891 * d, 0], Y, 1.417, 0.079, 'ice', 32);
  collar([0, 0.392 * d, 0], out, 1.116, 'flame');
  // The thin front and rear indexing shoes are flush with the 14.7 m span.
  for (const s of sides) {
    block([s * 1.45, 0.917 * d, 0], [0.49, 0.266, 0.603], 'enamel', 0.043);
    block([s * 1.455, 0.981 * d, 0], [0.185, 0.134, 0.612], 'saffron');
  }
  for (let i = 0; i < 16; i++) {
    const a = ((i + 0.5) * Math.PI) / 8;
    tube(
      [1.229 * Math.cos(a), 0.908 * d, 1.229 * Math.sin(a)],
      Y,
      0.057,
      0.063,
      i % 4 === 0 ? 'indicator' : 'alu',
      0.057,
      8,
    );
  }
  block([2.54, 0.809 * d, 0], [1.693, 0.246, 1.323], 'ice', 0.114);
  block([2.54, 0.934 * d, 0], [1.281, 0.08, 0.919], 'liner');
  for (let j = 0; j < 6; j++) block([2.056 + j * 0.19, 0.977 * d, 0], [0.083, 0.087, 0.736], 'nickel');
  block([3.349, 0, 0], [0.65, 1.685, 1.921], 'ocean', 0.167);
  block([3.683, 0, 0.087], [0.139, 1.258, 1.31], 'carbide', 0.065);
  for (const y of [-0.31, 0.31]) block([3.759, y, 0.09], [0.056, 0.264, 0.82], 'lamp');
  // The bell and gimbal mount are separate. Only the feed manifold lies here.
  tube([-3.717, 0.06 * d, 0], X, 0.829, 0.732, 'iron', 0.814, 20);
  ring([-4.021, 0.06 * d, 0], X, 0.715, 0.075, 'brass');
  // Connect directly down to the spread joint at (3, 0, -2.7).
  block([2.864, 0, -1.62], [1.086, 0.974, 1.453], 'iron', 0.105);
  for (const s of sides) bar([2.189, s * 0.404, -1.248], [2.91, s * 0.404, -2.333], 0.137, 'nickel');
  tube([3, 0, -2.353], Z, 0.421, 0.448, 'carbide', 0.409, 16);
  tube([3, 0, -2.538], Z, 0.386, 0.199, 'saffron', 0.386, 20);
  tube([3, 0, -2.627], Z, 0.251, 0.291, 'alu');
}

function shoulder(k, d, deployed) {
  const { block, tube, bar, collar, truss, hose } = k;
  tube([0, 0, 0], Z, 0.309, 0.344, 'ocean', 0.309, 20);
  tube([0, 0, -0.194], Z, 0.244, 0.08, 'alu');
  tube([0, 0, -0.257], Z, 0.123, 0.063, 'flame');
  if (deployed) {
    // Two installation frames have different elbow origins and base axes.
    truss([0, 0, 0], [0.54, 0, -4], 0.61, X, 'iron', 6);
    bar([0.055, d * 0.163, -0.287], [0.445, d * 0.163, -3.284], 0.123, 'ice');
    bar([0.047, -d * 0.168, -0.113], [0.51, -d * 0.168, -3.684], 0.104, 'nickel');
    for (let j = 0; j < 3; j++)
      block(
        [0.124 + j * 0.151, d * 0.187, -0.902 - j * 1.119],
        [0.565, 0.23, 0.658],
        j === 1 ? 'ocean' : 'enamel',
        0.044,
      );
    hose(
      [
        [0.08, -d * 0.12, -0.23],
        [0.486, -d * 0.24, -1.435],
        [0.602, -d * 0.22, -2.902],
        [0.542, -d * 0.161, -3.952],
      ],
      0.046,
      'copper',
    );
    collar([0.54, d * 0.139, -4], [0, d, 0], 0.382, 'flame');
  } else {
    truss([0, 0, 0], [0, -d * 3.85, 0], 0.452, Z, 'alu', 6);
    block([0, -d * 1.917, 0], [0.352, 3.379, 0.34], 'ocean', 0.049);
    for (const h of sides)
      bar([h * 0.234, -d * 0.225, 0.099], [h * 0.234, -d * 3.637, 0.099], 0.069, 'nickel');
    for (const s of [0.46, 1.726, 3.301])
      block([0, -d * s, 0], [0.561, 0.223, 0.526], s < 1 ? 'ice' : 'enamel', 0.044);
    collar([0, -d * 3.727, 0], [0, -d, 0], 0.293, 'flame');
  }
}

function toolArm(k, d, deployed) {
  const { block, tube, bar, truss, collar, hose } = k;
  tube([0, 0, 0], Y, 0.235, 0.564, 'nickel');
  if (!deployed) {
    // The gripper is folded inward under the central service hatch.
    bar([0, 0, 0], [0.81, -d * 0.98, 0], 0.194, 'ocean');
    block([0.926, -1.05 * d, 0], [1.815, 1.043, 0.589], 'enamel', 0.093);
    block([0.887, -1.05 * d, -0.26], [1.396, 0.871, 0.094], 'iron', 0.041);
    for (let j = 0; j < 4; j++) block([0.533 + j * 0.224, -1.05 * d, -0.314], [0.127, 0.71, 0.038], 'alu');
    for (const s of sides) {
      const y = -d * 1.05 + s * 0.404;
      block([2.092, y, 0], [1.154, 0.235, 0.439], 'carbide', 0.042);
      block([2.331, y, 0], [0.635, 0.257, 0.305], 'ice', 0.036);
      block([2.591, y - s * 0.067, 0], [0.19, 0.329, 0.515], 'saffron', 0.029);
    }
    return;
  }
  // A coaxial tool slide and opposed end jaws. Extended Xmax is 15.00 m.
  block([0.375, 0, -0.184], [1.091, 0.79, 1.158], 'ocean', 0.098);
  block([0.46, 0, -1.6], [0.71, 0.54, 2.296], 'nickel', 0.067);
  block([0.46, 0, -2.555], [1.64, 0.56, 0.69], 'ice', 0.06);
  for (let i = 0; i < 4; i++) block([0.46, 0, -0.99 - i * 0.295], [0.782, 0.549, 0.135], 'carbide', 0.036);
  truss([0.787, 0, 0], [8.35, 0, 0], 1.279, Z, 'alu', 9);
  block([2.238, 0, 0], [3.11, 0.733, 0.998], 'enamel', 0.12);
  block([3.742, 0, 0], [0.39, 0.801, 1.505], 'ice', 0.035);
  for (const h of sides) {
    bar([0.494, 0, h * 0.619], [3.71, 0, h * 0.619], 0.161, 'iron');
    bar([3.84, 0, h * 0.619], [8.655, 0, h * 0.619], 0.124, 'nickel');
    bar([8.41, 0, h * 0.568], [10.93, 0, h * 0.817], 0.133, 'iron');
    block([10.939, 0, h * 0.782], [1.043, 0.53, 0.291], 'ice', 0.048);
    block([11.34, 0, h * 0.677], [0.24, 0.64, 0.474], 'saffron', 0.046);
    block([11.367, 0, h * 0.439], [0.139, 0.572, 0.106], 'liner');
    collar([8.38, d * 0.124, h * 0.533], [0, d, 0], 0.302, 'flame');
  }
  hose(
    [
      [0.718, -0.237 * d, -0.433],
      [0.917, -0.313 * d, -0.794],
      [3.166, -0.269 * d, -0.789],
      [3.815, -0.168 * d, -0.42],
    ],
    0.047,
    'copper',
  );
  block([8.431, 0, 0], [0.594, 0.587, 1.413], 'ocean', 0.063);
  for (let j = 0; j < 4; j++) block([1.155 + j * 0.612, 0.372 * d, 0.02], [0.365, 0.036, 0.541], 'ocean');
}

export function podPart(k, name, rig) {
  const d = name.endsWith('_l') ? 1 : -1;
  const deployed = rig.profile === 'deployed';
  if (name === 'hull') cabin(k);
  else if (name.startsWith('drum_')) drum(k, d);
  else if (name.startsWith('upper_')) shoulder(k, d, deployed);
  else if (name.startsWith('fore_')) toolArm(k, d, deployed);
  else throw new Error('Unknown pod link ' + name);
}
