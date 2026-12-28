import { bindDisplay } from './display.js';
import { prepareGear } from './equipment_film.js';
import * as T from 'three';
import { Stage, binary } from './stage.js';

const $ = (s) => document.querySelector(s),
  all = (s) => [...document.querySelectorAll(s)];
const data = JSON.parse($('#payload').textContent);
const sim = (x, k = 0) => new T.Vector3(x[k + 1], x[k + 2], x[k]);
const rot = (x, i) => new T.Quaternion(x[i + 2], x[i + 3], x[i + 1], x[i]).normalize();
const magnitude = (x, i) => Math.hypot(x[i], x[i + 1], x[i + 2]);
const dist = (a) => sim(a, 27).distanceTo(sim(a, 41));
const rad = Math.PI / 180;
const blue = '#6ddfee',
  orange = '#ffae68';
const descriptions = {
  guard: [
    '正面护胸',
    '屈肘并旋转前臂，髋膝补偿机身朝向。',
    '左肩侧喷口恢复净空，但两枚胸部喷口仍被盾挡住。角度和覆盖率按简化刚体计算。',
  ],
  arm_only: [
    '单臂移盾',
    '只动左臂，观察身体的反向偏转。',
    '移到与正面护胸相同的手位。缺少下肢补偿，机身偏转约 15.36°。',
  ],
  escort: [
    '偏置前护',
    '让开一枚胸部喷口，保留头部覆盖。',
    '姿态固定后，最弱方向还能提供约 0.220 m/s² 的平移加速度。',
  ],
  high: ['高位护头', '抬高盾牌，让开肩部和胸部喷口。', '所有姿态喷口都可用，胸部只保留约 18% 的正面覆盖。'],
  retreat: [
    '后退转身',
    '向前甩盾，利用反冲后退，再用小喷口停转。',
    '放手后机体以 0.20 m/s 后退，偏航 30°。同目标下，持盾耗剂 38.90 kg，甩盾耗剂 11.89 kg。',
  ],
  compound: [
    '三轴甩盾',
    '给盾牌指定出射方向，同时改变机身三个姿态分量。',
    '姿态目标用旋转向量表示为 [−4, −6, 30]°。断控后维持约 0.21 m/s 的速度。',
  ],
  unbraked: [
    '省去制动',
    '沿用后退转身的释放过程，关闭制动喷口。',
    '角动量仍在。即使已收臂，断控后的 4 秒里机身仍会转过约 34.69°。',
  ],
  sidestep: [
    '横向反冲',
    '把 3 吨盾牌向左甩出，留存机身向右侧移。',
    '0.20 m/s 反冲，无需燃料。多轴协同使机身在收臂后停转。',
  ],
  boosted: [
    '强化甩盾',
    '加快同一侧移轨迹，关节限速加倍，力矩上限四倍。',
    '盾速 8.2 m/s，反冲 0.40 m/s。正功约 1.35 MJ，峰值功率约 6.85 MW。',
  ],

  balanced: [
    '配合抛盾',
    '让盾牌的自转抵消偏心飞离带走的角动量。',
    '左右臂、髋与膝一起发力。盾牌带走线动量，机体停止转动后仍缓慢后退。',
  ],
  radial: [
    '径向抛盾',
    '沿系统质心到盾牌中心的方向释放，抑制盾牌自转。',
    '盾牌几乎不自转。机体无需喷口制动，关节正功高于配合抛盾。',
  ],
  swing: [
    '单臂甩盾',
    '只有左肩外展。离手后继续观察机体旋转。',
    '机体带着剩余角动量进入自由漂移。盾与机体的总角动量仍接近零。',
  ],
  brake: [
    '甩盾后制动',
    '重复单臂甩盾，再用姿态喷口配对制动 2 秒。',
    '喷口尽量形成力偶，主要用于消除自转。机体仍有反向平移速度。',
  ],
  passive: [
    '静止松手',
    '静止时解除固定，保持关节不动。',
    '分离瞬间没有弹射冲量。双方初速度相同，在无外力条件下保持相对静止。',
  ],
  keep: [
    '持盾对照',
    '沿径向抛盾的同一组关节轨迹运动，全程扣紧。',
    '肢体沿原路径收回，盾牌随手返回。总质量始终为 64.5 吨。',
  ],
};
const metrics = {
  coverage: [
    ['胸部', (a) => a.at(-3), orange],
    ['头部', (a) => a.at(-2), blue],
  ],
  omega: [
    ['机体', (a) => magnitude(a, 44) / rad, blue],
    ['盾牌', (a) => magnitude(a, 50) / rad, orange],
  ],
  speed: [['盾牌', (a) => magnitude(a, 47), orange]],
  distance: [['两质心', dist, blue]],
  work: [['机体', (a) => a[57], blue]],
  grip: [
    ['左手', (a) => 100 * a[58], orange],
    ['右手', (a) => 100 * a[59], blue],
  ],
};
const cases = data.cases;
let stage,
  rig,
  plate,
  meta,
  frames,
  key,
  rate = 1,
  clock = 0,
  playing = false,
  last = 0,
  camera = 'wide',
  trail,
  showTrack = true;
let fingerBones, axes, angles, armed, jetFrame, caps, paths;
const card = (n) => descriptions[n][0];
const pressed = (s, k, v) =>
  all(s).forEach((el) => el.setAttribute('aria-pressed', String(el.dataset[k] === v)));
const measure = (d) => (d < 0.001 ? '＜0.001°' : d.toFixed(2) + '°');
function configure() {
  const m = data.rigs.rx78;
  caps = m.plant.ports.map((p) => p.limit);
  jetFrame = new Float32Array(42 + caps.length);
  const bones = data.hands.joints.slice(21);
  fingerBones = bones.map((j) => rig.paint.obj.getObjectByName(j.link));
  axes = bones.map((j) => sim(j.axis));
  angles = [data.hands.closed_deg.l, data.hands.closed_deg.r].flat();
  armed = rig.paint.obj.getObjectByName('shield');
  const geo = new T.BoxGeometry(...sim(data.plate.size).toArray());
  plate = new T.Mesh(
    geo,
    new T.MeshStandardMaterial({ color: 0x8b4c42, metalness: 0.27, roughness: 0.66 }),
  );
  plate.add(new T.LineSegments(new T.EdgesGeometry(geo), new T.LineBasicMaterial({ color: 0xffae68 })));
  stage.scene.add(plate);
  stage.vel.visible = stage.force.visible = stage.marker.visible = false;
  // Camera presets are expressed relative to the wrist or shield when following it.
  stage.home = () => {
    const [az, el] = {
      wide: [0.29, 0.12],
      front: [0, 0],
      left: [-1.25, -0.63],
      right: [1.45, -0.72],
      plate: [2.45, 0.2],
    }[camera];
    stage.az = az;
    stage.alt = el;
    stage.zoom = 1;
    stage.dirty = true;
  };
  stage.home();
}
function traces() {
  if (trail) {
    trail.traverse((o) => {
      o.geometry?.dispose();
      o.material?.dispose();
    });
    trail.removeFromParent();
  }
  trail = new T.Group();
  paths = [41, 27].map((k, i) => {
    const color = i ? orange : blue;
    const points = frames.map((f) => sim(f, k));
    const line = new T.Line(
      new T.BufferGeometry().setFromPoints(points),
      new T.LineBasicMaterial({ color, transparent: true, opacity: 0.94, depthTest: false }),
    );
    const dot = new T.Mesh(
      new T.SphereGeometry(0.122, 14, 10),
      new T.MeshBasicMaterial({ color, depthTest: false }),
    );
    dot.renderOrder = 14;
    line.renderOrder = 13;
    trail.add(line, dot);
    return { line, dot, k };
  });
  stage.scene.add(trail);
}
function render(x) {
  const paint = stage.look === 'paint';
  const model = paint ? rig.paint : rig.blocks;
  rig.paint.obj.visible = paint;
  plate.visible = rig.blocks.obj.visible = !paint;
  jetFrame.set(x.subarray(0, 11));
  jetFrame[11] = x.at(-4);
  jetFrame.set(x.subarray(11, 27), 12);
  jetFrame.set(x.subarray(60, 60 + caps.length), 42);
  model.draw(jetFrame, caps, true, null);
  if (paint) {
    fingerBones.forEach((b, i) => {
      const rest = data.hands.open_deg[i % 18],
        grip = x[58 + (i >= 18 ? 1 : 0)];
      b.quaternion.setFromAxisAngle(axes[i], rad * (rest + (angles[i] - rest) * grip));
    });
    armed.position.copy(sim(x, 34));
    armed.quaternion.copy(rot(x, 37));
  } else {
    plate.position.copy(sim(x, 27));
    plate.quaternion.copy(rot(x, 30));
  }
  trail.visible = showTrack && (camera === 'wide' || camera === 'plate');
  paths.forEach(({ line, dot, k }) => {
    line.geometry.setDrawRange(0, Math.floor(clock / cases[key].step) + 1);
    dot.position.copy(sim(x, k));
  });
  const cam = stage.camera;
  let focus, extent, local;
  if (camera === 'wide') {
    // Ease the framing out as the free shield leaves the initial field.
    focus = new T.Vector3(2.8, -0.71, 0.8);
    extent = 25.6 * Math.max(1, 1.09 / cam.aspect);
    if (groupOf(key) !== 'basic') {
      const d = dist(x),
        center = sim(x, 41),
        shield = sim(x, 27),
        side = shield.clone().sub(center).normalize();
      focus = center.addScaledVector(side, Math.max(0, d - 5) * 0.5);
      extent = Math.max(25, (d + 20) * 0.86, ((d + 21) * 1.04) / cam.aspect);
    }
  } else if (camera === 'front') {
    focus = sim(x, 41);
    extent = 25 * Math.max(1, 0.86 / cam.aspect);
    local = rot(x, 3);
  } else if (camera === 'plate') {
    focus = sim(x, 27);
    extent = 15 * Math.max(1, 0.63 / cam.aspect);
    local = rot(x, 30);
  } else {
    const left = camera === 'left',
      name = left ? 'l' : 'r';
    const node = model.obj.getObjectByName((paint ? 'palm_' : 'fore_') + name);
    focus = node.localToWorld(
      paint ? new T.Vector3(left ? -0.14 : 0.14, -0.91, 0) : new T.Vector3(0, -2.64, 0),
    );
    extent = (paint ? 3.25 : 8.5) * Math.max(1, 0.78 / cam.aspect);
    local = node.getWorldQuaternion(new T.Quaternion());
  }
  const distance = (stage.zoom * extent * 0.5) / Math.tan(cam.fov * rad * 0.5);
  const dir = new T.Vector3().setFromSphericalCoords(distance, Math.PI / 2 - stage.alt, stage.az);
  cam.up.set(0, 1, 0);
  if (local) {
    dir.applyQuaternion(local);
    cam.up.applyQuaternion(local);
  }
  cam.position.copy(focus).add(dir);
  cam.lookAt(focus);
  stage.renderer.toneMappingExposure = paint ? 0.54 : 0.98;
  stage.renderer.render(stage.scene, cam);
  stage.dirty = false;
}
function play(on) {
  if (on && (clock >= meta.total_s - 1e-5 || (meta.frontal && clock >= meta.cut_s - 1e-5))) clock = 0;
  playing = on;
  $('#play').setAttribute('aria-label', on ? '暂停' : '播放');
  $('#play span:first-child').hidden = on;
  $('#play span:last-child').hidden = !on;
  last = performance.now();
}
function sample(time) {
  const p = time / cases[key].step,
    i = Math.min(frames.length - 2, Math.floor(p)),
    a = frames[i],
    b = frames[i + 1],
    t = p - i;
  const x = a.map((v, k) => v + (b[k] - v) * t);
  for (const j of [3, 30, 37]) {
    const q = rot(a, j).slerp(rot(b, j), t);
    x.set([q.w, q.z, q.x, q.y], j);
  }
  // Valves use a zero-order hold between updates.
  if (t < 0.999999) x.set(a.subarray(60, 60 + caps.length), 60);
  return x;
}
function draw() {
  const x = sample(clock),
    drop = meta.release_s !== null && clock >= meta.mid_s - 1e-7,
    free = clock >= meta.cut_s - 1e-7;
  $('#speed').textContent = magnitude(x, 47).toFixed(2);
  $('#omega').textContent = (magnitude(x, 44) / rad).toFixed(2);
  $('#work').textContent = x[57].toFixed(1);
  $('#fuel').textContent = x[56].toFixed(2);
  $('#rotation').textContent = (magnitude(x, 50) / rad).toFixed(2) + ' °/s';
  $('#dist').textContent = dist(x).toFixed(2) + ' m';
  $('#roll').textContent = (x.at(-4) / rad).toFixed(1) + '°';
  $('#shadow').textContent = x.at(-3).toFixed(1) + '% · ' + x.at(-2).toFixed(1) + '%';
  const ray = data.shoulder[key];
  $('.shieldPlume').hidden = !ray;
  if (ray) {
    const blocked =
      ray.switches_s.filter((s) => s <= clock + 1e-8).length % 2 ? !ray.start_blocked : ray.start_blocked;
    $('#shoulder').textContent = blocked ? '盾牌遮挡' : '喷流已避开盾牌';
    $('#shoulder').style.color = blocked ? 'var(--orange)' : 'var(--green)';
  }
  $('#load').textContent = ((drop ? meta.retained_kg : meta.gross_kg) / 1000).toFixed(1) + ' t';
  const phase = free
    ? meta.stable
      ? '断控 · 停转'
      : '断控 · 漂转'
    : clock < meta.start_s
      ? '持握'
      : groupOf(key) === 'cover'
        ? '举盾'
        : clock < meta.mid_s
          ? key === 'passive'
            ? '松手'
            : '摆臂'
          : clock < meta.sweep_end_s
            ? drop
              ? '已离手'
              : '收臂'
            : meta.brake_s > 0 && clock >= meta.cut_s - meta.brake_s
              ? '喷口制动'
              : '保持关节';
  $('#phase').textContent = phase;
  $('#phase').dataset.tone = free && !meta.stable ? 'warning' : 'ok';
  for (const [k, a] of [
    ['left', x[58]],
    ['right', x[59]],
  ]) {
    const pct = Math.round(100 * a) + '%';
    $('#' + k + ' b').textContent = pct;
    $('#' + k + ' i').style.width = pct;
  }
  $('#clock').textContent = clock.toFixed(2);
  $('#needle').style.left = (100 * clock) / meta.total_s + '%';
  $('#seek').value = (100 * clock) / meta.total_s;
  render(x);
}
function plot() {
  const canvas = $('#timeline'),
    w = canvas.clientWidth,
    h = canvas.clientHeight,
    d = window.devicePixelRatio || 1;
  if (!w || !h || !meta) return;
  canvas.width = w * d;
  canvas.height = h * d;
  const ctx = canvas.getContext('2d');
  ctx.scale(d, d);
  const selected = metrics[$('#metric').value],
    lines = selected.map(([, f]) => frames.map(f));
  const high = Math.max(...lines.flat()),
    max = Math.max(1e-6, high);
  $('#scale').textContent = '0 — ' + high.toFixed(high < 5 ? 2 : 1);
  $('#series').innerHTML = selected
    .map(([name, , c]) => '<span><i style="background:' + c + '"></i>' + name + '</span>')
    .join('');
  ctx.fillStyle = '#172028';
  ctx.fillRect((w * meta.cut_s) / meta.total_s, 0, w, h);
  ctx.strokeStyle = '#2b3840';
  ctx.lineWidth = 1;
  for (let j = 0; j <= 3; j++) {
    const y = 5 + ((h - 10) * j) / 3;
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(w, y);
    ctx.stroke();
  }
  for (const [time, txt] of [
    [meta.mid_s, meta.release_s ? '离手' : '动作中点'],
    [meta.cut_s, '断控'],
  ]) {
    const x = (w * time) / meta.total_s;
    ctx.setLineDash([3, 3]);
    ctx.strokeStyle = '#a5adb8';
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, h);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#bdcad2';
    ctx.font = '11px sans-serif';
    if (w > 500) ctx.fillText(txt, x + 5, 13);
  }
  lines.forEach((a, i) => {
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = selected[i][2];
    ctx.beginPath();
    a.forEach((v, j) => ctx.lineTo((w * j) / (a.length - 1), h - 5 - ((h - 10) * v) / max));
    ctx.stroke();
  });
}
function go(t) {
  play(false);
  clock = Math.max(0, Math.min(t, meta.total_s));
  draw();
}
function setCamera(c) {
  camera = c;
  pressed('#cameras button', 'cam', camera);
  stage.home();
  draw();
}
function select(n, t = 0) {
  key = n;
  const s = cases[n];
  meta = s.meta;
  const a = new Float32Array(binary(s.raw).buffer);
  frames = Array.from({ length: s.shape[0] }, (_, i) => a.subarray(i * s.shape[1], (i + 1) * s.shape[1]));
  $('#sceneTitle').textContent = card(n);
  $('#sceneInfo').textContent = descriptions[n][1];
  $('#note').textContent = descriptions[n][2];
  $('#tasks').value = n;
  $('#end').textContent = ' / ' + meta.total_s.toFixed(2) + ' s';
  $('#release').textContent = meta.release_s ? '离手' : '中点';
  if (location.hash !== '#' + n) history.replaceState(null, '', '#' + n);
  strategies();
  $('#metric').value = groupOf(n) === 'cover' ? 'coverage' : groupOf(n) === 'throw' ? 'speed' : 'omega';
  traces();
  plot();
  go(t);
}
function modal(title, html) {
  play(false);
  $('#modalTitle').textContent = title;
  $('#details').innerHTML = html;
  $('#panel').showModal();
  $('#details').scrollTop = 0;
}
function compare() {
  const experiments = [...Object.values(cases).map((v) => v.meta), ...data.sensitivity].filter(
    (v) => v.passed,
  );
  const rows = [1500, 3000, 4500, 6000].map((mass) => {
    const get = (name) => experiments.find((v) => v.name === name && v.shield_kg === mass);
    return (
      '<tr><td>' +
      (mass / 1000).toFixed(1) +
      '</td><td>' +
      get('swing').free_drift_deg.toFixed(2) +
      '</td><td>' +
      get('brake').fuel_kg.toFixed(2) +
      '</td><td>' +
      get('radial').work_kJ.toFixed(1) +
      '</td><td>' +
      get('balanced').work_kJ.toFixed(1) +
      '</td></tr>'
    );
  });
  modal(
    '盾重与停稳代价',
    '<p>机体 60 吨，步枪 1.5 吨。各策略的盾牌离手速度均为 1.6 m/s，每种盾重重新计算关节速度。下表采用简化刚体和理想执行器。</p><table><thead><tr><th>盾重<br>t</th><th>单臂漂转<br>° / 4 s</th><th>制动耗剂<br>kg</th><th>径向正功<br>kJ</th><th>配合正功<br>kJ</th></tr></thead><tbody>' +
      rows.join('') +
      '</tbody></table><p>单臂甩盾后增加 2 秒姿态喷口制动，可把 4 秒漂转压到 0.001° 以内。径向和配合两种方案在这些样本中也达到了这一精度，全部关闭喷口。</p><h3>比较基准</h3><p>漂转从关闭全部控制的时刻开始统计。停稳指角速度接近零，机体仍会因抛出物体而反向平移。关节正功逐轴累积，未计入能量回收与手指动作。更换质量可能需要重新设计离手动作。</p>',
  );
}
function info() {
  modal(
    '关于这次抛盾',
    '<h3>从持握到自由漂移</h3><p>前 0.8 秒用于展示握紧动作。基础对照在 1.8 秒时解除固定，定向甩盾使用独立的预备手位。前护全程持盾。盾牌继承该点的空间速度，右手步枪始终跟随机体。全程积分盾牌与机体两部分。</p><h3>简化与假设</h3><p>装甲可切换到简化刚体，轨迹标记来自物理模型。骨架含 20 个机体关节、左前臂旋转轴和 36 个手腕、手指关节。手部外观近似持握，力学上装备刚性固定在前臂。质量与尺寸均为实验假设。无重力、无空气阻力，未模拟锁扣冲击和指尖接触。</p><p>单臂方案只驱动左肩外展。配合方案在全身关节速度空间中求解，使分离后机体绕自身质心的角动量接近零。制动采用真实作用点的单向姿态喷口，比冲假设 220 秒，按冲量折算耗剂。</p><h3>外观与许可</h3><p>基于工作区 <a href="https://sketchfab.com/3d-models/the-origingundamthe-origin-ver-b1fbcc97214a431bbc024f7bc929c41a" target="_blank" rel="noreferrer">Gundam (THE ORIGIN ver) · みそ太郎</a>，<a href="https://creativecommons.org/licenses/by/4.0/" target="_blank" rel="noreferrer">CC BY 4.0</a>。保留原贴图，重新注册骨架、手指和装备，调整盾柄支架，重算动画。实验为非官方推演。</p>',
  );
}
function csv() {
  const file = [
    't_s,shield_speed_m_s,shield_spin_deg_s,chassis_rate_deg_s,separation_m,work_kJ,propellant_kg,grip_left,grip_right,shield_x,shield_y,shield_z,rx_x,rx_y,rx_z,' +
      data.rigs.rx78.plant.ports.map((j) => j.name + '_N').join(',') +
      ',forearm_roll_deg,chest_pct,head_pct,waist_pct',
  ];
  frames.forEach((a, i) =>
    file.push(
      [
        (i * cases[key].step).toFixed(4),
        magnitude(a, 47),
        magnitude(a, 50) / rad,
        magnitude(a, 44) / rad,
        dist(a),
        a[57],
        a[56],
        a[58],
        a[59],
        ...a.subarray(27, 30),
        ...a.subarray(41, 44),
        ...a.subarray(60, 60 + caps.length),
        a.at(-4) / rad,
        ...a.subarray(-3),
      ].join(','),
    ),
  );
  const link = document.createElement('a');
  link.href = URL.createObjectURL(new Blob([file.join('\n') + '\n'], { type: 'text/csv' }));
  link.download = 'rx78_' + key + '.csv';
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 5000);
}
const groups = {
  cover: ['前护', ['guard', 'arm_only', 'escort', 'high']],
  throw: ['定向甩盾', ['retreat', 'compound', 'unbraked', 'sidestep', 'boosted']],
  basic: ['基础对照', ['balanced', 'radial', 'swing', 'brake', 'passive', 'keep']],
};
const groupOf = (n) => Object.keys(groups).find((g) => groups[g][1].includes(n));
function strategies() {
  const g = groupOf(key);
  pressed('#families button', 'family', g);
  $('#scoreTitle').textContent = {
    cover: '终态胸部覆盖 · 机身转角',
    throw: '离手速度 · 等效耗剂',
    basic: '断控 4 秒后的漂转',
  }[g];
  $('#strategies').replaceChildren();
  for (const name of groups[g][1]) {
    const item = document.createElement('button'),
      s = cases[name].meta;
    item.dataset.name = name;
    const number =
      g === 'cover'
        ? s.frontal.chest.percent.toFixed(1) + '% · ' + measure(s.net_turn_deg)
        : g === 'throw'
          ? s.shield_speed_m_s.toFixed(1) + ' m/s · ' + s.fuel_kg.toFixed(1) + ' kg'
          : measure(s.free_drift_deg);
    item.innerHTML = '<span>' + card(name) + '</span><b>' + number + '</b>';
    item.onclick = () => {
      select(name, Math.min(clock, cases[name].meta.total_s));
      if (innerWidth < 841) document.querySelector('.stage').scrollIntoView();
    };
    $('#strategies').append(item);
  }
  $('#compare').textContent = { cover: '查看遮挡投影', throw: '查看等目标对照', basic: '查看盾重对照' }[g];
  pressed('#strategies button', 'name', key);
}
function shade(v) {
  const pieces = Object.entries(data.targets).map(([k, box]) => {
    const [w, h] = box.size.slice(1),
      [x, y] = box.center.slice(1);
    return (
      '<rect x="' +
      (x - w / 2) +
      '" y="' +
      (y - h / 2) +
      '" width="' +
      w +
      '" height="' +
      h +
      '" fill="#293e4d" stroke="#859aa8" stroke-width=".025"/>' +
      (v[k].shadow.length
        ? '<polygon points="' +
          v[k].shadow.map((z) => z.join(',')).join(' ') +
          '" fill="#f5a65d" opacity=".93"/>'
        : '')
    );
  });
  return (
    '<svg viewBox="-2.75 -7.95 5.5 9.05" aria-label="盾牌遮挡头部胸部和腰部的投影"><g transform="scale(1,-1)">' +
    pieces.join('') +
    '</g></svg>'
  );
}
function geometry() {
  let body =
    '<p>从机身前方沿 −X 看。橙色区域是盾牌刚体在头、胸、腰前表面投下的平行投影。外观网格的形状和偏移不参与计算，面积占比也不能换算为防护概率。</p><div class="silhouettes">';
  for (const name of groups.cover[1]) {
    const r = cases[name].meta;
    body +=
      '<div>' +
      shade(r.frontal) +
      '<b>' +
      card(name) +
      '</b><small>头 ' +
      r.frontal.head.percent.toFixed(1) +
      '%<br>胸 ' +
      r.frontal.chest.percent.toFixed(1) +
      '%<br>腰 ' +
      r.frontal.waist.percent.toFixed(1) +
      '%</small></div>';
  }
  body +=
    '</div><h3>入射方向与机身朝向</h3><p>下表给出三块表面的总覆盖比例。左右斜视相对于当前机身，原正面沿起始方向。单臂移盾会让机身跟着偏转。</p><table><thead><tr><th>姿态</th><th>−30°</th><th>正面</th><th>+30°</th><th>原正面</th></tr></thead><tbody>';
  for (const name of groups.cover[1]) {
    const r = cases[name].meta;
    const line = [-30, 0, 30].map(
      (a) => r.directions.find((v) => v.az_deg === a && v.el_deg === 0).total_pct,
    );
    body +=
      '<tr><td>' +
      card(name) +
      '</td>' +
      [...line, r.inertial.total_pct].map((n) => '<td>' + n.toFixed(1) + '%</td>').join('') +
      '</tr>';
  }
  modal(
    '前护姿态与喷流净空',
    body +
      '</tbody></table><p>前护腾出了左肩侧喷口。正面护胸会挡住两枚胸部喷口，偏置前护只挡住其中一枚。<a href="mobility.html#rx78_guard_500">对比全向加速度</a></p>',
  );
}
function comparison() {
  if (groupOf(key) === 'basic') return compare();
  if (groupOf(key) === 'cover') return geometry();
  const lines = ['sidestep', 'retreat', 'compound']
    .map((n) => {
      const r = cases[n].meta;
      return (
        '<tr><td>' +
        card(n) +
        '</td><td>' +
        r.action_s.toFixed(1) +
        '</td><td>' +
        r.control.fuel_kg.toFixed(2) +
        '</td><td>' +
        r.fuel_kg.toFixed(2) +
        '</td><td>' +
        r.work_kJ.toFixed(1) +
        '</td></tr>'
      );
    })
    .join('');
  modal(
    '同一目标下保留或甩出盾牌',
    '<p>每组从相同的预备手位出发，约束用时、机身姿态、留存部分的质心位移与速度。持盾方案保持关节角，用喷口完成任务。甩盾方案允许机体借助关节做功，每块盾只能使用一次。</p><table><thead><tr><th>目标</th><th>用时 s</th><th>持盾 kg</th><th>甩盾 kg</th><th>甩盾正功 kJ</th></tr></thead><tbody>' +
      lines +
      '</tbody></table><p>耗剂按喷口冲量折算，用时不含握紧演示和断控观测。侧移后留存部分的速度为 −Y 0.20 m/s。后退转身要求 −X 0.20 m/s 和 30° 偏航。三轴动作指定旋转向量 [−4, −6, 30]°。</p><h3>一次性代价</h3><p>强化甩盾把关节限速提高一倍、额定力矩提高至四倍，侧移反冲增至 0.40 m/s，正功增至约 1.35 MJ。盾牌本身重 3 吨，节约的推进剂不能抵消损失的装备质量。未计入准备手位、碰撞损伤与后续任务。</p>',
  );
}

function bind() {
  for (const [name, [label, ids]] of Object.entries(groups)) {
    const group = document.createElement('optgroup');
    group.label = label;
    for (const n of ids) group.append(new Option(card(n), n));
    $('#tasks').append(group);
    const tab = document.createElement('button');
    tab.textContent = label;
    tab.dataset.family = name;
    tab.onclick = () => select(ids.includes(key) ? key : ids[0], 0.8);
    $('#families').append(tab);
  }
  $('#compare').onclick = comparison;
  $('#tasks').onchange = () => select($('#tasks').value, clock);
  $('#play').onclick = () => play(!playing);
  $('#rewind').onclick = () => go(0);
  $('#grasp').onclick = () => go(meta.start_s);
  $('#release').onclick = () => go(meta.mid_s);
  $('#stop').onclick = () => go(meta.cut_s);
  $('#releaseTab').onclick = () => go(meta.start_s);
  $('#full').onclick = () =>
    document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen?.();
  $('#home').onclick = () => {
    stage.home();
    draw();
  };
  $('#survey').onclick = compare;
  $('#help').onclick = info;
  $('#close').onclick = () => $('#panel').close();
  $('#data').onclick = csv;
  $('#seek').oninput = (e) => go((e.target.value * meta.total_s) / 100);
  $('#rate').onchange = (e) => (rate = +e.target.value);
  $('#metric').onchange = plot;
  $('#track').onclick = () => {
    showTrack = !showTrack;
    $('#track').setAttribute('aria-pressed', showTrack);
    draw();
  };
  all('#cameras button').forEach((el) => (el.onclick = () => setCamera(el.dataset.cam)));
  bindDisplay($('#looks'), (look) => {
    stage.look = look;
    draw();
  });
  document.addEventListener('keydown', (e) => {
    if ($('#panel').open || e.target.matches('select,input,textarea')) return;
    if (e.code === 'Space') {
      e.preventDefault();
      play(!playing);
    }
    if (e.code === 'ArrowLeft' || e.code === 'ArrowRight') {
      e.preventDefault();
      go(clock + (e.code === 'ArrowLeft' ? -0.1 : 0.1));
    }
  });
  new ResizeObserver(() => {
    stage.resize();
    plot();
  }).observe($('#scene'));
}
function loop(now) {
  if (playing) {
    clock = Math.min(meta.total_s, clock + Math.max(0, now - last) * 0.001 * rate);
    if (clock >= meta.total_s) play(false);
    draw();
  } else if (stage.dirty) draw();
  last = now;
  requestAnimationFrame(loop);
}
async function main() {
  stage = new Stage($('#scene'), data.rigs);
  rig = await stage.load('rx78');
  configure();
  stage.resize();
  bind();
  const initial = location.hash.slice(1);
  select(Object.hasOwn(cases, initial) ? initial : 'guard', Object.hasOwn(cases, initial) ? 0.8 : 2.8);
  window.addEventListener('hashchange', () => {
    const n = location.hash.slice(1);
    if (Object.hasOwn(cases, n)) select(n, 0.8);
  });
  $('#loading').hidden = true;
  window.payloadLab = {
    prepare: prepareGear,
    cases,
    shoulder: data.shoulder,
    stage,
    select,
    go,
    setCamera,
    sample,
    draw,
    play,
    get meta() {
      return meta;
    },
    get time() {
      return clock;
    },
    get key() {
      return key;
    },
    get isPlaying() {
      return playing;
    },
  };
  requestAnimationFrame(loop);
}
main().catch((e) => {
  $('#loading span').textContent = '无法打开回放 · ' + e.message;
  console.error(e);
});
