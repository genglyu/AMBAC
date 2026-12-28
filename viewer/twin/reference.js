import * as T from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { clone } from 'three/addons/utils/SkeletonUtils.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { unzlibSync } from 'three/addons/libs/fflate.module.js';

const $ = (sel) => document.querySelector(sel);
const all = (sel) => Array.from(document.querySelectorAll(sel));
const models = JSON.parse($('#dataset').textContent);
const V = (a) => new T.Vector3(...a);
const view = $('#plot');
const canvas = $('canvas');
const camera = new T.OrthographicCamera(-1, 1, 1, -1, 0.05, 900);
camera.up.set(0, 0, 1);
const scene = new T.Scene();
let renderer, controls, plane, current, record, extent, widthMetres;
let angle = 'iso',
  layer = 'visual',
  key = '',
  rigMode = 'datum';
const cache = new Map();
const labels = {
  slanted: '斜置背喷',
  deployed: '展臂',
  ready: '基准',
  angle: '只改角度',
  position: '只改位置',
  projected: '替换平面位置',
  uniform: '等比外观',
  observed: '外观测量',
  nominal: '机设标定',
  legacy: '共用基准',
  alternate: '备选推力',
  profile: '机设标定',
};
const notes = {
  ball: [
    '按当前姿势含炮座全高 12.8 m 等比标定。球舱直径约 8.26 m。',
    '背部两口的反力轴从竖直偏向前方约 46.3°。只替换这两口，保留基准的四只腹喷。',
  ],
  zeong: [
    '按全高 17.3 m 等比缩放，包含顶角。宽度取手臂斜垂的当前姿势。',
    '七个口沿低于外观裙甲，却落在简化盒体内。仅替换平面位置，高度保持 −8.85 m。',
  ],
  oggo: [
    '按收臂姿势匹配三项尺寸。长向放大 0.96%，高度放大约 8.0%，圆截面会略变形。',
    '双鼓中立，向后排气。仅替换喷口中心。移动推力线会改变平衡力矩所需的推力。',
  ],
  rx78: [
    '头顶高 18.0 m。按《THE ORIGIN》标尺核对，不含盾牌和步枪。',
    'RX-78-02 的尺寸采用专属资料。质量及总推力借用 RX-78-2 的数据作为对照。',
  ],
  zaku: [
    '以头顶高 17.5 m 标定。外包尺寸包括指挥官天线和右手竖起的枪。',
    '采用经典 MS-06S 的质量。两个总推力版本分开计算，背包主推配合小腿辅助喷口。',
  ],
};

const explain = {
  ball: '标称构型用标准型背二腹四。斜置组仅将两只背喷的反力轴向前倾斜 46.3°。',
  zeong: '裙甲按线稿估计宽 12.5 m。原设靠喷口姿控，双臂主动摆动另作扩展试验。',
  oggo: '两鼓中立时向后排气。展臂构型根据侧视图单独估算，未模拟收展过渡。',
};
const dirs = {
  iso: [1.16, 1.43, 0.73],
  side: [0, 1, 0],
  front: [1, 0, 0],
  aft: [-1, 0, 0],
  under: [0.0001, 0, -1],
};
const amber = 0xffbd63,
  teal = 0x4ce2d4,
  pink = 0xef8eaf;

function configure() {
  renderer = new T.WebGLRenderer({ canvas, alpha: true, antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
  controls = new OrbitControls(camera, canvas);
  controls.enableDamping = false;
  controls.enablePan = false;
  controls.minZoom = 0.45;
  controls.maxZoom = 14;
  controls.addEventListener('change', () => {
    if (!current) return;
    render();
  });
  controls.addEventListener('start', () => press('camera', ''));
  scene.add(new T.HemisphereLight(0xf0f7ff, 0xb9cddd, 1.8));
  for (const [pos, color, value] of [
    [[6, 4, 10], 0xfff6e9, 2.25],
    [[-4, -6, 6], 0x99cbff, 2.35],
    [[1, -6, -4], 0xe0f4ff, 0.9],
  ]) {
    const light = new T.DirectionalLight(color, value);
    light.position.set(...pos);
    scene.add(light);
  }
  plane = new T.GridHelper(80, 80, 0x7da2b7, 0x598196);
  plane.rotation.x = Math.PI / 2;
  plane.material.transparent = true;
  plane.material.opacity = 0.17;
  plane.material.depthWrite = false;
  scene.add(plane);
  new ResizeObserver(resize).observe(view);
}
function dot(parent, point, color, radius) {
  const marker = new T.Mesh(
    new T.SphereGeometry(radius, 16, 12),
    new T.MeshBasicMaterial({ color, depthTest: false, depthWrite: false, transparent: true }),
  );
  marker.position.copy(point);
  marker.renderOrder = 12;
  parent.add(marker);
}
function port(group, pos, axis, size, color) {
  dot(group, pos, color, size * 0.21);
  const v = axis.clone().normalize().negate();
  const arrow = new T.ArrowHelper(v, pos, 1.42 * size, color, 0.35 * size, 0.19 * size);
  for (const child of arrow.children) {
    child.material.transparent = true;
    child.material.depthTest = false;
    child.material.depthWrite = false;
    child.renderOrder = 10;
  }
  group.add(arrow);
  const loop = new T.Mesh(
    new T.TorusGeometry(0.39 * size, 0.032 * size, 8, 36),
    new T.MeshBasicMaterial({ color, transparent: true, depthWrite: false, depthTest: false }),
  );
  loop.position.copy(pos);
  loop.quaternion.setFromUnitVectors(new T.Vector3(0, 0, 1), v);
  loop.renderOrder = 11;
  group.add(loop);
}
function activeModel(id, aligned) {
  const data = models[id];
  return aligned && data.aligned ? { ...data, ...data.aligned } : data;
}
function getBody(id, mode, aligned = true) {
  const token = id + mode + (id === 'ball' && aligned ? '-aligned' : '');
  if (cache.has(token)) return cache.get(token);
  const promise = assemble(id, mode, aligned);
  cache.set(token, promise);
  return promise;
}
async function assemble(id, mode, aligned) {
  const data = activeModel(id, aligned),
    { info } = data,
    rig = data.alternatives[mode] || data.rig;
  const root = new T.Group(),
    art = new T.Group(),
    blocks = new T.Group(),
    visualJets = new T.Group(),
    physicsJets = new T.Group(),
    artJoints = new T.Group(),
    rigJoints = new T.Group();
  const bytes = unzlibSync(Uint8Array.from(atob(data.data), (c) => c.charCodeAt(0)));
  const gltf = await new GLTFLoader().parseAsync(
    bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength),
    '',
  );
  const g = gltf.scene;
  g.quaternion.set(0.5, 0.5, 0.5, 0.5);
  g.scale.setScalar(info.render_scale || 1);
  art.add(g);
  root.add(art, blocks, physicsJets, rigJoints);
  const surfaces = [],
    wires = [],
    paint = [];
  g.traverse((o) => {
    if (o.isMesh) {
      o.material = o.material.clone();
      if (id === 'zaku') {
        o.material.metalness *= 0.48;
        o.material.color.multiplyScalar(1.32);
        o.material.roughness = Math.max(0.42, o.material.roughness);
      }
      paint.push([o.material, o.material.opacity, o.material.transparent, o.material.depthWrite]);
      o.frustumCulled = false;
    }
  });
  art.add(visualJets, artJoints);
  const size = info.extent_m[2] > 0.1 && info.extent_m[2] < 10 ? 0.9 : 1;
  for (const m of Object.values(info.visual_bells))
    port(visualJets, V(m.position_m), V(m.axis), size, amber);
  for (const [name, p] of Object.entries(info.pivots_m)) {
    if (!name.includes('bearing') && !['head', 'hull', 'accessory_r'].includes(name))
      dot(artJoints, V(p), pink, 0.175);
  }
  const frames = { hull: new T.Group() };
  blocks.add(frames.hull);
  for (const [i, j] of rig.joints.entries()) {
    const child = new T.Group();
    child.position.fromArray(j.origin);
    child.quaternion.setFromAxisAngle(
      V(j.axis),
      T.MathUtils.degToRad(mode === 'datum' ? 0 : rig.reference_pose_deg[i]),
    );
    frames[j.parent].add(child);
    frames[j.link] = child;
  }
  for (const [name, link] of Object.entries(rig.links)) {
    const color =
      name === 'hull'
        ? 0xaabcca
        : name.startsWith('drum')
          ? 0x438dc2
          : name.includes('fore')
            ? 0x3db9b1
            : 0x4c969e;
    for (const b of link.boxes) {
      const geom = new T.BoxGeometry(...b.size),
        solid = new T.Mesh(geom, new T.MeshStandardMaterial({ color, roughness: 0.78 }));
      solid.position.fromArray(b.center);
      const lines = new T.LineSegments(
        new T.EdgesGeometry(geom),
        new T.LineBasicMaterial({ color: 0x92e7e1 }),
      );
      solid.add(lines);
      frames[name].add(solid);
      surfaces.push(solid.material);
      wires.push(lines);
    }
  }
  root.updateMatrixWorld();
  for (const j of rig.joints) {
    if (rig.links[j.link].boxes.length)
      dot(rigJoints, frames[j.link].getWorldPosition(new T.Vector3()), pink, 0.175);
  }
  for (const nozzle of rig.ports) {
    if (['rcs', 'kit'].includes(nozzle.group)) continue;
    const frame = frames[nozzle.link];
    port(
      physicsJets,
      frame.localToWorld(V(nozzle.pos)),
      V(nozzle.axis).transformDirection(frame.matrixWorld),
      nozzle.group === 'main' ? size : 0.55,
      teal,
    );
  }
  const bounds = new T.Box3(V(info.bounds_m[0]), V(info.bounds_m[1])).union(
    new T.Box3().setFromObject(blocks),
  );
  return {
    root,
    art,
    blocks,
    bounds,
    artJoints,
    rigJoints,
    visualJets,
    physicsJets,
    paint,
    surfaces,
    wires,
  };
}
function render() {
  if (!renderer || !current || !widthMetres) return;
  const px = (canvas.clientWidth * camera.zoom) / widthMetres;
  const metres = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20].find((x) => x * px > 48) || 20;
  $('#ruler').style.width = metres * px + 'px';
  $('#ruler').textContent = metres + ' m';
  plane.visible = camera.position.z - controls.target.z > 8;
  renderer.render(scene, camera);
}
function resize() {
  if (!current) return;
  const w = view.clientWidth,
    h = view.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  const aspect = w / h;
  widthMetres = Math.max(extent.x * 1.24, extent.y * 1.27 * aspect);
  const height = widthMetres / aspect;
  Object.assign(camera, {
    left: -widthMetres / 2,
    right: widthMetres / 2,
    top: height / 2,
    bottom: -height / 2,
  });
  camera.updateProjectionMatrix();
  render();
}
function cameraAt(name) {
  if (!current) return;
  angle = name;
  press('camera', angle);
  const mid = current.bounds.getCenter(new T.Vector3());
  camera.position
    .copy(mid)
    .addScaledVector(
      V(name === 'iso' && ['rx78', 'zaku'].includes(key) ? [1.75, 1.05, 0.42] : dirs[name]).normalize(),
      68,
    );
  camera.lookAt(mid);
  camera.zoom = 1;
  controls.target.copy(mid);
  controls.update();
  camera.updateMatrixWorld();
  const projected = new T.Box3();
  for (const element of [current.art, current.blocks]) {
    element.updateMatrixWorld(true);
    element.traverse((o) => {
      if (
        !o.isMesh ||
        o.geometry.type === 'SphereGeometry' ||
        o.geometry.type === 'TorusGeometry' ||
        o.renderOrder > 0
      )
        return;
      const attr = o.geometry.attributes.position,
        mat = new T.Matrix4().multiplyMatrices(camera.matrixWorldInverse, o.matrixWorld);
      const point = new T.Vector3();
      for (let i = 0; i < attr.count; i++)
        projected.expandByPoint(point.fromBufferAttribute(attr, i).applyMatrix4(mat));
    });
  }
  // Shift only the camera to centre the same projected envelope in all modes.
  const delta = projected.getCenter(new T.Vector3());
  delta.z = 0;
  delta.applyQuaternion(camera.quaternion);
  camera.position.add(delta);
  controls.target.add(delta);
  controls.update();
  extent = projected.getSize(new T.Vector3());
  const limit = Math.max(...current.bounds.getSize(new T.Vector3()).toArray());
  extent.x = Math.max(extent.x, 0.7 * limit);
  extent.y = Math.max(extent.y, 0.64 * limit);
  plane.position.z = current.bounds.min.z - 0.1;
  resize();
}
function press(field, value) {
  for (const b of all('[data-' + field + ']'))
    b.setAttribute('aria-pressed', String(b.dataset[field] === value));
}
function overlay() {
  press('layer', layer);
  if (!current) return;
  const art = layer !== 'physics',
    blocks = layer !== 'visual',
    over = layer === 'over';
  const { artJoints, rigJoints, visualJets, physicsJets } = current;
  current.art.visible = art;
  current.blocks.visible = blocks;
  const marks = $('#ports').checked,
    hinges = $('#hinges').checked;
  visualJets.visible = art && marks;
  physicsJets.visible = blocks && marks;
  artJoints.visible = art && hinges;
  rigJoints.visible = blocks && hinges;
  $('.marks').hidden = !visualJets.visible;
  $('.jets').hidden = !physicsJets.visible;
  $('.joints').hidden = !hinges;
  for (const [mat, opacity, transparent, write] of current.paint) {
    mat.transparent = over || transparent;
    mat.opacity = over ? 0.33 : opacity;
    mat.depthWrite = over ? false : write;
  }
  for (const mat of current.surfaces) {
    mat.transparent = over;
    mat.opacity = over ? 0.58 : 1;
  }
  for (const lines of current.wires) {
    lines.material.depthTest = !over;
    lines.material.transparent = over;
    lines.material.opacity = over ? 0.94 : 1;
    lines.renderOrder = over ? 3 : 0;
  }
  const scale =
    key === 'oggo' && $('#selectFit').value === 'uniform'
      ? record.info.nominal_fit_xyz.map((x) => 1 / x)
      : [1, 1, 1];
  current.art.scale.set(...scale);
  render();
}
function writeInfo() {
  const { info } = record,
    old = rigMode.startsWith('mount_'),
    trials = old ? record.mounts : record.trials;
  const fmt = (x) => x.toLocaleString('en-US');
  const human = ['rx78', 'zaku'].includes(key);
  $('#model').textContent = info.name;
  $('#count').textContent =
    String(Object.keys(models).indexOf(key) + 1).padStart(2, '0') + ' / 0' + Object.keys(models).length;
  $('#stamp').textContent = info.name.split(' ')[0] + '　/　AMBAC · 标定件';
  $('#scale').hidden = key !== 'oggo';
  $('#ballFit').hidden = key !== 'ball';
  const uniform = key === 'oggo' && $('#selectFit').value === 'uniform';
  const mech = record.alternatives[rigMode] || record.rig;
  const dims = uniform ? info.uniform_extent_m : info.extent_m;
  $('#dimensions').innerHTML = dims
    .map(
      (v, i) =>
        '<div><span>' +
        ['外包长', '外包宽', '外包高'][i] +
        '</span><b>' +
        v.toFixed(2) +
        '</b><i>m</i></div>',
    )
    .join('');
  $('#caption').textContent = info.registration
    ? '全高 12.8 m。依 Ver.Ka 线稿估算球舱直径 5.94 m，抬起炮口并展开两对夹爪。背喷按原件保留斜角。'
    : uniform
      ? '按 14.7 m 宽度等比缩放，保留原有收臂姿势和圆截面。'
      : notes[key][0];
  const box = rigMode === 'datum' ? mech.extent_datum_m : mech.extent_ready_m;
  $('#span').textContent =
    (box ? '刚体 ' + box.map((n) => n.toFixed(2)).join(' × ') + ' m　' : '早期对照　') +
    (mech.spec.gross_kg / 1000).toFixed(1) +
    ' t';
  const glow = old ? rigMode.slice(6) : rigMode === 'datum' ? 'nominal' : rigMode;
  $('#summary').innerHTML = trials
    .map(
      (r) =>
        '<tr ' +
        (r.pose === glow ? 'data-match' : '') +
        '><td>' +
        labels[r.pose] +
        '</td>' +
        [r.forward_m_s2, r.up_m_s2, r.mean_m_s2].map((v) => '<td>' + v.toFixed(3) + '</td>').join('') +
        '</tr>',
    )
    .join('');
  $('#comment').textContent =
    (old ? notes[key][1] : explain[key] || notes[key][1]) + ' 数值取准备姿势，预转 0.5 s。';
  $('#bytes').textContent =
    (info.glb_bytes / 1000 > 1000
      ? (info.glb_bytes / 1e6).toFixed(2) + ' MB'
      : (info.glb_bytes / 1000).toFixed(1) + ' kB') + ' · GLB';
  $('#faces').textContent =
    fmt(info.source_triangles) +
    ' → ' +
    fmt(info.triangles) +
    ' 面　·　' +
    (human ? '20' : '6') +
    ' 个活动轴';
  $('.bar span').style.width = (100 * info.triangles) / info.source_triangles + '%';
  const local = human
    ? '../../results/twin/profiles/' + key + '/'
    : 'study/' + (info.registration ? 'ball_aligned' : key) + '/';
  const comparison = old || rigMode === 'alternate';
  const slanted = rigMode === 'slanted';
  $('#run').href =
    '../../results/twin/' +
    (old
      ? 'forms.html#mounts'
      : rigMode === 'alternate'
        ? 'profiles.html#thrust'
        : slanted
          ? 'profiles.html#play/ball/depart/blocks/ball_slanted'
          : 'profiles.html#play/' + key + (rigMode === 'deployed' ? '_deployed' : '') + '/ambac/blocks');
  $('#run').firstChild.nodeValue = comparison ? '推力对照报告 ' : slanted ? '变向回放 ' : '1° 转向回放 ';
  $('#glb').href = local + (human ? 'body' : key) + '.glb';
  $('#urdf').href = local + key + '_visual.urdf';
  $('#rig').href = local + (human ? 'appearance.json' : 'rig.json');
  const folder = old
    ? 'mobility/morphologies/mounts/' + key + '_' + glow
    : glow === 'nominal'
      ? 'profiles/' + key
      : 'profiles/variants/' + key + '_' + glow;
  $('#phys').href = '../../results/twin/' + folder + '/' + key + '.urdf';
  $('#author').textContent = info.source.author;
  $('#author').href = info.source.url;
  $('#spec').href = info.source.spec;
  $('#details').href = '../../results/twin/references/' + key + '.md';
}
async function select(id, requested) {
  if (!Object.hasOwn(models, id)) id = 'ball';
  key = id;
  const aligned = id !== 'ball' || $('#selectBall').value === 'drawing';
  record = activeModel(id, aligned);
  const menu = {
    datum: '机设标定 · 尺寸基准',
    nominal: '机设标定 · 准备姿势',
    deployed: '机设标定 · 展臂',
    slanted: '机设标定 · 斜置背喷',
    alternate: '机设标定 · 备选推力',
  };
  const options = ['datum', 'nominal', ...Object.keys(record.alternatives)];
  if (id === 'oggo' || id === 'ball') options.splice(1, 1);
  rigMode = options.includes(requested) ? requested : 'datum';
  $('#chooseRig').innerHTML = options
    .map(
      (k) => '<option value="' + k + '">' + (menu[k] || '早期六轴 · ' + labels[k.slice(6)]) + '</option>',
    )
    .join('');
  $('#chooseRig').value = rigMode;
  const selection = rigMode,
    selectedRecord = record;
  $('aside').scrollTop = 0;
  press('body', id);
  writeInfo();
  if (current) scene.remove(current.root);
  current = null;
  if (!controls) return;
  try {
    const result = await getBody(id, selection, aligned);
    if (key !== id || rigMode !== selection || record !== selectedRecord) return;
    current = result;
    scene.add(current.root);
    overlay();
    cameraAt('iso');
    $('#error').hidden = true;
  } catch (error) {
    $('#error').hidden = false;
    console.error(error);
  }
}
function group(field, handler) {
  const buttons = all('[data-' + field + ']');
  for (const [i, b] of buttons.entries()) {
    b.addEventListener('click', () => handler(b.dataset[field]));
    b.addEventListener('keydown', (e) => {
      if (!['ArrowLeft', 'ArrowRight'].includes(e.key)) return;
      e.preventDefault();
      const next = buttons[(i + (e.key === 'ArrowRight' ? 1 : -1) + buttons.length) % buttons.length];
      next.focus();
      next.click();
    });
  }
}
try {
  configure();
} catch {
  $('#error').hidden = false;
}
for (const b of all('[data-body]')) b.hidden = !Object.hasOwn(models, b.dataset.body);
group('body', (value) => {
  if (location.hash !== '#' + value) location.hash = value;
});
group('layer', (value) => {
  layer = value;
  overlay();
});
group('camera', cameraAt);
$('#fit').onclick = canvas.ondblclick = () => cameraAt('iso');
$('#ports').onchange = $('#hinges').onchange = overlay;
$('#selectBall').onchange = () => select(key, rigMode);
$('#selectFit').onchange = () => {
  writeInfo();
  overlay();
};
$('#chooseRig').onchange = (e) => select(key, e.target.value);
window.onhashchange = () => {
  if (location.hash === '#compare') $('#together').click();
  else {
    if ($('#lineup').open) $('#lineup').close();
    select(location.hash.slice(1));
  }
};
window.staticLab = {
  get state() {
    return {
      key,
      layer,
      rigMode,
      eye: camera.position.toArray(),
      zoom: camera.zoom,
      ready: !!current,
      angle,
      visible: current ? [current.art.visible, current.blocks.visible] : [],
    };
  },
  select,
};
select(location.hash.slice(1));

// Project every craft at the same metres-to-pixels ratio. Meshes keep the
// supplied posture, only a common yaw and a floor translation are applied.
const dialog = $('#lineup');
let front = 'front',
  row = 'visual',
  lineView,
  loading;
async function makeLineup() {
  const canvas = $('#rank'),
    world = new T.Scene();
  const perspective = new T.OrthographicCamera(-52, 52, 24.5, -1.5, 0.05, 260);
  perspective.up.set(0, 0, 1);
  perspective.position.set(85, 0, 0);
  perspective.lookAt(0, 0, 0);
  const rr = new T.WebGLRenderer({ canvas, antialias: true, preserveDrawingBuffer: true, alpha: true });
  rr.setSize(3640, 910, false);
  for (const o of scene.children) if (o.isLight) world.add(o.clone());
  const light = new T.DirectionalLight(0xeaf4ff, 1.1);
  light.position.set(10, -2, 3);
  world.add(light);
  const items = [];
  for (const [i, k] of Object.keys(models).entries()) {
    const found = await getBody(k, 'datum');
    const data = activeModel(k, true),
      info = data.info,
      spec = data.rig.spec;
    const center = -37 + i * 19.6;
    const visual = clone(found.art.children[0]),
      physical = found.blocks.clone(true);
    physical.visible = true;
    visual.visible = true;
    visual.traverse((o) => {
      if (o.isMesh) {
        const values = found.paint.find(([m]) => m === o.material);
        o.material = o.material.clone();
        if (values) {
          o.material.opacity = values[1];
          o.material.transparent = values[2];
          o.material.depthWrite = values[3];
        }
      }
    });
    physical.traverse((o) => {
      if (o.isMesh) {
        o.material = o.material.clone();
        o.material.opacity = 1;
        o.material.transparent = false;
      }
      if (o.isLineSegments) {
        o.material = o.material.clone();
        o.material.depthTest = true;
        o.material.transparent = false;
        o.renderOrder = 0;
      }
    });
    const root = new T.Group(),
      art = new T.Group();
    art.add(visual);
    const body = new T.Group();
    body.add(physical);
    root.add(art, body);
    world.add(root);
    root.position.y = center;
    const physics = new T.Box3().setFromObject(physical);
    body.position.copy(physics.getCenter(V([0, 0, 0]))).negate();
    body.position.z = -physics.min.z;
    const box3 = new T.Box3(...info.bounds_m.map(V));
    art.position.copy(box3.getCenter(V([0, 0, 0]))).negate();
    art.position.z = -(info.sole_plane_m ?? box3.min.z);
    const tag = document.createElement('div');
    tag.style.left = ((center + 52) / 104) * 100 + '%';
    tag.innerHTML =
      '<b>' +
      info.name +
      '</b><span>' +
      spec.datum +
      '　' +
      (k === 'oggo' ? '11.6 × 14.7 × 7.8' : spec.height_m.toFixed(1)) +
      ' m</span>';
    $('#legend').append(tag);
    items.push({ root, art, body });
  }
  for (const z of [0, 5, 10, 15, 20]) {
    const tick = document.createElement('span');
    tick.style.bottom = ((z + 1.5) / 26) * 100 + '%';
    tick.textContent = z + ' m';
    $('.ticks').append(tick);
  }
  return { items, rr, world, perspective };
}
async function lineup() {
  loading ??= makeLineup();
  lineView = await loading;
  const { items, rr, world, perspective } = lineView;
  press('row', row);
  press('face', front);
  const title = { front: '正视', side: '侧视', aft: '后视' }[front];
  $('#compareCap').textContent =
    (row === 'visual' ? '拟真外观　/　标定姿势' : '简化刚体　/　标定零位') +
    '　·　' +
    title +
    '　·　正交投影';
  $('#rowNote').textContent =
    (row === 'visual' ? '红扎古的天线和举起的枪超出头顶高。' : '人形刚体省略天线与手持装备。') +
    '铁球按线稿展钳，吉翁号含顶角，食人魔采用收臂包络。各机体以基准底面为零。';
  for (const { root, art, body } of items) {
    art.visible = row === 'visual';
    body.visible = row === 'physics';
    root.rotation.z = { front: 0, side: -Math.PI / 2, aft: Math.PI }[front];
  }
  rr.render(world, perspective);
  dialog.dataset.ready = 'yes';
}
$('#together').onclick = () => {
  if (!controls) return;
  dialog.showModal();
  lineup().catch((e) => {
    console.error(e);
    dialog.close();
    $('#error').hidden = false;
  });
};
$('#closeRow').onclick = () => dialog.close();
group('row', (k) => {
  row = k;
  lineup();
});
group('face', (k) => {
  front = k;
  lineup();
});
if (location.hash === '#compare') $('#together').click();
