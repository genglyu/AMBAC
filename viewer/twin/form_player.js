import * as T from 'three';
import { unzlibSync } from 'three/addons/libs/fflate.module.js';
import { bindDisplay } from './display.js';
import { exterior } from './form_skin.js';

const $ = (id) => document.getElementById('fp' + id);
const popup = document.getElementById('formPlayer');
const V = (p) => new T.Vector3(...p);
const UP = V([0, 0, 1]),
  DEG = 180 / Math.PI;
const fitted = popup.dataset.profiles === 'yes';
const states = fitted
  ? { rx78: 25.5, zaku: 25, ball: 22.4, zeong: 30, oggo: 21, oggo_deployed: 36 }
  : { ball: 18.5, zeong: 29.0, oggo: 24.6 };
const looks = { paint: '拟真外观 · 工程示意', blocks: '力学模型 · 刚体与关节' };
const metricNames = ['速率 m/s', '角速率 °/s', '耗剂 kg', '正功 kJ', '推进组 kN', '姿控 kN'];
const cam = popup.querySelector('canvas');
const phaseLabels = ['后仰准备', '拉开距离', '滚转变向', fitted ? '配平加速' : '持续全推', '关机滑行'];
const clock = [0, 10, 11.2, 23.2, 25.2];
const material = (color, metalness = 0.22) =>
  new T.MeshStandardMaterial({ color, roughness: 0.48, metalness });
const basic = (color) => new T.MeshBasicMaterial({ color });
const clamp = (x, l, r) => Math.min(r, Math.max(l, x));
let db,
  view,
  clip,
  buffer,
  t = 0,
  playing = false,
  last = 0,
  call = 0,
  look = 'paint';
const meterElements = [];
const jointElements = [];
const hit = {};
function drawUnit(rig) {
  const obj = new T.Group(),
    roots = { hull: obj },
    shells = [],
    blocks = [],
    joints = [],
    ports = [];
  for (const j of rig.joints) {
    const joint = new T.Group();
    joint.position.copy(V(j.origin));
    roots[j.parent].add(joint);
    roots[j.link] = joint;
    joints.push([joint, V(j.axis)]);
    const axle = new T.Mesh(new T.CylinderGeometry(0.1, 0.1, 1.84, 12), basic(0xffd179));
    axle.quaternion.setFromUnitVectors(V([0, 1, 0]), V(j.axis));
    joint.add(axle);
    blocks.push(axle);
  }
  for (const [name, d] of Object.entries(rig.links)) {
    const node = roots[name],
      skin = new T.Group();
    node.add(skin);
    shells.push(skin);
    exterior(rig, name, skin);
    for (const b of d.boxes) {
      const color =
        name === 'hull'
          ? 0xaac0d1
          : name.startsWith('drum')
            ? 0xe39656
            : name.startsWith('fore')
              ? 0x2a9d98
              : 0x80d0c5;
      const box = new T.Mesh(new T.BoxGeometry(...b.size), material(color, 0.08));
      box.position.copy(V(b.center));
      box.add(
        new T.LineSegments(
          new T.EdgesGeometry(box.geometry),
          new T.LineBasicMaterial({ color: 0xd2edee, transparent: true, opacity: 0.7 }),
        ),
      );
      node.add(box);
      blocks.push(box);
    }
  }
  const maincap = Math.max(...rig.ports.map((p) => p.limit));
  for (const p of rig.ports) {
    const node = new T.Group(),
      main = p.group !== 'rcs';
    roots[p.link].add(node);
    node.position.copy(V(p.pos));
    node.quaternion.setFromUnitVectors(UP, V(p.axis));
    const size = main
      ? ({ ball: 0.53, oggo: 0.95, zeong: 1.25 }[rig.key] ?? 0.58) * Math.sqrt(p.limit / maincap)
      : 0.111;
    const bell = new T.Mesh(
      new T.CylinderGeometry(0.59 * size, size, 1.46 * size, 24),
      material(0x243b4a, 0.6),
    );
    bell.rotation.x = Math.PI / 2;
    bell.position.z = 0.66 * size;
    node.add(bell);
    const lip = new T.Mesh(
      new T.TorusGeometry(size, size * 0.09, 6, 24),
      material(main ? 0xe59a59 : 0x8bc5d3, 0.5),
    );
    node.add(lip);
    const plume = new T.Group();
    node.add(plume);
    for (const [ratio, color, opacity] of [
      [1, main ? 0xff9134 : 0x37cbff, 0.47],
      [0.67, main ? 0xffde83 : 0xb8faff, 0.8],
    ]) {
      const cone = new T.Mesh(
        new T.ConeGeometry(size * 0.88 * ratio, ratio, 20),
        new T.MeshBasicMaterial({
          color,
          transparent: true,
          opacity,
          blending: T.AdditiveBlending,
          depthWrite: false,
        }),
      );
      cone.rotation.x = -Math.PI / 2;
      cone.position.z = -ratio * 0.5;
      plume.add(cone);
    }
    ports.push({ node, plume, main, cap: p.limit });
  }
  return { obj, shells, blocks, joints, ports };
}

function makeScene() {
  const renderer = new T.WebGLRenderer({
    canvas: cam,
    antialias: true,
    alpha: false,
    preserveDrawingBuffer: true,
  });
  renderer.setClearColor(0x0d2232);
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  const world = new T.Scene();
  const eye = new T.OrthographicCamera(-12, 12, 12, -12, 0.1, 320);
  eye.up.copy(UP);
  const fill = new T.HemisphereLight(0xf7fcff, 0xa3b0cc, 1.63);
  fill.position.set(0, 0, 1);
  world.add(fill);
  for (const [p, c, n] of [
    [[6, -6, 8], 0xfff0dc, 2.09],
    [[-3, 2, -2], 0x7dbaff, 1.2],
    [[-5, 4, 2], 0xb3efff, 2.2],
  ]) {
    const l = new T.DirectionalLight(c, n);
    l.position.set(...p);
    world.add(l);
  }
  const grid = new T.GridHelper(150, 75, 0x285169, 0x203a4b);
  grid.rotation.x = Math.PI / 2;
  grid.material.transparent = true;
  grid.material.opacity = 0.44;
  world.add(grid);
  const base = new T.Group(),
    velocity = new T.ArrowHelper(V([1, 0, 0]), new T.Vector3(), 8, 0xf9e88f);
  const nose = new T.ArrowHelper(V([1, 0, 0]), new T.Vector3(), 7, 0xbfa0ff);
  const center = new T.Mesh(new T.SphereGeometry(0.16), basic(0xffffff));
  for (const arrow of [nose, velocity]) {
    for (const mesh of arrow.children) {
      mesh.material.depthTest = false;
      mesh.renderOrder = 90;
    }
  }
  center.material.depthTest = false;
  center.renderOrder = 92;
  world.add(base, nose, velocity, center);
  const units = {};
  let current;
  const s = {
    renderer,
    world,
    eye,
    velocity,
    nose,
    az: -0.86,
    alt: 0.34,
    zoom: 1,
    unit: null,
    load(key) {
      if (current === key) return;
      current = key;
      base.clear();
      s.unit = units[key] ??= drawUnit(db.rigs[key]);
      base.add(s.unit.obj);
      grid.position.z = -0.39 * states[key];
    },
  };
  new ResizeObserver(() => {
    if (popup.open) render();
  }).observe(cam);
  return s;
}

function decode(entry) {
  const input = Uint8Array.from(atob(entry.data), (c) => c.charCodeAt(0));
  const raw = unzlibSync(input),
    n = entry.n * entry.stride;
  if (raw.length !== 4 * n) throw Error('轨迹维数不一致');
  const bytes = new Uint8Array(n * 4);
  for (let j = 0; j < 4; j++) for (let i = 0; i < n; i++) bytes[4 * i + j] = raw[j * n + i];
  return new Float32Array(bytes.buffer);
}
function render() {
  if (!clip || !popup.open) return;
  const total = duration(),
    n = clip.n;
  const sample = clamp(t / clip.dt, 0, n - 1);
  const i = Math.floor(sample + 1e-8),
    j = Math.min(i + 1, n - 1),
    frac = Math.max(0, sample - i);
  const at = (column, index) => buffer[column * n + index];
  const val = (col) => at(col, i) * (1 - frac) + at(col, j) * frac;
  const vec = (col) => V([val(col), val(col + 1), val(col + 2)]);
  const quat = (index) =>
    new T.Quaternion(at(1, index), at(2, index), at(3, index), at(0, index)).normalize();
  const R = quat(i).slerp(quat(j), frac);
  const rig = db.rigs[clip.key];
  const tail = 4 + rig.joints.length;
  const v = vec(tail + 3),
    speed = v.length();
  let main = 0,
    aux = 0;
  if (view) {
    const s = view,
      u = s.unit,
      width = cam.clientWidth,
      height = cam.clientHeight;
    if (width > 0 && height > 0) {
      const span = states[clip.key],
        aspect = width / height,
        half = (span * 0.5) / Math.min(1, aspect) / s.zoom;
      if (s.w !== width || s.h !== height) {
        s.renderer.setSize(width, height, false);
        s.w = width;
        s.h = height;
      }
      Object.assign(s.eye, { top: half, bottom: -half, left: -half * aspect, right: half * aspect });
      s.eye.position
        .set(Math.cos(s.az) * Math.cos(s.alt), Math.sin(s.az) * Math.cos(s.alt), Math.sin(s.alt))
        .multiplyScalar(90);
      s.eye.lookAt(0, 0, 0);
      s.eye.updateProjectionMatrix();
      u.obj.quaternion.copy(R);
      u.obj.position.copy(vec(tail));
      u.joints.forEach(([node, axis], idx) => node.quaternion.setFromAxisAngle(axis, val(idx + 4)));
      u.shells.forEach((o) => (o.visible = look === 'paint'));
      u.blocks.forEach((o) => (o.visible = look === 'blocks'));
      const offset = tail + 12 + rig.ports.length;
      u.ports.forEach(({ node, plume, main, cap }, idx) => {
        if (clip.gimbal && main) node.quaternion.setFromUnitVectors(UP, vec(offset + idx * 3).normalize());
        else node.quaternion.setFromUnitVectors(UP, V(rig.ports[idx].axis));
        const f = at(tail + 12 + idx, i) / cap;
        plume.visible = f > 1e-7;
        plume.scale.z = span * ((main ? 0.3 : 0.1) * Math.sqrt(f) + 0.025);
      });
      const length = span * 0.36;
      s.nose.setDirection(V([1, 0, 0]).applyQuaternion(R));
      s.nose.setLength(length, 0.052 * span, 0.026 * span);
      s.velocity.visible = speed > 1e-4;
      if (s.velocity.visible) {
        s.velocity.setDirection(v.normalize());
        s.velocity.setLength(length * 1.21, 0.05 * span, 0.025 * span);
      }
      s.renderer.render(s.world, s.eye);
    }
  }
  rig.ports.forEach((p, idx) => {
    const f = at(tail + 12 + idx, i) * 0.001;
    if (p.group !== 'rcs') main += f;
    else aux += f;
  });
  const values = [speed, val(tail + 6), val(tail + 7), val(tail + 8), main, aux];
  meterElements.forEach((el, c) => (el.textContent = values[c].toFixed(values[c] >= 10000 ? 1 : 2)));
  jointElements.forEach((el, c) => (el.textContent = (val(4 + c) * DEG).toFixed(1) + '°'));
  $('Time').value = t;
  $('Stamp').textContent = t.toFixed(2) + ' / ' + total.toFixed(2) + ' s';
  $('Visual').textContent = looks[look] + '  ·  质心跟随';
  hit.remaining = null;
  if (clip.target) {
    const [w, x, y, z] = clip.target;
    hit.remaining = R.angleTo(new T.Quaternion(x, y, z, w).normalize()) * DEG;
    $('Visual').textContent =
      looks[look] + '  ·  剩余 ' + (hit.remaining < 0.0001 ? '< 0.0001' : hit.remaining.toFixed(4)) + '°';
  }
  $('Velocity').hidden = clip.mode !== 'depart';
  $('Phase').textContent =
    clip.mode === 'depart'
      ? phaseLabels[clock.findLastIndex((x) => t + 1e-8 >= x)]
      : t >= total - 2 - 1e-7
        ? '断控验收'
        : clip.mode === 'hybrid' && t >= 6
          ? '反馈修正'
          : $('Task').selectedOptions[0].textContent;
  hit.speed = speed;
  hit.omega = values[1];
  hit.duration = total;
  hit.fuel = values[2];
  hit.work = values[3];
  hit.main = main;
  hit.rcs = aux;
}

function duration() {
  return (clip.n - 1) * clip.dt;
}
function pause() {
  playing = false;
  cancelAnimationFrame(call);
  $('Run').setAttribute('aria-label', '播放');
  $('Run').replaceChildren($('PlayIcon').content.cloneNode(true));
}
function seek(time) {
  pause();
  t = clamp(time, 0, duration());
  render();
}
function tick(now) {
  if (!playing || !popup.open) return;
  t = Math.min(duration(), t + Math.min(0.18, (now - last) / 1000) * Number($('Speed').value));
  last = now;
  render();
  if (t >= duration()) pause();
  else call = requestAnimationFrame(tick);
}
function play() {
  if (playing) {
    pause();
    return;
  }
  if (t >= duration() - 1e-6) t = 0;
  playing = true;
  last = performance.now();
  call = requestAnimationFrame(tick);
  $('Run').setAttribute('aria-label', '暂停');
  $('Run').replaceChildren($('PauseIcon').content.cloneNode(true));
}
function setCamera(mode) {
  if (!view) return;
  const [az, alt] = {
    iso: [-0.94, 0.37],
    side: [-Math.PI / 2, 0.003],
    top: [-Math.PI / 2, Math.PI / 2 - 0.001],
  }[mode];
  Object.assign(view, { az, alt, zoom: 1 });
  for (const el of popup.querySelectorAll('[data-view]'))
    el.setAttribute('aria-pressed', String(el.dataset.view === mode));
  render();
}
function preparePlan(specific = '', fresh = false) {
  pause();
  const key = $('Body').value,
    state = $('Task').value;
  const choices = db.cases.filter((a) => a.key === key && a.mode === state);
  if (!choices.length) throw Error('未找到动作');
  const prior = clip,
    wasSame = prior?.mode === state;
  clip =
    choices.find((a) => a.id === specific) ??
    (fitted && !fresh && prior && ['ambac', 'rcs'].includes(state)
      ? choices.find((a) => a.label.substring(0, 2) === prior.label.substring(0, 2))
      : undefined) ??
    (fitted && fresh ? choices.find((a) => a.label.startsWith('09')) : undefined) ??
    (wasSame && !fresh ? choices.find((a) => a.label === prior.label) : undefined) ??
    choices[0];
  $('Plan').replaceChildren(...choices.map((o) => new Option(o.label, o.id)));
  $('Plan').value = clip.id;
  $('Plan').disabled = choices.length === 1;
  buffer = decode(clip);
  view?.load(key);
  if (wasSame && !fresh) t = Math.min(t, duration());
  else {
    t = state === 'depart' ? 11.2 : (duration() - 2) * 0.31;
    $('Speed').value =
      duration() > 160
        ? '10'
        : duration() > 48
          ? '2'
          : state === 'small' || (fitted && ['ambac', 'rcs'].includes(state))
            ? '.25'
            : '1';
  }
  $('Time').max = duration().toFixed(4);
  const markers =
    state === 'depart'
      ? [
          ['起点', 0],
          ['后退 60 m', 11.2],
          ['弯中', 17.2],
          [fitted ? '配平段' : '满推', 23.2],
          ['关机', 25.2],
          ['滑行结束', 27.2],
        ]
      : [
          ['起点', 0],
          ['前半段', 0.25 * (duration() - 2)],
          ['中点', 0.5 * (duration() - 2)],
          ['断控', duration() - 2],
          ['验收结束', duration()],
        ];
  $('Chapters').replaceChildren(
    ...markers.map(([label, time]) => {
      const b = document.createElement('button');
      b.textContent = label + '  ' + time.toFixed(2) + ' s';
      b.onclick = () => seek(time);
      return b;
    }),
  );
  $('Hint').textContent =
    state === 'slew'
      ? '剩余角度取当前与目标四元数的最短转角。闭环复位与自由终姿都只使用关节。断控后观测 2 秒。'
      : fitted && state === 'depart'
        ? '推进组包含背包和腿部。数字是阀门出力之和。后两秒按净力矩为零的开度持续加速。'
        : fitted
          ? '方向按机体初始 XYZ 表示。前三个符号指定旋转轴，合计转角 1°。随后停控 2 秒。'
          : state === 'depart'
            ? '同一时刻可切换机体与方案。箭头标方向，长度不代表大小。'
            : state === 'small'
              ? '单次摆动允许保留关节姿势。测量关机后 2 秒的残余角速度。'
              : '关节正功为各轴正功率积分。切换方案保留相同时刻，超出时停在终点。';
  updateJoints(key);
  render();
}
function updateJoints(key) {
  const rows =
    db.rigs[key].joints.length === 20
      ? ['肩俯仰', 0, 4, '肘部', 3, 7, '髋俯仰', 8, 14, '膝部', 11, 17, '踝俯仰', 13, 19]
      : [key.startsWith('oggo') ? '转鼓' : '肩俯仰', 0, 3, '外展', 1, 4, '肘部', 2, 5];
  jointElements.length = 0;
  $('Joints').replaceChildren();
  for (const tag of ['关节', '左', '右', ...rows]) {
    const el = document.createElement(typeof tag === 'string' ? 'span' : 'b');
    if (typeof tag === 'string') el.textContent = tag;
    else jointElements[tag] = el;
    $('Joints').append(el);
  }
}
function start(id, mode = fitted ? 'ambac' : 'depart', plan = '', initial = fitted ? 'blocks' : 'paint') {
  db ??= JSON.parse($('Record').textContent);
  if (!popup.open) popup.showModal();
  if (!view && !$('Error').textContent) {
    try {
      view = makeScene();
    } catch (error) {
      $('Error').hidden = false;
      $('Error').textContent = '当前浏览器无法启动 WebGL 2，仍可查看各时刻的遥测。';
    }
  }
  $('Body').value = id;
  $('Task').value = mode;
  chooseLook(initial);
  preparePlan(plan, true);
  setCamera(mode === 'depart' ? 'side' : 'iso');
  $('Run').focus({ preventScroll: true });
}
function init() {
  for (const [index, title] of metricNames.entries()) {
    const div = document.createElement('div'),
      label = document.createElement('span'),
      val = document.createElement('b');
    label.textContent = title;
    div.append(label, val);
    $('Meters').append(div);
    meterElements[index] = val;
  }
  if (fitted) {
    $('Title').textContent = '五机标定　/　机动复核';
    $('Body').replaceChildren(
      ...Object.entries({
        rx78: 'RX-78-02 高达',
        zaku: 'MS-06S 红扎古',
        ball: 'RB-79 铁球',
        zeong: 'MSN-02 吉翁号',
        oggo: 'MP-02A 收臂',
        oggo_deployed: 'MP-02A 展臂',
      }).map(([k, label]) => new Option(label, k)),
    );
    $('Task').replaceChildren(
      new Option('纯关节 · 1°', 'ambac'),
      new Option('锁臂喷口 · 1°', 'rcs'),
      new Option('大角度与停姿', 'slew'),
      new Option('后撤 60 m 再转向', 'depart'),
    );
  }
  const targets = fitted
    ? {
        design: ['rx78'],
        thrust: ['zeong', 'rcs'],
        'profile-turns': ['oggo'],
        'profile-exit': ['rx78', 'depart'],
        'profile-attitude': ['zeong', 'slew', 'zeong_slew_half_rcs'],
        mounts: ['ball'],
      }
    : {
        ball: ['ball'],
        zeong: ['zeong'],
        oggo: ['oggo'],
        balance: ['zeong', 'hybrid'],
        departure: ['ball'],
        drums: ['oggo', 'depart', 'oggo_150'],
        mounts: ['ball', 'small'],
      };
  for (const [id, args] of Object.entries(targets)) {
    const header = document.querySelector('article.forms#' + id + ' header');
    if (!header) continue;
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'fp-open';
    b.textContent = '三维回放  ↗';
    b.setAttribute('aria-haspopup', 'dialog');
    b.onclick = () => start(...args);
    header.insertBefore(b, header.lastElementChild);
  }
  $('Close').onclick = () => popup.close();
  popup.addEventListener('close', pause);
  popup.addEventListener('click', (e) => {
    if (e.target === popup) popup.close();
  });
  $('Task').onchange = () => {
    if ($('Task').value === 'roll') $('Body').value = 'oggo';
    preparePlan();
  };
  $('Body').onchange = () => {
    if ($('Task').value === 'roll' && $('Body').value !== 'oggo') $('Task').value = 'depart';
    preparePlan();
  };
  $('Plan').onchange = () => preparePlan($('Plan').value);
  $('Run').onclick = play;
  $('Time').oninput = () => seek(Number($('Time').value));
  popup.querySelectorAll('[data-view]').forEach((el) => (el.onclick = () => setCamera(el.dataset.view)));
  popup.addEventListener('keydown', (e) => {
    if (e.target.matches('button,select,input')) return;
    if (e.code === 'Space') {
      e.preventDefault();
      play();
    }
    if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') {
      e.preventDefault();
      seek(t + (e.key === 'ArrowLeft' ? -1 : 1) * clip.dt);
    }
  });
  let drag = null;
  cam.onpointerdown = (e) => {
    if (!view) return;
    cam.setPointerCapture(e.pointerId);
    drag = [e.clientX, e.clientY, view.az, view.alt];
  };
  cam.onpointermove = (e) => {
    if (!drag) return;
    view.az = drag[2] - (e.clientX - drag[0]) * 0.009;
    view.alt = clamp(drag[3] + (e.clientY - drag[1]) * 0.009, -1.57, 1.57);
    popup.querySelectorAll('[data-view]').forEach((el) => el.setAttribute('aria-pressed', 'false'));
    render();
  };
  cam.onlostpointercapture = () => {
    drag = null;
  };
  cam.addEventListener(
    'wheel',
    (e) => {
      if (!view) return;
      e.preventDefault();
      view.zoom = clamp(view.zoom * Math.exp(-0.001 * e.deltaY), 0.45, 3);
      render();
    },
    { passive: false },
  );
  const follow = () => {
    const [, key, mode, model, plan] = location.hash.split('/');
    if (location.hash.startsWith('#play/') && Object.hasOwn(states, key)) {
      start(
        key,
        fitted
          ? ['rcs', 'slew', 'depart'].includes(mode)
            ? mode
            : 'ambac'
          : ['depart', 'small', 'hybrid', 'yaw', 'combined', 'roll'].includes(mode) &&
              (mode !== 'roll' || key === 'oggo')
            ? mode
            : 'depart',
        plan,
        model === 'blocks' || (fitted && model !== 'paint') ? 'blocks' : 'paint',
      );
    }
  };
  window.addEventListener('hashchange', follow);
  window.formLab = {
    start,
    seek,
    chooseLook,
    preparePlan,
    play,
    pause,
    render,
    get state() {
      return { t, id: clip?.id, key: clip?.key, look, playing, ...hit };
    },
    get db() {
      return db;
    },
    get view() {
      return view;
    },
  };
  follow();
}
const chooseLook = bindDisplay($('Looks'), (k) => {
  look = k;
  render();
});
if (!window.matchMedia('print').matches) init();
