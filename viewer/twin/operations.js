import { bindDisplay } from './display.js';
import * as T from 'three';
import { binary } from './stage.js';
import { openStage } from './operation_scene.js';
import { prepareComparison } from './comparison_film.js';
import { prepareOperations } from './operations_film.js';

const $ = (s) => document.querySelector(s),
  all = (s) => [...document.querySelectorAll(s)];
const bundle = JSON.parse($('#payload').textContent);
$('#payload').remove();
const { cases, analysis } = bundle;
let ports, B, plant, matched, legLabel;
const sameGate = ['rx_gate', 'zaku_gate', 'kit_gate'];
const labels = {
  rx_gate: 'RX · 足底推进',
  zaku_gate: '扎古 · 小腿推进',
  kit_gate: '扎古 · 足底改装',
  arc: '三轴转向脱离',
  mirror: '反侧转向脱离',
  roll: '滚转直线脱离',
  pitch: '俯仰转身脱离',
  flat: '水平转向 30°',
  arc45: '水平转向 45°',
  dash: '后仰加速',
  matched: '屈膝收腿',
  plain: '省去收腿',
  shift: '双脚交替承重',
  shift_slow: '慢速交替承重',
  jump: '原地跳跃',
  left: '腾空左转 10°',
  right: '腾空右转 10°',
  wide: '大幅腾空转向 15°',
  clear: '延后摆腿转向 15°',
  low: '半月面重力 · 10°',
  high: '双倍月面重力 · 2°',
  slick: '低摩擦地表 · 10°',
};
const text = {
  rx_gate: '11.2 秒退到 60 米，以 24 m/s 开始转向。后仰 116°。',
  zaku_gate: '同时通过 60 米，后仰 167°。双臂与髋膝配合，让小腿喷口抵消背推力矩。',
  kit_gate: '扎古沿用相同的关节动作，后仰 162.5°。小腿和足底各分配 60 kN。',
  arc: '先向正后方加速，再滚转并转向，沿新航向全推力脱离。',
  mirror: '保持起始条件，向另一侧偏转 30°，同时上仰 15°。',
  roll: '绕世界 X 轴滚转 180°，合推力保持向后。',
  pitch: '先使机体正面朝向原后方，再调成全推力姿态。',
  flat: '先拉开距离，再把速度转向水平偏侧 30°。',
  arc45: '在同一水平面内将速度转向 45°。',
  dash: '抬腿后仰 116°，背包与脚底推力共同抵消俯仰力矩。',
  matched: '与省去收腿的方案等时。屈髋屈膝可改变角动量分配。',
  plain: '保持相同分段时间，撤掉第一段的额外屈膝动作。',
  shift: '髋与踝协调，保持两只脚都接触地面。',
  shift_slow: '每次侧移延长至 4.5 秒，减小载荷变化。',
  jump: '只做起跳与着陆，测量没有额外摆腿时的代价。',
  left: '离地后收腿、交错摆动并回收，完全关闭喷口。',
  right: '左右腿交换动作，测量反向偏航。',
  wide: '加大蹬伸速度，缩短起跳与摆腿之间的间隔。',
  clear: '提高起跳速度，等两脚离地更远再摆腿。',
  low: '减小重力，加长下蹲时间，保留相同起跳速度。',
  high: '腾空窗口缩短，降低转角与摆动幅度。',
  slick: '摩擦系数从 0.70 降到 0.25，沿用左转控制。',
};
const timing = new Map(analysis.retreat.timing.map((d) => [d.id, d]));
const tanks = { pack: '背包', chest: '胸部', waist: '腰部' };
const changing = Object.keys(tanks).flatMap((k) => [k + '_adapt', k + '_replay']);
for (const id of changing) {
  const d = cases[id].meta;
  labels[id] = tanks[d.tank] + '储箱 · ' + (d.stable ? '动态配平' : '原时序');
  text[id] = d.stable
    ? '按耗剂更新质量和惯量，转向时摆臂配平，再全推力脱离。'
    : '失败对照。沿用定质量的开阀时序与摆姿，观察关机后残余自旋。';
}
let minSeparation = 60;
for (const row of timing.values()) {
  labels[row.id] = row.delay_s
    ? (row.level ? '加速' : '滑行') + ' ' + row.delay_s.toFixed(2) + ' s 后转向'
    : '立即转向';
  text[row.id] =
    '8.04 秒后' +
    (row.delay_s ? (row.level ? '继续向后加速' : '保持后退速度') : '直接开始滚转') +
    '，在 22.8 秒时沿同一方向离场。';
}
const phases = {
  lean: '屈膝后仰',
  open: '拉开距离',
  roll: '持续滚转',
  curve: '滚转变向',
  nose: '正面朝后',
  pitch: '调至推力姿态',
  boost: '全推力加速',
  flip: '翻身制动',
  recover: '回收站姿',
  direct: '直立后退',
  brake: '反向制动',
  trim: '精调停稳',
  drift: '断控漂移',
  stay: '断控检验',
  dip: '屈膝下蹲',
  drive: '蹬伸起跳',
  rise: '腾空上升',
  fall: '腾空下降',
  land: '屈膝缓冲',
  stand: '恢复站姿',
  wait: '双脚站稳',
  stabilize: '建立支撑',
  load_l: '左移',
  load_r: '右移',
  recenter: '回中',
};
const menus = {
  escape: ['连续脱离', ['arc', 'roll', 'pitch', 'dash', 'flat', 'arc45', 'mirror', 'matched', 'plain']],
  matched: ['同距转向 · 三种布局', sameGate],
  changing: ['燃料与配平', changing],
  glide: ['转向时机 · 滑行', [...timing.values()].filter((d) => !d.level).map((d) => d.id)],
  push: ['转向时机 · 继续加速', [...timing.values()].filter((d) => d.level).map((d) => d.id)],
  stop: ['定距停稳', analysis.retreat.distances_m.flatMap((d) => ['flip_' + d, 'direct_' + d])],
  surface: [
    '低重力地表',
    ['shift', 'shift_slow', 'jump', 'left', 'right', 'wide', 'clear', 'slick', 'low', 'high'],
  ],
};
const blue = '#6ddfee',
  orange = '#ffb46f',
  purple = '#bbaaf3';
const name = (k) =>
  labels[k] ||
  (k.startsWith('flip_') ? '后仰翻转' : '保持直立') + ' · ' + cases[k].meta.distance_goal_m + ' m';
const norm = (a, i) => Math.hypot(a[i], a[i + 1], a[i + 2]);
const rad = 180 / Math.PI,
  fmt = (n, k = 2) => (Math.abs(n) < 0.5 * 10 ** -k ? (0).toFixed(k) : n.toFixed(k));
const push = (a, g) =>
  ports.reduce(
    (s, p, i) =>
      s +
      (p.group === g || (g === 'leg' && ['sole', 'kit', 'calf'].includes(p.group))
        ? a[i + 42] * 0.001
        : 0),
    0,
  );
const yaw = (a) => rad * Math.atan2(2 * (a[3] * a[6] + a[4] * a[5]), 1 - 2 * (a[5] ** 2 + a[6] ** 2));
const heading = (a) => (norm(a, 30) > 0.0001 ? rad * Math.atan2(Math.hypot(a[31], a[32]), -a[30]) : 0);
const pressed = (sel, key, v) =>
  all(sel).forEach((e) => e.setAttribute('aria-pressed', String(e.dataset[key] === v)));
const tint = (title, c) => '<span><i style="background:' + c + '"></i>' + title + '</span>';
let view,
  stage,
  key,
  meta,
  record,
  ground,
  depleting,
  family,
  frames,
  clock = 0,
  playing = false,
  last = 0,
  rate = 1,
  clips,
  metrics,
  chart,
  extent,
  peer,
  first;
function timeline() {
  const s = meta.settings;
  if (!ground) {
    const times = meta.stages.map((d) => [d.key, d.t_s]);
    if (meta.total_s > meta.route_s + 0.001) times.push(['trim', meta.total_s]);
    times.push([family === 'stop' ? 'stay' : 'drift', meta.total_s + meta.drift_s]);
    return times;
  }
  if (meta.kind === 'transfer')
    return [
      ['stabilize', s.delay],
      ...['load_l', 'recenter', 'load_r', 'recenter'].map((v, i) => [v, s.delay + (i + 1) * s.swing]),
      ['wait', meta.total_s],
    ];
  const end = s.delay + s.dip + 2 * s.drive + (2 * s.v) / s.g;
  return [
    ['dip', s.delay + s.dip],
    ['drive', meta.takeoff_s],
    ['rise', meta.apex_s],
    ['fall', meta.touchdown_s],
    ['land', end],
    ['stand', end + s.dip],
    ['wait', meta.total_s],
  ];
}
function panels() {
  const s = meta.settings;
  const details = ground
    ? [
        ['质心高度', 'm'],
        ['偏航角', '°'],
        ['足底净空', 'm'],
        ['关节正功', 'kJ'],
      ]
    : [
        ['后退距离', 'm'],
        ['质心速率', 'm/s'],
        [depleting ? '消耗燃料' : '等效耗剂', 'kg'],
        ['关节正功', 'kJ'],
      ];
  $('.readouts').innerHTML = details
    .map(
      ([label, unit]) =>
        '<section><span>' + label + '</span><div><b></b><small>' + unit + '</small></div></section>',
    )
    .join('');
  $('#title').textContent = ground
    ? '地表 · ' + s.g.toFixed(3) + ' m/s²'
    : depleting
      ? 'RX-78 · 变质量'
      : meta.key === 'zaku'
        ? meta.variant === 'kit'
          ? '扎古 · 改装'
          : '扎古 · 原生'
        : 'RX-78 · 零重力';
  $('#gTitle').textContent = ground ? '足底反力' : '喷口推力';
  $('#gUnit').textContent = ground ? 'μ = ' + s.mu.toFixed(2) + '　kN' : 'kN';
  const rows = ground ? ['左脚', '右脚'] : ['背包', legLabel, '姿控'];
  $('#meters').innerHTML = rows
    .map(
      (name, j) =>
        '<div class="meter" style="--color:' +
        [blue, orange, purple][j] +
        '"><span>' +
        name +
        '</span><div><em></em></div><b></b></div>',
    )
    .join('');
  $('#extra').innerHTML = (
    ground ? ['膝关节 · 左 / 右', '足底接触'] : [depleting ? '姿态误差' : '航向相对原后方', '机身角速度']
  )
    .map((a) => '<div class="brLine"><span>' + a + '</span><b></b></div>')
    .join('');
  $('#phaseUnit').textContent = ground ? '结束时间 · 质心高度' : '结束时间 · 速率';
  $('#steps').innerHTML = clips
    .map(([id, t], i) => {
      const f = sample(t);
      return (
        '<button data-step="' +
        i +
        '" title="查看本段结束时刻"><span>' +
        phases[id] +
        '</span><b>' +
        fmt(t) +
        ' s</b><b>' +
        fmt(ground ? f[29] : norm(f, 30)) +
        (ground ? ' m' : ' m/s') +
        '</b></button>'
      );
    })
    .join('');
  all('[data-step]').forEach((el, i) => (el.onclick = () => go(clips[i][1])));
  let note, action;
  if (ground) {
    peer = {
      shift: 'shift_slow',
      shift_slow: 'shift',
      jump: 'left',
      left: 'jump',
      right: 'left',
      wide: 'clear',
      clear: 'wide',
      low: 'left',
      high: 'left',
      slick: 'left',
    }[key];
    action = '对比' + name(peer);
    note =
      meta.kind === 'transfer'
        ? '质心侧移 ' +
          fmt(meta.side_excursion_m * 100, 1) +
          ' cm，左脚承担 ' +
          meta.share_left.map((n) => fmt(n * 100, 1) + '%').join(' 至 ') +
          ' 的载荷。'
        : '实测腾空 ' +
          fmt(meta.air_s, 3) +
          ' s，转过 ' +
          fmt(meta.turn_in_air_deg, 3) +
          '°，峰值反力为当地自重的 ' +
          fmt(meta.peak_weight, 2) +
          ' 倍。';
  } else if (matched) {
    peer = sameGate[(sameGate.indexOf(key) + 1) % sameGate.length];
    note =
      '同一转向起点，末速 ' +
      fmt(meta.speed_m_s) +
      ' m/s。最小回转半径 ' +
      fmt(meta.exit_course.min_radius_m, 1) +
      ' m，关节最小余量 ' +
      fmt(meta.reserve * 100, 1) +
      '%。';
    action = '切换' + name(peer);
  } else if (depleting) {
    peer = meta.tank + (meta.stable ? '_replay' : '_adapt');
    note =
      (meta.stable ? '配平后' : '原时序下') +
      '关机角速度 ' +
      (meta.cut_rate_deg_s < 0.00001 ? '低于 0.00001' : fmt(meta.cut_rate_deg_s, 2)) +
      ' °/s。漂移 2 秒后姿态偏差 ' +
      fmt(meta.end_angle_deg, meta.stable ? 5 : 2) +
      '°。';
    if (meta.first_limit_s) note += '膝关节触及限位。';
    action = meta.stable ? '对比原开阀时序' : '切换动态配平';
  } else if (family === 'stop') {
    peer = (meta.mode === 'flip' ? 'direct_' : 'flip_') + meta.distance_goal_m;
    const b = cases[peer].meta;
    note =
      '停稳用时 ' +
      fmt(meta.total_s) +
      ' s，等效耗剂 ' +
      fmt(meta.fuel_kg, 1) +
      ' kg。' +
      name(peer).split(' · ')[0] +
      '需 ' +
      fmt(b.total_s) +
      ' s 和 ' +
      fmt(b.fuel_kg, 1) +
      ' kg。';
    action = '切换' + name(peer);
  } else if (timing.has(key)) {
    const d = timing.get(key);
    peer =
      key === 'turn_now'
        ? 'fire_120'
        : key.startsWith('fire_')
          ? key.replace('fire', 'coast')
          : key.replace('coast', 'fire');
    note =
      fmt(d.turn_s) +
      ' s 开始转向，已后退 ' +
      fmt(d.separation_m) +
      ' m。最终速度 ' +
      fmt(d.final_speed_m_s) +
      ' m/s。打开动作对照可按距离筛选。';
    action = '对比' + name(peer);
  } else {
    peer = {
      arc: 'roll',
      mirror: 'arc',
      pitch: 'roll',
      roll: 'arc',
      plain: 'matched',
      matched: 'plain',
      dash: 'roll',
      arc45: 'flat',
      flat: 'arc45',
    }[key];
    const c = meta.exit_course;
    note = c
      ? '末速偏向侧方 ' +
        Math.abs(c.azimuth_deg) +
        '°' +
        (c.elevation_deg ? '、上仰 ' + c.elevation_deg + '°' : '') +
        '。变向段最小曲率半径 ' +
        fmt(c.min_radius_m, 1) +
        ' m，当时速率 ' +
        fmt(c.radius_speed_m_s, 1) +
        ' m/s。'
      : '末段背包 440 kN 与脚底 120 kN 同时满推。合力矩接近零，轴向加速度 ' +
        fmt(analysis.retreat.trim.accel_m_s2, 3) +
        ' m/s²。';
    action = '切换' + name(peer);
  }
  $('#note').textContent = note;
  $('#other').textContent = action;
}
function sample(t) {
  return interpolate(t, frames, record, extent, B, ground);
}
function interpolate(t, frames, record, extent, B, ground) {
  const meta = record.meta;
  const i = Math.max(0, Math.min(frames.length - 2, Math.floor(t / record.step + 1e-9)));
  const a = frames[i],
    b = frames[i + 1],
    end = i === frames.length - 2 ? extent : (i + 1) * record.step;
  const h = T.MathUtils.clamp((t - i * record.step) / (end - i * record.step), 0, 1);
  const f = a.map((v, k) => v + h * (b[k] - v));
  const q = new T.Quaternion().fromArray(a, 3).slerp(new T.Quaternion().fromArray(b, 3), h);
  q.toArray(f, 3);
  if (!ground && h < 0.999999) f.set(a.subarray(42, B), 42);
  if (ground && meta.kind === 'jump' && t >= meta.takeoff_s && t < meta.touchdown_s) {
    f.fill(0, B, B + 5);
    f.fill(0, 36, 39);
  }
  return f;
}
function play(value) {
  if (value && (first || clock >= extent - 1e-5)) clock = 0;
  first = false;
  playing = value;
  $('#play').setAttribute('aria-label', playing ? '暂停' : '播放');
  $('#play span:first-child').hidden = value;
  $('#play span:last-child').hidden = !value;
  last = performance.now();
}
function go(t) {
  play(false);
  clock = T.MathUtils.clamp(t, 0, extent);
  draw();
}
function cam(mode) {
  stage.mode = mode;
  stage.home();
  pressed('#cameras button', 'cam', mode);
  draw();
}
function select(k, t = 0) {
  key = k;
  record = cases[k];
  meta = record.meta;
  ground = record.group === 'surface';
  depleting = record.group === 'depletion';
  matched = record.group === 'layouts';
  plant = bundle.rigs[meta.key === 'zaku' ? 'zaku' : 'rx78'].plant;
  ports = plant.ports;
  B = 42 + ports.length;
  legLabel = meta.key === 'zaku' ? (meta.variant === 'kit' ? '腿足' : '小腿') : '脚底';
  family = ground ? 'surface' : meta.distance_goal_m === null ? 'escape' : 'stop';
  const a = new Float32Array(binary(record.raw).buffer);
  frames = Array.from({ length: record.shape[0] }, (_, i) =>
    a.subarray(i * record.shape[1], (i + 1) * record.shape[1]),
  );
  extent = meta.total_s + (ground ? 0 : meta.drift_s);
  clips = timeline();
  view.reset(record, frames);
  $('#tasks').value = key;
  $('#sceneTitle').textContent = name(key);
  $('#sceneInfo').textContent =
    text[k] ||
    (meta.mode === 'flip'
      ? '后仰、反向制动，回正后关闭全部控制。'
      : '全程保持准备姿势，用可偏转喷口加速和制动。');
  $('#track').hidden = ground;
  $('#vecLegend').innerHTML = ground
    ? tint('左脚反力', blue) + tint('右脚反力', orange)
    : tint('合推力', blue) + tint('速度', orange);
  $('#end').textContent = ' / ' + fmt(extent) + ' s';
  $('#mapLabel').textContent = ground ? '支撑面俯视' : '质心轨迹 · 俯视';
  pressed('.actions [data-family]', 'family', family);
  if (location.hash !== '#' + key) history.replaceState(null, '', '#' + key);
  panels();
  plotOptions();
  plot();
  go(t);
}
function plotOptions() {
  const common = {
    power: ['关节正功 · kJ', ['累计正功', (x) => x[41], purple]],
    knee: ['膝关节 · °', ['左膝', (x) => x[18] * rad, blue], ['右膝', (x) => x[24] * rad, orange]],
    spin: ['机身角速度 · °/s', ['角速度', (x) => norm(x, 33) * rad, blue]],
  };
  metrics = ground
    ? {
        feet: [
          '法向反力 · kN',
          ['左脚', (x) => x[B] / 1000, blue],
          ['右脚', (x) => x[B + 1] / 1000, orange],
          ['总峰值', (x) => x[B + 13] / 1000, purple],
        ],
        height: [
          '离地高度 · m',
          ['质心', (x) => x[29], blue],
          ['脚底', (x) => Math.min(x[B + 11], x[B + 12]), orange],
        ],
        turn: ['偏航 · °', ['机身偏航', yaw, orange]],
        ...common,
      }
    : {
        speed: [
          '质心速率 · m/s',
          ['速率', (x) => norm(x, 30), blue],
          ['向后分量', (x) => -x[30], orange],
        ],
        valves: [
          '喷口推力 · kN',
          ['背包', (x) => push(x, 'main'), blue],
          [legLabel, (x) => push(x, 'leg'), orange],
          ['姿控', (x) => push(x, 'rcs'), purple],
        ],
        position: [
          '位移 · m',
          ['后退', (x) => -x[27], blue],
          ['向左', (x) => x[28], orange],
          ['向上', (x) => x[29], purple],
        ],
        direction: ['速度方向 · °', ['偏转角', (x) => (norm(x, 30) > 0.8 ? heading(x) : 0), blue]],
        fuel: ['等效耗剂 · kg', ['累计耗剂', (x) => x[40], orange]],
        ...common,
      };
  if (matched) {
    metrics.shoulder = ['肩俯仰 · °', ['双肩', (x) => x[7] * rad, blue]];
    metrics.hip = ['髋部 · °', ['前屈', (x) => x[15] * rad, orange], ['外展', (x) => x[16] * rad, blue]];
    if (meta.variant === 'kit')
      metrics.split = [
        '腿部推力 · kN',
        ['小腿', (x) => push(x, 'calf'), blue],
        ['足底', (x) => push(x, 'kit'), orange],
      ];
  }
  if (depleting) {
    metrics.error = ['姿态误差 · °', ['偏离指令', (x) => x.at(-3), orange]];
    metrics.shift = ['质心偏移 · cm', ['随耗剂偏移', (x) => 100 * x.at(-2), purple]];
    metrics.shoulder = ['肩俯仰 · °', ['双肩', (x) => x[7] * rad, blue]];
    metrics.fuel = [
      '剩余燃料 · kg',
      ['剩余燃料', (x) => analysis.depletion.capacity_kg - x[40], orange],
    ];
  }
  $('#metric').replaceChildren(...Object.entries(metrics).map(([k, a]) => new Option(a[0], k)));
  if (depleting) $('#metric').value = 'error';
  if (ground && meta.kind === 'jump' && meta.yaw_goal_deg) $('#metric').value = 'turn';
  chart = frames.reduce(
    (p, a) => [Math.max(p[0], -a[27]), Math.min(p[1], a[28]), Math.max(p[2], a[28])],
    [1, 0, 0],
  );
}
function context(el) {
  const c = $(el),
    scale = devicePixelRatio || 1,
    w = c.clientWidth,
    h = c.clientHeight;
  if (c.width !== Math.round(w * scale) || c.height !== Math.round(h * scale)) {
    c.width = Math.round(w * scale);
    c.height = Math.round(h * scale);
  }
  const g = c.getContext('2d');
  g.setTransform(scale, 0, 0, scale, 0, 0);
  g.clearRect(0, 0, w, h);
  return [g, w, h];
}
function plot() {
  if (!metrics) return;
  const [g, w, h] = context('#timeline'),
    series = metrics[$('#metric').value].slice(1);
  const curves = series.map(([, fn]) => frames.map(fn));
  const min = Math.min(0, ...curves.flat()),
    max = Math.max(0.001, ...curves.flat()),
    x = (t) => (t * w) / extent,
    y = (v) => h - 5 - ((h - 11) * (v - min)) / (max - min);
  $('#series').innerHTML = series.map(([label, , c]) => tint(label, c)).join('');
  const decimals = max - min < 0.01 ? 4 : max - min < 1 ? 2 : 1;
  $('#scale').textContent = fmt(min, decimals) + ' — ' + fmt(max, decimals);
  let start = 0;
  clips.forEach(([part, t], i) => {
    if (i % 2 || part === 'boost') {
      g.fillStyle = part === 'boost' ? '#1c3540' : '#182129';
      g.fillRect(x(start), 0, x(t - start), h);
    }
    if (i < clips.length - 1) {
      g.beginPath();
      g.setLineDash([2, 4]);
      g.strokeStyle = '#566c79';
      g.moveTo(x(t), 0);
      g.lineTo(x(t), h);
      g.stroke();
    }
    start = t;
  });
  g.setLineDash([]);
  g.strokeStyle = '#2c3944';
  for (let j = 0; j < 4; j++) {
    g.beginPath();
    const a = 5 + (j * (h - 10)) / 3;
    g.moveTo(0, a);
    g.lineTo(w, a);
    g.stroke();
  }
  curves.forEach((values, i) => {
    g.beginPath();
    g.strokeStyle = series[i][2];
    g.globalAlpha = i === 2 && ground ? 0.58 : 1;
    g.lineWidth = i === 2 ? 1.15 : 1.8;
    values.forEach((value, j) => {
      const a = x(frames[j].at(-1));
      if (j && $('#metric').value === 'valves') g.lineTo(a, y(values[j - 1]));
      g.lineTo(a, y(value));
    });
    g.stroke();
  });
  g.globalAlpha = 1;
}
function map(f, index) {
  const [ctx, w, h] = context('#map');
  if (!w || !h) return;
  const point = (x, y, r, c) => {
    ctx.beginPath();
    ctx.arc(x, y, r, 0, Math.PI * 2);
    ctx.fillStyle = c;
    ctx.fill();
  };
  if (ground) {
    const s = Math.min(w / 6.5, h / 4.7),
      foot = (k) => [w / 2 - f[k + 1] * s, h / 2 - f[k] * s];
    const total = f[B] + f[B + 1];
    $('#mapValue').textContent = total > 1 ? '承重' : '离地';
    ctx.save();
    ctx.translate(w / 2, h / 2);
    const angle = Math.atan2(f[B + 5] - f[B + 8], f[B + 6] - f[B + 9]);
    ctx.rotate(angle);
    ctx.strokeStyle = '#6f8493';
    ctx.setLineDash([3, 4]);
    ctx.strokeRect(-2.15 * s, -1.61 * s, 4.3 * s, 3.22 * s);
    ctx.restore();
    for (let i = 0; i < 2; i++) {
      const [x, y] = foot(B + 5 + 3 * i);
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(angle);
      ctx.fillStyle = i ? orange : blue;
      ctx.globalAlpha = 0.12 + (0.5 * f[B + i]) / Math.max(1, total);
      ctx.fillRect(-0.91 * s, -1.61 * s, 1.82 * s, 3.22 * s);
      ctx.restore();
    }
    point(...foot(27), 3, blue);
    if (total > 1) point(...foot(B + 2), 2.55, orange);
  } else {
    const s = Math.min((w - 14) / chart[0], (h - 16) / Math.max(1, chart[2] - chart[1]));
    const px = (x) => 7 - x[27] * s,
      py = (x) => h * 0.5 + ((chart[2] + chart[1]) * 0.5 - x[28]) * s;
    $('#mapValue').textContent = fmt(f[39], 0) + ' m';
    ctx.strokeStyle = '#536671';
    ctx.beginPath();
    frames.forEach((x) => ctx.lineTo(px(x), py(x)));
    ctx.stroke();
    ctx.beginPath();
    ctx.strokeStyle = blue;
    ctx.lineWidth = 1.6;
    for (let i = 0; i <= index; i++) {
      const r = frames[i];
      ctx.lineTo(px(r), py(r));
    }
    ctx.lineTo(px(f), py(f));
    ctx.stroke();
    clips.slice(0, -1).forEach(([, t]) => {
      const x = sample(t);
      point(px(x), py(x), 2.2, '#c9d7e0');
    });
    point(px(f), py(f), 3.3, orange);
  }
}
function draw() {
  const f = sample(clock),
    index = Math.min(frames.length - 1, Math.floor(clock / record.step + 1e-7));
  const group = clips.findIndex(([, end]) => end > clock + 0.00001),
    active = group < 0 ? clips.length - 1 : group;
  const clearance = Math.max(0, Math.min(f[B + 11], f[B + 12]));
  const d = ground
    ? [fmt(f[29]), fmt(yaw(f)), fmt(clearance, 3), fmt(f[41], 1)]
    : [fmt(-f[27], 1), fmt(norm(f, 30)), fmt(f[40], 1), fmt(f[41], 1)];
  all('.readouts b').forEach((e, i) => (e.textContent = d[i]));
  const val = ground ? [f[B] * 0.001, f[B + 1] * 0.001] : ['main', 'leg', 'rcs'].map((k) => push(f, k));
  const limits = ground
    ? [meta.peak_normal_kN * 0.55, meta.peak_normal_kN * 0.55]
    : [440, 120, plant.budgets.rcs_total_N * 0.001];
  all('.meter').forEach((node, i) => {
    node.querySelector('em').style.width = Math.min(100, (100 * val[i]) / limits[i]) + '%';
    node.querySelector('b').textContent = fmt(val[i], 1);
  });
  const loads = val.map((e) => e > 0.001);
  const info = ground
    ? [
        fmt(f[18] * rad, 1) + '° / ' + fmt(f[24] * rad, 1) + '°',
        loads[0] ? (loads[1] ? '双脚' : '左脚') : loads[1] ? '右脚' : '无反力',
      ]
    : depleting
      ? [fmt(f.at(-3), meta.stable ? 5 : 2) + '°', fmt(norm(f, 33) * rad, meta.stable ? 4 : 2) + ' °/s']
      : [norm(f, 30) > 0.0001 ? fmt(heading(f), 1) + '°' : '—', fmt(norm(f, 33) * rad, 1) + ' °/s'];
  all('#extra b').forEach((e, i) => (e.textContent = info[i]));
  $('#phase').textContent = phases[clips[active][0]];
  pressed('#steps button', 'step', String(active));
  $('#seek').value = (clock * 100) / extent;
  $('#needle').style.left = (clock * 100) / extent + '%';
  $('#clock').textContent = fmt(clock);
  $('#vecLegend').hidden = !stage.vectors;
  map(f, index);
  view.draw(f, index);
}
function modal(title, content) {
  play(false);
  $('#modalTitle').textContent = title;
  $('#details').innerHTML = content;
  $('#panel').showModal();
  $('#details').scrollTop = 0;
  all('[data-jump]').forEach(
    (el) =>
      (el.onclick = () => {
        $('#panel').close();
        select(el.dataset.jump);
      }),
  );
}
function table(cols, rows) {
  const line = (j, a) =>
    '<tr>' + a.map((cell) => '<' + j + '>' + cell + '</' + j + '>').join('') + '</tr>';
  return (
    '<div class="scroll"><table><thead>' +
    line('th', cols) +
    '</thead><tbody>' +
    rows.map((row) => line('td', row)).join('') +
    '</tbody></table></div>'
  );
}
function compareTiming() {
  return (
    '<section class="gate"><h3>拉开多远再转向</h3><p>前 8.04 秒相同。此后可立即转向，或再滑行、继续以九成轴向加速度直退一段时间。改变下限，比较 61 次实测中满足距离且末速最高的一次。</p>' +
    '<div class="gateInput"><label for="separation">转向前至少后撤</label><input type="range" id="separation" min="37" max="71" value="' +
    minSeparation +
    '" step="1"><output for="separation" id="minRear"></output></div>' +
    '<div class="diagram"><svg id="speedTrade" viewBox="0 0 660 192" role="img" aria-label="转向前后退距离与最终速度"></svg></div>' +
    '<div class="gateChoice"><div id="recommend" aria-live="polite"></div><button id="usePlan" data-jump="turn_now"></button></div>' +
    '<div class="gateLegend">' +
    tint('滑行', blue) +
    tint('保持加速', orange) +
    '<span>每点一次仿真，点选回放</span></div>' +
    '<p>同为 22.8 秒，水平偏转 30°、上仰 15°，最后 2 秒两组推进器满推。该组采用正向滚转与 58° 的附加转角。下表的三轴脱离采用反向滚转和不同的转角曲线。</p></section>'
  );
}
function drawTiming() {
  const data = analysis.retreat.timing;
  const eligible = data.filter((x) => x.separation_m >= minSeparation);
  const best = eligible.reduce((a, b) => (a.final_speed_m_s >= b.final_speed_m_s ? a : b));
  $('#minRear').textContent = minSeparation + ' m';
  $('#recommend').innerHTML =
    '<b>' +
    name(best.id) +
    '</b>　' +
    fmt(best.turn_s) +
    ' s 时已退 ' +
    fmt(best.separation_m) +
    ' m<br>末速 ' +
    fmt(best.final_speed_m_s) +
    ' m/s　耗剂 ' +
    fmt(best.fuel_kg, 1) +
    ' kg';
  $('#usePlan').dataset.jump = best.id;
  $('#usePlan').textContent = '回放所选动作 →';
  const rx = (x) => 56 + (572 * (x - 35)) / 38,
    ry = (y) => 153 - (y - 104) * 6;
  let svg = '<text x="8" y="13">末速 m/s</text>';
  for (const y of [104, 108, 112, 116, 120, 124])
    svg +=
      '<path d="M56 ' +
      ry(y) +
      'H628"/><text x="45" y="' +
      (ry(y) + 4) +
      '" text-anchor="end">' +
      y +
      '</text>';
  for (const x of [35, 40, 45, 50, 55, 60, 65, 70])
    svg += '<text x="' + rx(x) + '" y="175" text-anchor="middle">' + x + '</text>';
  svg += '<text x="643" y="175" text-anchor="end">m</text>';
  svg +=
    '<rect x="56" y="23" width="' +
    (rx(minSeparation) - 56) +
    '" height="130" fill="#8996a5" opacity=".09"/><line x1="' +
    rx(minSeparation) +
    '" y1="20" x2="' +
    rx(minSeparation) +
    '" y2="157" stroke="#bac8d8" stroke-dasharray="5 4"/>';
  for (const row of data) {
    const x = rx(row.separation_m),
      y = ry(row.final_speed_m_s);
    if (row.id === best.id)
      svg +=
        '<circle cx="' + x + '" cy="' + y + '" r="7.2" fill="none" stroke="white" stroke-width="1.4"/>';
    svg +=
      '<circle data-trial="' +
      row.id +
      '" cx="' +
      x +
      '" cy="' +
      y +
      '" r="' +
      (row.id === best.id ? 4.1 : 3) +
      '" fill="' +
      (row.level ? orange : blue) +
      '" opacity="' +
      (row.separation_m < minSeparation ? 0.27 : 1) +
      '"><title>' +
      name(row.id) +
      ' · ' +
      fmt(row.separation_m) +
      ' m / ' +
      fmt(row.final_speed_m_s) +
      ' m/s</title></circle>';
  }
  $('#speedTrade').innerHTML = svg;
}

function compareLayouts(jump) {
  const rows = sameGate.map((k) => {
    const d = cases[k].meta;
    return [
      jump(k),
      d.tilt_deg,
      fmt(d.axial_accel_m_s2, 3),
      fmt(d.speed_m_s),
      fmt(d.exit_course.min_radius_m, 1),
      fmt(d.fuel_kg, 1),
      fmt(d.work_kJ, 1),
    ];
  });
  const matrix = sameGate.map((k) => [
    name(k),
    ...sameGate.map((pose) =>
      fmt(analysis.layouts.static.find((v) => v.id === k && v.pose === pose).axial_kN, 1),
    ),
  ]);
  return (
    '<h3>从同一位置以相同速度转向</h3><p>三种布局都在 11.2 秒时退到正后方 60 米，以 24 m/s 开始转向。侧转 30°、上仰 15°，机身滚转 180°。最后两秒背包 440 kN 与腿部合计 120 kN 全开，25.2 秒关机，再漂移两秒。</p>' +
    table(['试飞', '后仰 °', '末段 m/s²', '末速 m/s', '最小半径 m', '耗剂 kg', '正功 kJ'], rows) +
    '<p>两台扎古共用同一组关节动作。改装型将小腿的一半推力额度调到脚底。各机按自己的偏转角配平，末速还取决于转弯过程中积累的冲量。</p><h3>换成另一台机体的姿势会怎样</h3>' +
    table(['可用轴向推力 kN', 'RX 116°', '扎古 167°', '改装 162.5°'], matrix) +
    '<p>静止配平，关掉小姿控喷口。每列规定上身后仰角及四肢构型，各喷口可独立调向。零表示在零力矩、无横推和安全喷流锥要求下无法沿指定方向持续加速。</p>'
  );
}
function compareFuel(jump) {
  const rows = changing.map((id) => {
    const m = cases[id].meta;
    return [
      jump(id),
      fmt(m.shoulder_deg, 1),
      fmt(m.speed_m_s),
      fmt(m.fuel_kg, 1),
      fmt(m.velocity_error_deg, m.stable ? 5 : 2),
      fmt(m.cut_rate_deg_s, m.stable ? 6 : 2),
      fmt(m.end_angle_deg, m.stable ? 5 : 2),
    ];
  });
  return (
    '<h3>燃料与配平</h3><p>三种储箱布置下都从同一 60 吨状态开始。每消耗一部分燃料，就更新对应刚体的质量、质心与惯量。原时序组重放定质量三轴脱离的开阀记录，仅保留关节伺服。动态配平组重新规划、摆臂并反馈调节喷口。</p>' +
    table(['试飞', '肩俯仰 °', '末速 m/s', '耗剂 kg', '航向误差 °', '关机 °/s', '漂移后偏差 °'], rows) +
    '<p>航向误差比较关机速度与目标出口方向。最后一列是 2 秒断控结束时的机身姿态误差。背包储箱原时序组在 24.71 秒触及膝关节限位。点击表内动作可回放，并在同一时刻切换对照。</p>'
  );
}
function compare() {
  const jump = (n) => '<button data-jump="' + n + '">' + name(n) + '</button>';
  if (ground) {
    const rows = menus.surface[1].map((k) => {
      const d = cases[k].meta;
      return [
        jump(k),
        fmt(d.settings.g, 3),
        fmt(d.air_s || 0, 3),
        fmt(d.turn_in_air_deg || 0, 3),
        fmt(d.work_kJ, 1),
        fmt(d.peak_normal_kN, 1),
        fmt(100 * d.torque_fraction, 1) + '%',
        fmt(d.hold_deg, 3),
      ];
    });
    modal(
      '低重力地表 · 姿态与承重',
      '<p>双脚交换承重时，地面提供外力和力矩。起跳后，以足底法向反力连续为零的最长区间计算空中转角。所有地表试验均关闭喷口。</p>' +
        table(
          ['动作', 'g (m/s²)', '腾空 s', '空中转角 °', '正功 kJ', '峰值 kN', '力矩占比', '落稳误差 °'],
          rows,
        ) +
        '<p>转角与落稳误差分别是偏航角变化和末半秒内的最大三维姿态误差。地面为水平刚性平面，采用有柔顺性的单向接触模型。没有碎石、坡度、下陷或结构冲击损伤。</p><h3>把空中动作推迟一点</h3><p>同样选择 15°，起跳速度从 2.27 调到 2.32 m/s，额外摆腿推迟 0.05 s。摆腿期间最低净空增至 ' +
        fmt(cases.clear.meta.min_stroke_clearance_m * 100, 1) +
        ' cm，地面峰值载荷也随之上升。</p><h3>步长对峰值地面反力的影响</h3><p>峰值对接触离散化较敏感。以下数据来自当前选择的动作。平衡控制和关节指令不变，每行都从静止独立复算。</p>' +
        table(
          ['步长 ms', '峰值 kN', '峰值倍重', '空中转角 °', '正功 kJ'],
          analysis.surface.step_sweep[key].map((d) => [
            fmt(1000 * d.step_s, 3),
            fmt(d.peak_normal_kN),
            fmt(d.peak_weight, 3),
            fmt(d.turn_in_air_deg || 0, 4),
            fmt(d.work_kJ, 2),
          ]),
        ),
    );
    return;
  }
  if (family === 'stop') {
    const rows = analysis.retreat.distances_m.map((d) => {
      const a = 'direct_' + d,
        b = 'flip_' + d,
        straight = cases[a].meta,
        flip = cases[b].meta;
      return [
        d,
        jump(a),
        fmt(straight.total_s),
        fmt(straight.fuel_kg, 1),
        jump(b),
        fmt(flip.total_s),
        fmt(flip.fuel_kg, 1),
        '<span style="color:' +
          (straight.total_s > flip.total_s ? blue : orange) +
          '">' +
          fmt(straight.total_s - flip.total_s) +
          '</span>',
      ];
    });
    modal(
      '同一起终姿态 · 后退到指定位置并停稳',
      '<p>表中用时含 1.6 秒精调。随后关闭所有控制漂移 2 秒，检查残余速度和姿态。节时为直立用时减去翻转用时，正值表示翻转较快。</p>' +
        table(['距离 m', '直立', '用时 s', '耗剂 kg', '翻转', '用时 s', '耗剂 kg', '节时 s'], rows) +
        '<p>每个横向坐标限制在 ±3.95 m 内。直立方案只调喷口，翻转方案在 99 组分段时长中筛选。28 到 29 米之间的交叉点仅属于这组轨迹和硬件假设。</p>',
    );
    return;
  }
  if (matched) {
    modal('同距转向 · 布局与配平', compareLayouts(jump));
    return;
  }
  if (depleting) {
    modal(
      '转向脱离 · 同一动作的储箱对照',
      compareFuel(jump) +
        '<h3>对照基准</h3><p>' +
        jump('arc') +
        ' 按 60 吨定质量飞行。变质量试验保持同一姿态指令与动作时长，改变供油位置和配平策略。曲线中的质心偏移是当前质心与同一姿势下满载质心之间的距离。</p>',
    );
    return;
  }
  modal(
    '连续脱离 · 距离与速度',
    compareTiming() +
      compareLayouts(jump) +
      '<h3>其他脱离动作</h3><p>每个方案都从静止起步，保持后退速度非负。转身前限制侧移和垂向偏移，转身后可沿指定新方向脱离。最后 2 秒主喷口与脚底全部满推，随后关闭全部控制 2 秒。</p>' +
      table(
        ['动作', '用时 s', '转向前 m', '转角 °', '末速 m/s', '后退 m', '耗剂 kg', '正功 kJ'],
        menus.escape[1].map((k) => {
          const d = cases[k].meta;
          return [
            jump(k),
            fmt(d.total_s),
            k === 'dash' ? '—' : fmt(d.stages[1].rear_m),
            fmt(d.exit_course?.total_angle_deg || 0),
            fmt(d.stages.at(-1).speed_m_s),
            fmt(d.rear_m, 1),
            fmt(d.fuel_kg, 1),
            fmt(d.work_kJ, 1),
          ];
        }),
      ) +
      '<h3>转角按质心速度计算</h3><p>直线滚转时，机身绕世界 X 轴转过 180°，速度方向最后仍是原后方。三轴脱离需让合力先朝航向外侧偏转，积累横向冲量，最后与新速度方向对齐。没有把速度矢量随机身一起旋转。</p><p>屈膝与省去收腿这两行使用相同分段时长，比较在相同时间内能拉开多远。其余方案持续时间不同。</p>' +
      compareFuel(jump),
  );
  $('#separation').oninput = (e) => {
    minSeparation = +e.target.value;
    drawTiming();
  };
  $('#speedTrade').onclick = (e) => {
    const id = e.target.dataset.trial;
    if (timing.has(id)) {
      $('#panel').close();
      select(id);
    }
  };
  drawTiming();
}
function help() {
  const fine = meta.fine;
  modal(
    '坐标、控制与验证',
    '<h3>如何读回放</h3><p>初始正面为 +X，左侧为 +Y，上方为 +Z。后退距离为 −X 分量。橙色表示速度方向，青色表示推力方向，箭长用于辨认方向。俯视图横轴向右代表后退距离增加。机体朝向、推力和速度可以各不相同。</p><p>地表场景中，青色和橙色箭头分别表示左脚、右脚的法向反力。俯视图中两块矩形近似表示脚底，青点表示质心投影，橙点表示压力中心。连续无反力期间没有压力中心。反力图的总峰值取每个 20 ms 区间的原始数据峰值。</p><h3>动力学模型</h3><p>裸机 18 m、60 t，20 个关节。背包允许偏转 15°，小腿与脚底允许 10°，转速上限分别为 30 与 45 °/s。比冲统一假设为 220 s，按冲量折算耗剂。燃料与配平组从 60 吨中逐步扣除耗剂，储箱初始容量 4.5 吨，忽略晃动和管路输运。其他飞行组在积分时质量固定。关节正功按各轴正机械功相加，未考虑回收、电机效率、热与结构损伤。</p><p>MuJoCo 仅施加铰链力矩、喷口推力和地表接触，机身自由运动。' +
      (ground
        ? '地表使用 0.25 ms 步长，并用 0.125 ms 复算。当前末段姿态误差为 ' +
          fmt(meta.hold_deg, 4) +
          '°，复算 ' +
          fmt(fine.hold_deg, 4) +
          '°。地表附近按实际脚底高度校正外观位置，最大偏移 ' +
          fmt(meta.max_registration_m, 2) +
          ' m。'
        : depleting
          ? '变质量组以 10 ms 及 5 ms 步长计算，关机姿态误差分别为 ' +
            fmt(meta.cut_angle_deg, 6) +
            '° 与 ' +
            fmt(fine.cut_angle_deg, 6) +
            '°。'
          : '飞行控制以 25 Hz 更新，动力学步长为 10 ms 和 5 ms。两次停喷后的速度偏差分别为 ' +
            meta.velocity_error_m_s.toExponential(1) +
            ' 和 ' +
            fine.velocity_error_m_s.toExponential(1) +
            ' m/s。') +
      ' 力学模型视图显示物理模型。扎古装甲保留持物偏角并压缩右肩部分行程，查看实际关节位置请用力学模型视图。</p><h3>外观来源</h3><p>来自工作区的 <a href="https://sketchfab.com/3d-models/the-origingundamthe-origin-ver-b1fbcc97214a431bbc024f7bc929c41a" target="_blank" rel="noreferrer">Gundam (THE ORIGIN ver) · みそ太郎</a> 和 <a href="https://sketchfab.com/3d-models/red-zaku-2c4bbfc7eddb4ae7b66ace25d8929863" target="_blank" rel="noreferrer">Red Zaku · wintrez</a>，<a href="https://creativecommons.org/licenses/by/4.0/" target="_blank" rel="noreferrer">CC BY 4.0</a>，重新绑定与配色照明。此处为独立的假设试验。</p>',
  );
}
function csv() {
  const head = [
    'time_s',
    'x_m',
    'y_m',
    'z_m',
    'vx_m_s',
    'vy_m_s',
    'vz_m_s',
    'wx_rad_s',
    'wy_rad_s',
    'wz_rad_s',
    'Fx_N',
    'Fy_N',
    'Fz_N',
    'arc_m',
    'fuel_kg',
    'work_kJ',
    'base_x',
    'base_y',
    'base_z',
    'qw',
    'qx',
    'qy',
    'qz',
    ...plant.joints.map((j) => j.name + '_rad'),
  ];
  const additional = ground
    ? [
        'normal_l_N',
        'normal_r_N',
        'cop_x_m',
        'cop_y_m',
        'cop_z_m',
        'foot_l_x',
        'foot_l_y',
        'foot_l_z',
        'foot_r_x',
        'foot_r_y',
        'foot_r_z',
        'lowest_l_m',
        'lowest_r_m',
        'peak_N',
      ]
    : ports
        .map((p) => p.name + '_N')
        .concat(meta.gimbal.names.flatMap((n) => ['x', 'y', 'z'].map((u) => n + '_axis_' + u)));
  if (depleting) additional.push('mass_kg', 'attitude_error_deg', 'com_shift_m');
  const rows = [head.concat(additional).join(',')];
  for (const a of frames)
    rows.push(
      [
        fmt(a.at(-1), 4),
        ...a.subarray(27, 42),
        ...a.subarray(0, 27),
        ...a.subarray(ground ? B : 42, ground ? B + 14 : a.length - 1),
      ].join(','),
    );
  const el = document.createElement('a');
  el.href = URL.createObjectURL(new Blob([rows.join('\n') + '\n'], { type: 'text/csv' }));
  el.download = 'ambac_' + key + '.csv';
  el.click();
  setTimeout(() => URL.revokeObjectURL(el.href), 5000);
}
function bind() {
  for (const [lab, keys] of Object.values(menus)) {
    const group = document.createElement('optgroup');
    group.label = lab;
    for (const n of keys) group.append(new Option(name(n), n));
    $('#tasks').append(group);
  }
  $('#tasks').onchange = () => select($('#tasks').value);
  $('#play').onclick = () => play(!playing);
  $('#rewind').onclick = () => go(0);
  $('#opsTab').onclick = () => go(0);
  $('#metric').onchange = plot;
  $('#seek').oninput = () => go((extent * +$('#seek').value) / 100);
  $('#rate').onchange = () => (rate = +$('#rate').value);
  $('#home').onclick = () => {
    stage.home();
    draw();
  };
  $('#track').onclick = () => {
    stage.plumes = !stage.plumes;
    $('#track').setAttribute('aria-pressed', stage.plumes);
    draw();
  };
  $('#vectors').onclick = () => {
    stage.vectors = !stage.vectors;
    $('#vectors').setAttribute('aria-pressed', stage.vectors);
    draw();
  };
  $('#other').onclick = () =>
    select(peer, Math.min(clock, cases[peer].meta.total_s + (depleting || matched ? 2 : 0)));
  $('#help').onclick = help;
  $('#survey').onclick = compare;
  $('#data').onclick = csv;
  $('#close').onclick = () => $('#panel').close();
  $('#full').onclick = () =>
    document.fullscreenElement
      ? document.exitFullscreen()
      : document.documentElement.requestFullscreen?.();
  all('[data-family]').forEach(
    (e) =>
      (e.onclick = () => {
        const group = e.dataset.family;
        if (group === family) compare();
        else select({ escape: 'arc', stop: 'flip_60', surface: 'left' }[group]);
      }),
  );
  bindDisplay($('#looks'), (look) => {
    stage.look = look;
    draw();
  });
  all('#cameras button').forEach((e) => (e.onclick = () => cam(e.dataset.cam)));
  document.addEventListener('keydown', (e) => {
    if ($('#panel').open || e.target.matches('input,select,textarea')) return;
    if (e.code === 'Space') {
      e.preventDefault();
      play(!playing);
    }
    if (['ArrowLeft', 'ArrowRight'].includes(e.code)) {
      e.preventDefault();
      go(clock + (e.code === 'ArrowLeft' ? -0.1 : 0.1));
    }
  });
  window.addEventListener('hashchange', () => {
    const n = location.hash.slice(1);
    if (Object.hasOwn(cases, n)) select(n);
  });
  new ResizeObserver(() => {
    stage.resize();
    plot();
  }).observe($('#scene'));
}
function tick(now) {
  if (playing) {
    clock = Math.min(extent, clock + Math.max(0, now - last) * 0.001 * rate);
    if (clock >= extent) play(false);
    draw();
  } else if (stage.dirty) draw();
  last = now;
  requestAnimationFrame(tick);
}
async function main() {
  view = await openStage($('#scene'), bundle);
  stage = view.stage;
  bind();
  const hash = location.hash.slice(1);
  const id = Object.hasOwn(cases, hash) ? hash : 'arc';
  select(id, 0);
  if (id === 'arc') {
    go(7.84);
    first = true;
  }
  $('#loading').hidden = true;
  window.opLab = {
    select,
    stage,
    go,
    draw,
    cam,
    play,
    sample,
    cases,
    prepare: prepareOperations,
    compare(lab, W, H) {
      return prepareComparison(lab, W, H, (id) => {
        select(id);
        const [a, r, last, column] = [frames, record, extent, B];
        return (t) => {
          const f = interpolate(t, a, r, last, column, false);
          view.activate(r);
          view.draw(f, 0, true);
          return f;
        };
      });
    },
    get key() {
      return key;
    },
    get time() {
      return clock;
    },
    get meta() {
      return meta;
    },
    get extent() {
      return extent;
    },
    get frames() {
      return frames;
    },
    get active() {
      return playing;
    },
  };
  requestAnimationFrame(tick);
}
main().catch((e) => {
  $('#loading span').textContent = '无法载入 · ' + e.message;
  console.error(e);
});
