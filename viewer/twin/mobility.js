import { Globe, unpack } from './globe.js';
import { labels, layouts, layout } from './panel.js';

const $ = (s) => document.querySelector(s),
  all = (s) => Array.from(document.querySelectorAll(s));
const bundle = JSON.parse($('#payload').textContent);
$('#payload').remove();
const { fields, missions, circles, turns, grid } = bundle;
const names = { ...layouts, zeong: '吉翁号', ball: '铁球', oggo: '食人魔' };
const stances = {
  design_nominal: '机设标定 · 姿控 10%',
  design_feed05: '机设标定 · 姿控 5%',
  design_feed15: '机设标定 · 姿控 15%',
  design_alternate: '机设标定 · 48,500 kgf',
  design_slanted: '机设标定 · 斜置背喷',
  design_deployed: '机设标定 · 展臂',
  ready: '共用对照 · 准备姿势',
  mount_ready: '外观测量 · 原基准',
  mount_angle: '外观测量 · 仅角度',
  mount_position: '外观测量 · 仅位置',
  mount_projected: '外观测量 · 仅平面',
  mount_uniform: '外观测量 · 等比缩放',
  mount_observed: '外观测量 · 按机设缩放',
  omni: '全向待机',
  steered: '矢量待机',
  arm_only: '单臂移盾',
  guard: '正面护胸',
  escort: '偏置前护',
  high: '高位护头',
  loaded: '持盾与步枪',
  separating: '已抛盾 · 仍遮挡',
  retained: '仅步枪 · 盾已飞离',
  bare: '持握姿势 · 无装备',
  fold: '收臂',
  extend: '伸直基准',
  diagonal: '同向偏转 45°',
  up: '同向偏转 90°',
  split: '差动 ±45°',
  diverge: '单侧偏转 90°',
  matched: '统一姿控占比 4.11%',
  feed05: '姿控占比 5%',
  feed15: '姿控占比 15%',
  lighter_arms: '机械臂质量 ×0.5',
  heavier_arms: '机械臂质量 ×1.5',
  cant: '后侧主喷倾斜 27°',
  mass: '全备质量 59 t',
};
const axis = {
  forward: '前',
  back: '后',
  left: '左',
  right: '右',
  up: '上',
  down: '下',
  weak: '最弱',
  peak: '最强',
};
const fmt = (v, n = 2) => (v == null || !Number.isFinite(+v) ? '—' : (+v).toFixed(n));
const percent = (v) => fmt(v, 1) + '%';
const f = (key, pose, delay) => fields[[key, pose, delay].join('_')];
const seq = Object.keys(names),
  podKeys = seq.slice(3);
function pressed(selector, kind, id) {
  for (const el of all(selector + ' button'))
    el.setAttribute('aria-pressed', String(el.dataset[kind] === String(id)));
}
function bind(selector, kind, fn) {
  for (const el of all(selector + ' button')) el.onclick = () => fn(el.dataset[kind]);
}
function opts(selector, pairs, selected) {
  const el = $(selector);
  el.replaceChildren(...pairs.map(([v, label]) => new Option(label, v, false, v === selected)));
}
function save(rows, name) {
  const csv = rows
    .map((row) =>
      row
        .map((v) =>
          v == null
            ? ''
            : String(v).includes(',')
              ? '"' + String(v).replaceAll('"', '""') + '"'
              : String(v),
        )
        .join(','),
    )
    .join('\r\n');
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob(['\uFEFF' + csv], { type: 'text/csv;charset=utf-8' }));
  a.download = name + '.csv';
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1200);
}
function table(selector, heads, rows) {
  $(selector).innerHTML =
    '<table><thead><tr>' +
    heads.map((v) => '<th>' + v + '</th>').join('') +
    '</tr></thead><tbody>' +
    rows
      .map(
        (row) =>
          '<tr ' +
          (row.props || '') +
          '>' +
          (row.cells || row).map((v) => '<td>' + v + '</td>').join('') +
          '</tr>',
      )
      .join('') +
    '</tbody></table>';
}
const series = ['#6ddfee', '#ffae68', '#bbabf2', '#7cdea8', '#ffc969', '#a4bff2'];
function legend(keys) {
  return keys.map((k, i) => '<span style="--c:' + series[i] + '">' + k + '</span>').join('');
}
let field,
  probe = 'forward',
  mode = 'sphere',
  delay = 500,
  pose = 'design_nominal',
  key = 'rx78',
  ring = 'ready',
  tab = 'field';
const direction = (idx) => globe.dirs.subarray(idx * 3, idx * 3 + 3);
const globe = new Globe(grid, (id) => {
  if (probe !== id) {
    probe = id;
    inspect();
  }
});
mode = globe.mode;
const weights = unpack(grid.weight);
function values(item) {
  if (!item.raw) {
    item.raw = unpack(item.values);
    delete item.values;
  }
  return item.raw;
}
function inspect() {
  const known = typeof probe === 'string' ? field.tests[probe] : null,
    d = known ? known.axis : direction(probe),
    a = known ? known.a : values(field)[probe],
    idx = known ? globe.nearest(...d) : probe,
    az = (Math.atan2(d[1], d[0]) * 180) / Math.PI,
    elev = (Math.asin(Math.min(1, Math.max(-1, d[2]))) * 180) / Math.PI;
  globe.aim(d, a);
  $('#pickName').textContent = known ? axis[probe] + '方向' : '采样方向';
  $('#pickValue').innerHTML = '<b>' + fmt(a, 3) + '</b><small>m/s²</small>';
  $('#pickDirection').textContent =
    '方位 ' + (Math.abs(elev) > 89.99 ? '—' : fmt(az, 1) + '°') + '　仰角 ' + fmt(elev, 1) + '°';
  pressed('#pick', 'axis', probe);
  $('#compareLabel').textContent =
    '采样方向　[' + Array.from(direction(idx), (v) => fmt(v, 2)).join(', ') + ']';
  all('#comparison tbody tr').forEach(
    (el) => (el.cells[2].textContent = fmt(values(fields[el.dataset.key])[idx], 3)),
  );
}
function compare() {
  const base = pose.startsWith('design_')
    ? 'design_nominal'
    : pose.startsWith('mount_')
      ? 'mount_ready'
      : 'ready';
  const rows = seq
    .filter((k) => f(k, base, delay))
    .map((k) => {
      let other = f(k, pose, delay) || f(k, base, delay);
      if (
        base === 'ready' &&
        k !== key &&
        !['matched', 'feed05', 'feed15', 'lighter_arms', 'heavier_arms'].includes(pose)
      )
        other = f(k, 'ready', delay);
      return {
        props: 'data-key="' + other.id + '"' + (k === key ? ' class="active"' : ''),
        cells: [
          '<button>' + names[k] + '</button>',
          stances[other.pose] + ' · ' + (delay ? delay / 1000 + ' s' : '固定'),
          '',
          ...['min_m_s2', 'median_m_s2', 'mean_m_s2', 'max_m_s2'].map((v) => fmt(other[v], 3)),
          percent(other.area_05_pct),
          fmt(other.ratio, 1) + '×',
        ],
      };
    });
  table(
    '#comparison',
    ['布局', '姿势与预转', '同向 m/s²', '最弱', '中位', '均值', '最强', '≥ 0.5 m/s²', '强弱比'],
    rows,
  );
  all('#comparison tr[data-key]').forEach(
    (el) =>
      (el.onclick = () => {
        const c = fields[el.dataset.key];
        change(c.key, c.pose);
        window.scrollTo({ top: 0, behavior: 'smooth' });
      }),
  );
}
function refresh() {
  field = f(key, pose, delay);
  pressed('#delays', 'delay', delay);
  pressed('#modes', 'mode', mode);
  $('#weight').textContent = fmt(field.mass_kg / 1000, 1) + ' t · m/s²';
  $('#summary').innerHTML = [
    ['最弱方向', 'min_m_s2'],
    ['最强方向', 'max_m_s2'],
    ['方向中位数', 'median_m_s2'],
    ['方向均值', 'mean_m_s2'],
  ]
    .map(([t, k]) => '<div class="v"><span>' + t + '</span><b>' + fmt(field[k], 3) + '</b></div>')
    .join('');
  $('#thresholds').innerHTML = [
    ['0.25', '025'],
    ['0.50', '05'],
    ['1.00', '1'],
    ['2.00', '2'],
  ]
    .map(([t, s]) => {
      const v = field['area_' + s + '_pct'];
      return (
        '<div class="meter"><span>≥ ' +
        t +
        '</span><div><i style="width:' +
        v +
        '%"></i></div><b>' +
        percent(v) +
        '</b></div>'
      );
    })
    .join('');
  const special = {
    arm_only: '仅上肢移盾。躯干自然转过 15.36°，这里测量相对于新机身朝向的加速度。',
    guard: '髋膝协同，胸前表面的投影覆盖率 85.8%。肩侧喷流恢复净空，两枚胸部喷口被挡住。',
    escort: '盾面偏置，覆盖胸部的 65.8% 和头部的 99.3%。一枚胸部喷口受挡。',
    high: '高举盾牌，头部覆盖率 96.9%，胸部覆盖率 18.1%。肩侧与胸部喷口均可用。',
    loaded: '左手持 3 t 盾，右手持 1.5 t 步枪。盾牌挡住左肩的侧喷口。',
    separating: '离手 1 秒时的瞬时构型。左肩喷流仍受遮挡，漂移中的盾没有计入机体质量。',
    retained:
      '只保留步枪。配合抛盾后约 ' +
      fmt(bundle.shoulder.balanced.clear_after_release_s) +
      ' 秒，盾牌离开左肩喷流范围。',
    bare: '使用相同持握姿势，移除两件装备，用来区分载荷与关节姿势的影响。',
    steered: '三种人形布局共用一个姿势，搜索目标是允许预转时提高最弱方向加速度。',
    omni: '按固定喷口优化的共用待机姿势，保留肘、膝关节行程。',
  };
  const extra = field.blocked.length ? ' 已禁用 ' + field.blocked.length + ' 个受遮挡喷口。' : '';
  const fit = pose.startsWith('design_'),
    measured = pose.startsWith('mount_');
  const info = bundle.catalog[key];
  if (fit) {
    const datum = info.width_m
      ? [info.length_m, info.width_m, info.height_m].join(' × ')
      : info.height_m.toFixed(1);
    special[pose] = info.datum + ' ' + datum + ' m。' + info.note + extra;
    if (pose === 'design_alternate')
      special[pose] = '备选总推力取 48,500 kgf，与标称试验的 51,600 kgf 对照。' + extra;
    if (pose === 'design_slanted')
      special[pose] = '仅将两只背喷的反力轴从竖直转向前方 46.3°，口心和四只腹喷保持不变。' + extra;
    if (pose === 'design_deployed')
      special[pose] =
        '展臂后外包长 20.9 m、宽 14.7 m、高 14.2 m。长高来自侧视图估计，未计展开过程。' + extra;
  } else if (measured) {
    special[pose] = '单独检验外观喷口位置与朝向的影响。沿用早期六轴对照的刚体和载荷。' + extra;
  }
  const target = key === 'kit' ? 'zaku' : key;
  const posture = pose === 'design_deployed' ? 'oggo_deployed' : target;
  const stats = bundle.designTurns[posture];
  $('#fitCase').href = '#' + target + '_design_nominal_500';
  $('#fitCase').textContent = fit ? '机设标定 · 基准' : '查看机设标定';
  $('#fitCase').onclick = () => change(target, 'design_nominal');
  $('#fitLink').href = 'profiles.html#play/' + posture + '/ambac/blocks';
  $('#exitLink').href =
    'profiles.html#play/' + posture + '/depart/blocks' + (pose === 'design_slanted' ? '/ball_slanted' : '');
  $('#fitLink').textContent = '1° 转向复核  ↗';
  $('#fitTip').textContent =
    names[target] +
    (pose === 'design_deployed' ? ' · 展臂' : '') +
    '　标定构型 26 轴中位数　关节 ' +
    fmt(stats.ambac.median_time_s) +
    ' s　喷口 ' +
    fmt(stats.rcs.median_time_s) +
    ' s';
  $('#warning').textContent =
    special[pose] ||
    (podKeys.includes(key)
      ? (field.reference
          ? '主推占标称总推力的 90%，姿控共享其余 10%。'
          : '参数敏感性试验仅提供 0.5 s 预转工况。') + extra
      : '固定躯干和关节角，约束质心合力矩为零。喷口可独立调节出力，预转从安装中立轴开始。');
  $('#usage').textContent =
    '全部加速度以 m/s² 计。最强、最弱方向单独求界。中位数和覆盖率使用 ' +
    grid.count.toLocaleString('en-US') +
    ' 个方向加权。' +
    (fit
      ? '机设组各用独立尺寸和质量。基准姿控占比 10%，可切换为 5% 或 15%。预转时间统一为 0.5 s。'
      : measured
        ? '同一机体可在菜单中选原基准或外观测量值。各机体之间的结构不同。'
        : '共用对照的人形姿控供给占 4.11%，无腿模型基准取 10%，可在姿势菜单统一占比。');
  $('#resolution').textContent = grid.count.toLocaleString('en-US') + ' 个方向';
  globe.set(values(field), field.max_m_s2, mode);
  compare();
  inspect();
}
function change(k, p) {
  key = k;
  pose = f(k, p, 500)
    ? p
    : p.startsWith('design_') && f(k, 'design_nominal', 500)
      ? 'design_nominal'
      : p.startsWith('mount_') && f(k, 'mount_ready', 500)
        ? 'mount_ready'
        : 'ready';
  $('#vehicle').value = key;
  opts(
    '#stance',
    Object.entries(stances).filter(([v]) => f(key, v, 500)),
    pose,
  );
  if (!f(key, pose, delay)) delay = 500;
  for (const b of all('#delays button')) b.disabled = !f(key, pose, b.dataset.delay);
  refresh();
}
opts('#vehicle', Object.entries(names), key);
$('#vehicle').onchange = (e) => change(e.target.value, pose);
$('#stance').onchange = (e) => change(key, e.target.value);
$('#pick').innerHTML = Object.entries(axis)
  .map(([k, v]) => '<button data-axis="' + k + '">' + v + '</button>')
  .join('');
bind('#pick', 'axis', (n) => {
  probe = n;
  inspect();
});
bind('#delays', 'delay', (d) => {
  delay = +d;
  refresh();
});
bind('#modes', 'mode', (m) => {
  mode = m;
  pressed('#modes', 'mode', m);
  globe.set(values(field), field.max_m_s2, m);
});
$('#reset').onclick = () => globe.home();
$('#download').onclick = () =>
  save(
    [
      ['nx', 'ny', 'nz', 'weight', 'acceleration_m_s2'],
      ...Array.from(values(field), (a, i) => [...direction(i), weights[i], a]),
    ],
    field.id,
  );

// Measurements, not reference curves. Shared time axis for all compared cases.
const metrics = {
  1: '质心速度 · m/s',
  2: '合加速度 · m/s²',
  3: '法向加速度 · m/s²',
  4: '轨迹半径 · m',
  5: '机身角速度 · °/s',
  6: '等效耗剂 · kg',
  7: '关节正功 · kJ',
  8: '累计航程 · m',
};
let current = [],
  metric = 1,
  tEnd = 1,
  experiment = 'vector_fast';
const width = missions.columns.length;
function curveOf(m) {
  if (!m.samples) {
    const raw = unpack(m.curve);
    m.samples = Array.from({ length: raw.length / width }, (_, i) =>
      raw.subarray(i * width, (i + 1) * width),
    );
    delete m.curve;
  }
  return m.samples;
}
function valueAt(m, t) {
  if (t > m.total_s + 1e-4) return null;
  const path = curveOf(m);
  let low = 0,
    high = path.length - 1;
  while (high - low > 1) {
    const mid = (low + high) >> 1;
    if (path[mid][0] < t) low = mid;
    else high = mid;
  }
  const a = path[low],
    b = path[high];
  if (metric === 4 && (!a[metric] || !b[metric])) return null;
  return a[metric] + (b[metric] - a[metric]) * Math.min(1, Math.max(0, (t - a[0]) / (b[0] - a[0])));
}
function ruler(max) {
  const tick = 10 ** Math.floor(Math.log10(max || 1));
  return [1, 1.25, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10].find((k) => tick * k >= max - 1e-8) * tick;
}
function linechart() {
  if (!current.length || tab !== 'mission') return;
  const canvas = $('#linechart'),
    w = canvas.clientWidth,
    h = canvas.clientHeight,
    d = Math.min(2, devicePixelRatio || 1);
  if (!w || !h) return;
  canvas.width = w * d;
  canvas.height = h * d;
  const c = canvas.getContext('2d');
  c.scale(d, d);
  const l = w < 600 ? 44 : 61,
    r = 18,
    top = 25,
    bot = 33;
  const t = (+$('#scrub').value * tEnd) / 10000;
  let max = 0.01;
  for (const m of current) for (const a of curveOf(m)) max = Math.max(a[metric], max);
  const cut = metric === 4 && max > 100;
  if (cut) max = 100;
  max = ruler(max);
  const X = (u) => l + ((w - l - r) * u) / tEnd,
    Y = (v) => top + (h - top - bot) * (1 - v / max);
  c.font = '11px "Liberation Mono",monospace';
  c.fillStyle = '#a8bdcc';
  c.lineWidth = 1;
  c.strokeStyle = '#2b3944';
  function line(x, y, u, v) {
    c.beginPath();
    c.moveTo(x, y);
    c.lineTo(u, v);
    c.stroke();
  }
  c.textAlign = 'right';
  for (let i = 0; i <= 4; i++) {
    const a = (max * i) / 4,
      y = Y(a);
    line(l, y, w - r, y);
    c.fillText(+fmt(a, 3), l - 10, y + 4);
  }
  const ticks = w < 540 ? 4 : 8;
  for (let i = 0; i <= ticks; i++) {
    const u = (tEnd * i) / ticks,
      x = X(u);
    c.textAlign = i === ticks ? 'right' : 'center';
    c.fillText(+fmt(u, 2) + 's', x, h - 10);
    line(x, top, x, h - bot);
  }
  c.save();
  c.beginPath();
  c.rect(l, top - 1, w - l - r, h - top - bot + 2);
  c.clip();
  current.forEach((m, j) => {
    c.strokeStyle = series[j];
    c.lineWidth = 2.1;
    c.setLineDash(j === 2 ? [6, 3] : []);
    c.beginPath();
    let active = false;
    for (const p of curveOf(m)) {
      if (metric === 4 && !p[4]) {
        active = false;
        continue;
      }
      if (active) c.lineTo(X(p[0]), Y(p[metric]));
      else c.moveTo(X(p[0]), Y(p[metric]));
      active = true;
    }
    c.stroke();
  });
  c.restore();
  c.strokeStyle = '#c8dde4aa';
  line(X(t), top - 8, X(t), h - bot + 3);
  current.forEach((m, j) => {
    const v = valueAt(m, t);
    if (v === null || v > max) return;
    c.fillStyle = series[j];
    c.beginPath();
    c.arc(X(t), Y(v), 4, 0, Math.PI * 2);
    c.fill();
  });
  if (cut) {
    c.textAlign = 'right';
    c.fillText('显示至 100 m', w - 18, 15);
  }
  $('#chartKey').innerHTML = legend(current.map((m) => names[layout(m)] + '　' + fmt(valueAt(m, t), 2)));
  $('#readTime').textContent = fmt(t) + ' s';
}
function showMission() {
  current = missions.cases.filter((m) => m.experiment === experiment);
  tEnd = Math.max(...current.map((m) => m.total_s));
  const trip = current[0].transfer_s > 0;
  if (!trip && ![5, 7].includes(metric)) metric = 5;
  opts(
    '#metricName',
    Object.entries(metrics).filter(([i]) => trip || [5, 7].includes(+i)),
    String(metric),
  );
  $('#missionTitle').textContent = trip
    ? fmt(current[0].distance_m, 0) + ' m · ' + labels[experiment]
    : labels[experiment];
  const headers = trip
    ? [
        '布局',
        '峰速 m/s',
        '均速 m/s',
        '最小 R / m',
        '此时速度',
        'R 第 5 百分位',
        '航行 s',
        '完成 s',
        '耗剂 kg',
        '正功 kJ',
        '回放',
      ]
    : ['布局', '净转角 °', '累计转角 °', '峰值 °/s', '控制 s', '完成 s', '耗剂 kg', '正功 kJ', '回放'];
  table(
    '#missionTable',
    headers,
    current.map((m) => [
      names[layout(m)],
      ...(trip
        ? [
            fmt(m.speed_m_s),
            fmt(m.mean_transfer_m_s),
            fmt(m.radius_min_m),
            fmt(m.speed_at_min_m_s),
            fmt(m.radius_p05_m),
            fmt(m.transfer_s),
          ]
        : [
            fmt(m.net_body_deg),
            fmt(m.integrated_angle_deg),
            fmt(m.peak_body_rate_deg_s),
            fmt(m.active_control_s),
          ]),
      fmt(m.total_s),
      fmt(m.fuel_kg, 1),
      fmt(m.work_kJ, 1),
      '<a href="index.html#' + m.id + '">查看 ↗</a>',
    ]),
  );
  $('#missionNote').textContent =
    (trip
      ? '峰速取当前航程内的实测速率，均速按转移阶段的质心路程除以航行用时。仅在速度 ≥ 2 m/s 时统计轨迹半径，表内“此时速度”指最小半径处的速度，单位 m/s。完成时间包含末端修正。'
      : '净转角为首尾姿态之差，累计转角对角速度模长积分。完成时间计入中途停顿。') + ' 末端断控 2 秒另计。';
  linechart();
}
function selectMission(name) {
  if (missions.cases.some((c) => c.experiment === name)) experiment = name;
  $('#missionName').value = experiment;
  showMission();
}
opts(
  '#missionName',
  Object.entries(labels).filter(([v]) => missions.cases.some((m) => m.experiment === v)),
  experiment,
);
$('#missionName').onchange = (e) => selectMission(e.target.value);
$('#metricName').onchange = (e) => {
  metric = +e.target.value;
  linechart();
};
$('#scrub').oninput = linechart;
const track = (e) => {
  const box = $('#linechart').getBoundingClientRect(),
    l = box.width < 600 ? 44 : 61;
  $('#scrub').value = 10000 * Math.max(0, Math.min(1, (e.clientX - box.left - l) / (box.width - l - 18)));
  linechart();
};
$('#linechart').onpointerdown = track;
$('#linechart').onpointermove = (e) => {
  if (e.buttons || e.pointerType === 'mouse') track(e);
};
new ResizeObserver(() => linechart()).observe($('#linechart'));
$('#missionSave').onclick = () => {
  const heads = Object.keys(current[0]).filter((k) => !['samples', 'curve'].includes(k));
  save([heads, ...current.map((m) => heads.map((k) => m[k]))], experiment + '_metrics');
};
function ringTable() {
  pressed('#ringFilter', 'ring', ring);
  const cover = ring === 'cover',
    cargo = ring === 'cargo' || cover;
  const rows = circles.filter((r) =>
    cover
      ? ['arm_only', 'guard', 'escort', 'high'].includes(r.pose)
      : cargo
        ? ['loaded', 'retained', 'bare'].includes(r.pose)
        : r.pose === ring,
  );
  const ordered = rows
    .filter((r) => r.vector)
    .map((r, i) => [r, rows.find((a) => !a.vector && a.key === r.key && a.pose === r.pose), series[i]]);
  const max = Math.max(...rows.map((r) => r.radius_m)),
    n = 117 / max;
  $('#turnChart').innerHTML =
    '<svg viewBox="0 0 290 290" aria-label="定朝向轨迹半径对比">' +
    '<path d="M15 145H275M145 15V275" stroke="#495967"/>' +
    [...ordered]
      .reverse()
      .map(
        ([r, f, c]) =>
          '<circle cx="145" cy="145" r="' +
          n * f.radius_m +
          '" stroke="' +
          c +
          '" fill="none" opacity=".42" stroke-dasharray="5,4"/><circle cx="145" cy="145" r="' +
          n * r.radius_m +
          '" stroke="' +
          c +
          '" stroke-width="2" fill="none"/>',
      )
      .join('') +
    '<circle cx="145" cy="145" r="2" fill="#baccd9"/><text x="145" y="284" text-anchor="middle" fill="#93acbd">R max ' +
    fmt(max, 1) +
    ' m</text></svg>';
  table(
    '#turnTable',
    [
      cargo ? '装备' : '布局',
      '固定 R / m',
      '偏转 R / m',
      '缩减',
      '转 90° / s',
      '转 180° / s',
      '整圈 s',
      '整圈耗剂 kg',
    ],
    ordered.map(([r, f, c]) => [
      '<i style="--c:' + c + '"></i>' + (cargo ? stances[r.pose] : names[r.key]),
      fmt(f.radius_m),
      fmt(r.radius_m),
      percent(100 * Math.max(0, 1 - r.radius_m / f.radius_m)),
      fmt(r.turn90_s),
      fmt(r.turn180_s),
      fmt(r.lap_s),
      fmt(r.fuel_kg, 1),
    ]),
  );
  $('#ringNote').textContent =
    '虚线为固定喷口，实线为有限速偏转。表内用时和等效耗剂对应偏转试验，角度表示速度方向的变化。各机以 3 m/s 入场，躯干朝向和关节角保持不变，水平面内绕行整圈。' +
    (cover
      ? '四组均带盾与枪。前护会改变胸口喷流净空和质心位置。'
      : cargo
        ? '三组使用相同持握姿势，抛盾后按盾已离开喷流计算。'
        : '半径按约九成可用向心加速度设计，不代表极限。');
}
bind('#ringFilter', 'ring', (v) => {
  ring = v;
  ringTable();
});

let mount = 'opposed',
  roll = 90;
const swatches = ['#7186ac', '#70dcea', '#f4af74'];
function drum() {
  const a = +$('#drumSlider').value;
  const accel = bundle.drums.filter((v) => v.mode === mount),
    ang = bundle.angles.filter((v) => v.mode === mount && v.axis === 'roll');
  const pure = ang.filter((v) => v.hold),
    free = ang.filter((v) => !v.hold);
  const i = a / 5;
  $('#drumDegree').textContent = a + '°';
  $('#drumPose').textContent =
    '左 ' + (mount === 'single' ? 0 : a) + '°　右 ' + (mount === 'opposed' ? -a : a) + '°';
  const fields = [
    ['定姿平移峰值', accel[i].max_m_s2, 'm/s²'],
    ['最弱方向', accel[i].min_m_s2, 'm/s²'],
    ['原地滚转角加速度', pure[i].angular_deg_s2, '°/s²'],
    ['允许平移时的角加速度', free[i].angular_deg_s2, '°/s²'],
    ['伴随的质心加速度', free[i].translation_m_s2, 'm/s²'],
  ];
  $('#drumForces').innerHTML = fields
    .map(
      ([k, v, u]) =>
        '<div class="drumRead"><span>' + k + '</span><b>' + fmt(v) + ' <small>' + u + '</small></b></div>',
    )
    .join('');
  $('#drumNote').textContent =
    '角加速度取中立喷口、机体静止瞬间的正向滚转值。定姿平移允许主喷口预转 0.5 秒。两项能力分别求解，不能同时取最大值。';
  const w = Math.max(310, $('#drumChart').clientWidth || 600),
    h = 228,
    l = 32,
    r = w - 38,
    top = 30,
    b = h - 24,
    X = (j) => l + ((r - l) * j) / 18;
  const Y = (v, lim) => b - ((b - top) * v) / lim;
  let svg = '<svg viewBox="0 0 ' + w + ' ' + h + '" aria-label="双鼓架偏转对平移峰值和滚转加速度的影响">';
  svg +=
    '<text x="' +
    l +
    '" y="14" fill="' +
    series[0] +
    '">平移峰值 m/s²</text><text x="' +
    r +
    '" text-anchor="end" y="14" fill="' +
    series[1] +
    '">原地滚转 °/s²</text>';
  for (let j = 0; j <= 4; j++) {
    const y = Y(j, 4);
    svg +=
      '<path d="M' +
      l +
      ' ' +
      y +
      'H' +
      r +
      '" stroke="#2b3946"/><text x="' +
      (l - 10) +
      '" y="' +
      (y + 4) +
      '" text-anchor="end" fill="#9bc7d5">' +
      (j * 2.1).toFixed(1) +
      '</text><text x="' +
      (r + 8) +
      '" y="' +
      (y + 4) +
      '" fill="#d3b69b">' +
      j * 30 +
      '</text>';
  }
  for (let j = 0; j <= 18; j += 3)
    svg +=
      '<text x="' +
      X(j) +
      '" y="' +
      (b + 20) +
      '" fill="#aabecc" text-anchor="middle">' +
      j * 5 +
      '°</text>';
  svg += '<path d="M' + X(i) + ' ' + top + 'V' + b + '" stroke="#e2f6ff" opacity=".65"/>';
  [
    [accel, 'max_m_s2', 8.4],
    [pure, 'angular_deg_s2', 120],
  ].forEach(([rows, k, limit], j) => {
    const points = rows.map((q, i) => X(i) + ',' + Y(q[k], limit)).join(' ');
    svg +=
      '<polyline points="' +
      points +
      '" stroke="' +
      series[j] +
      '" fill="none" stroke-linejoin="round" stroke-width="2.5"/><circle cx="' +
      X(i) +
      '" cy="' +
      Y(rows[i][k], limit) +
      '" r="4" fill="' +
      series[j] +
      '"/>';
  });
  $('#drumChart').innerHTML = svg + '</svg>';
  pressed('#mountModes', 'mount', mount);
}
function stages() {
  const data = bundle.roll.filter((r) => r.target_deg === roll),
    max = Math.max(...data.map((r) => r.total_s));
  pressed('#rollTargets', 'roll', roll);
  $('#rollTimes').innerHTML = data
    .map((r) => {
      const bands = [r.prepare_s, r.accelerate_s, r.brake_s + r.settle_s, r.recover_s]
        .map(
          (v, i) =>
            '<i title="' +
            fmt(v) +
            ' s" style="width:' +
            (v * 100) / max +
            '%;background:' +
            swatches[i % 3] +
            '"></i>',
        )
        .join('');
      return (
        '<div class="rollRow"><b>' +
        r.tilt_deg +
        '°</b><div class="bars">' +
        bands +
        '</div><span>' +
        fmt(r.total_s) +
        ' s</span><span>' +
        fmt(r.fuel_kg, 1) +
        ' kg</span><span>' +
        fmt(r.work_kJ, 1) +
        ' kJ</span></div>'
      );
    })
    .join('');
}
const presets = { fast: [1, 0, 0], balanced: [1, 0.4, 0.15], fuel: [0.25, 15, 0.001], zero: [0, 1, 0] };
const controls = ['#timeWeight', '#fuelWeight', '#workWeight'].map($);
function score() {
  const weights = controls.map((c) => +c.value);
  controls.forEach((c, i) => (c.nextElementSibling.textContent = fmt(+c.value, i === 2 ? 3 : 2)));
  const preset = Object.keys(presets).find((k) => presets[k].every((v, i) => v === weights[i]));
  pressed('#prefs', 'pref', preset);
  const rate = (r) =>
    (weights[0] * r.total_s) / 30 + (weights[1] * r.fuel_kg) / 1000 + (weights[2] * r.work_kJ) / 300;
  if (weights.every((v) => v === 0)) {
    $('#choiceTable').innerHTML = '';
    $('#scoreNote').textContent = '至少选一个正权重。';
    return;
  }
  const selected = podKeys.map((key) => {
    const rows = [
      ...bundle.joint.filter((r) => r.key === key),
      ...bundle.large.filter((r) => r.key === key && r.goal_deg === 30),
    ];
    const z = rows.sort((a, b) => rate(a) - rate(b) || a.total_s - b.total_s)[0];
    return [
      names[key],
      {
        ambac: '纯 AMBAC 回环',
        rcs: '快速姿控',
        locked: '等时锁臂',
        hybrid: '混合控制',
        elbows_fixed: '混合控制 · 固定肘',
      }[z.mode || z.name],
      fmt(z.total_s),
      fmt(z.fuel_kg, 3),
      fmt(z.work_kJ, 2),
      fmt(rate(z), 6),
    ];
  });
  table('#choiceTable', ['布局', '所选策略', '用时 s', '等效耗剂 kg', '关节正功 kJ', '损失 J'], selected);
  $('#scoreNote').textContent =
    'J = ' +
    fmt(weights[0]) +
    ' × 用时 / 30 s + ' +
    fmt(weights[1]) +
    ' × 耗剂 / 1,000 kg + ' +
    fmt(weights[2], 3) +
    ' × 正功 / 300 kJ。每种结构从 43 条通过停稳验收的 30° 轨迹中选择，未对新权重重新求解。';
}
bind('#prefs', 'pref', (k) => {
  controls.forEach((c, i) => (c.value = presets[k][i]));
  score();
});
controls.forEach((c) => (c.oninput = score));
function extended() {
  table(
    '#longTable',
    ['布局', '30° 无喷 s', '姿控 s', '姿控 kg', '90° 无喷 s', '回环数', '姿控 s', '姿控 kg'],
    podKeys.map((key) => {
      const get = (a, m) => bundle.large.find((v) => v.key === key && v.goal_deg === a && v.mode === m);
      const r = get(30, 'rcs'),
        p = get(90, 'rcs'),
        b = get(90, 'ambac');
      return [
        names[key],
        fmt(get(30, 'ambac').total_s),
        fmt(r.total_s),
        fmt(r.fuel_kg),
        fmt(b.total_s),
        b.count,
        fmt(p.total_s),
        fmt(p.fuel_kg),
      ];
    }),
  );
  table(
    '#blendTable',
    ['布局', '锁臂 kg', '固定肘 kg', '全关节 kg', '节省', '全关节正功 kJ'],
    podKeys.map((key) => {
      const rows = bundle.joint.filter((v) => v.key === key).sort((a, b) => a.fuel_kg - b.fuel_kg),
        ref = rows.find((v) => v.name === 'locked'),
        fix = rows.find((v) => v.name !== 'hybrid'),
        p = rows[0];
      return [
        names[key],
        fmt(ref.fuel_kg),
        fmt(fix.fuel_kg),
        fmt(p.fuel_kg),
        percent(100 * (1 - p.fuel_kg / ref.fuel_kg)),
        fmt(p.work_kJ, 2),
      ];
    }),
  );
  score();
}

function forms() {
  extended();
  table(
    '#formTable',
    [
      '布局',
      '1° 无喷 s',
      '关节正功 kJ',
      '1° 姿控 s',
      '等效耗剂 kg',
      '2° 单次摆动',
      '加回环后',
      '2° 全复位 s',
      '最多回环',
    ],
    [...podKeys, 'rx78'].map((k) => {
      const v = turns[k],
        a = v.ambac,
        r = v.rcs,
        c = v.closed;
      return [
        k === 'rx78' ? '人形共用机构' : names[k],
        fmt(a.median_time_s),
        fmt(a.median_work_kJ),
        fmt(r.median_time_s),
        fmt(r.median_fuel_kg),
        v.open_2deg_pass + ' / 26',
        c ? v.open_2deg_pass + c.additional + ' / 26' : '—',
        c ? fmt(c.median_s) : '—',
        c ? c.n_max + ' 次' : '—',
      ];
    }),
  );
  const refs = {
    zeong: [
      '名义高 17.3 m',
      '裙底前 2 大、后 5 小',
      'https://sketchfab.com/3d-models/msn-02-zeong-9b1163e297bd45bf81dd3bdf4085f473',
      'Cyrone™',
    ],
    ball: [
      '全高 12.8 m',
      '底部 4 个、后侧 2 个',
      'https://sketchfab.com/3d-models/rb-79-ball-be978496bea24382931db75f6016a8b5',
      'TrashCG',
    ],
    oggo: [
      '长 11.6 × 宽 14.7 × 高 7.8 m',
      '双侧旋转鼓架各 1 个',
      'https://bowlroll.net/file/7609',
      'BowlRoll',
    ],
  };
  table(
    '#catalog',
    [
      '机体',
      '标称尺寸',
      '全备 t',
      '主推布局假设',
      '理论同向上限',
      '最弱方向 · 10%',
      '最弱方向 · 4.11%',
      '外观来源',
    ],
    podKeys.map((k) => {
      const r = f(k, 'ready', 500),
        m = f(k, 'matched', 500),
        ref = refs[k];
      return [
        names[k],
        ref[0],
        fmt(r.mass_kg / 1000, 1),
        ref[1],
        fmt(r.aligned_ceiling_m_s2, 2) + ' m/s²',
        fmt(r.min_m_s2, 3),
        fmt(m.min_m_s2, 3),
        '<a target="_blank" rel="noopener" href="' + ref[2] + '">' + ref[3] + ' ↗</a>',
      ];
    }),
  );
  drum();
  stages();
}
$('#drumSlider').oninput = drum;
bind('#mountModes', 'mount', (m) => {
  mount = m;
  drum();
});
bind('#rollTargets', 'roll', (a) => {
  roll = +a;
  stages();
});
new ResizeObserver(() => {
  if (tab === 'forms') drum();
}).observe($('#drumChart'));
$('#guide').onclick = () => $('#panel').showModal();
$('#close').onclick = () => $('#panel').close();
function page(id) {
  tab = ['field', 'mission', 'forms'].includes(id) ? id : 'field';
  all('.book > article').forEach((el) => (el.hidden = el.id !== tab));
  pressed('nav', 'tab', tab);
  if (tab === 'field') globe.resize();
  if (tab === 'mission') {
    showMission();
    ringTable();
  }
  if (tab === 'forms') forms();
}
function hash() {
  const name = location.hash.slice(1);
  const item = fields[name];
  if (item && typeof item === 'object') {
    delay = Math.round(item.delay_s * 1000);
    change(item.key, item.pose);
    page('field');
  } else if (missions.cases.some((m) => m.id === name)) {
    experiment = missions.cases.find((m) => m.id === name).experiment;
    $('#missionName').value = experiment;
    page('mission');
  } else page(name);
  window.scrollTo(0, 0);
}
bind('nav', 'tab', (id) => {
  history.pushState(null, '', '#' + id);
  page(id);
  window.scrollTo(0, 0);
});
window.addEventListener('hashchange', hash);
change(key, pose);
hash();
window.atlas = {
  change,
  page,
  selectMission,
  get field() {
    return field;
  },
  get tab() {
    return tab;
  },
  get globe() {
    return globe;
  },
};
