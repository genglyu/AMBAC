import { colors } from './stage.js';

export const names = { main: '背部主推', sole: '足底', calf: '小腿', kit: '改装足底', rcs: '姿态喷口' };
const RAD = 180 / Math.PI;
const pi = Math.PI;
const amber = '#efbd74',
  light = '#70d9ed';
const cyan = '#83cbb8';
const $ = (s) => document.querySelector(s);
const len = (a, i) => Math.hypot(a[i], a[i + 1], a[i + 2]);
const dot = (a, b) => a.reduce((s, x, i) => s + x * b[i], 0);
const clip = (x, l, u) => Math.max(l, Math.min(x, u));
const canvas = (c) => {
  const r = Math.min(2.5, window.devicePixelRatio || 1),
    w = c.clientWidth,
    h = c.clientHeight;
  if (c.width !== Math.round(w * r) || c.height !== Math.round(h * r)) {
    c.width = Math.round(w * r);
    c.height = Math.round(h * r);
  }
  const ctx = c.getContext('2d');
  ctx.setTransform(r, 0, 0, r, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
};
function draw(ctx, points, color, width = 1.4, fill, base = 0) {
  if (!points.length) return;
  ctx.lineJoin = 'round';
  ctx.lineWidth = width;
  ctx.strokeStyle = color;
  ctx.beginPath();
  points.forEach(([x, y], j) => (j ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
  ctx.stroke();
  if (fill) {
    ctx.lineTo(points.at(-1)[0], base);
    ctx.lineTo(points[0][0], base);
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
  }
}
function mark(ctx, x, y, r, color) {
  ctx.beginPath();
  ctx.arc(x, y, r, 0, 2 * pi);
  ctx.fillStyle = color;
  ctx.fill();
}
export const speed = (a) => len(a, 30);
export const omega = (a) => len(a, 33) * RAD;
export function elapsedRotation(a, a0) {
  return (
    2 *
    RAD *
    Math.acos(
      clip(
        Math.abs(dot(a.subarray(3, 7), a0.subarray(3, 7))) /
          (Math.hypot(...a.subarray(3, 7)) * Math.hypot(...a0.subarray(3, 7))),
        0,
        1,
      ),
    )
  );
}

export class Plots {
  constructor(samples, model, meta) {
    this.all = samples;
    this.meta = meta;
    this.duration = meta.total_s + meta.drift_s;
    const groups = ['main', 'sole', 'calf', 'kit', 'rcs'].filter((g) =>
      model.ports.some((p, i) => p.group === g && meta.caps[i] > 0),
    );
    this.jets = groups.map((g) => {
      const ids = model.ports.flatMap((p, i) => (p.group === g ? [42 + i] : []));
      const calc = (a) => ids.reduce((s, k) => s + a[k], 0) * 0.001;
      const series = samples.map(calc);
      return { name: names[g], color: colors[g], series, calc, max: Math.max(...series, 1) };
    });
    this.stationary = meta.transfer_s === 0;
    this.generate();
  }
  generate() {
    $('#groups').hidden = this.stationary;
    $('#nozzles').innerHTML = this.jets
      .map(
        (g, i) =>
          '<div class="jetLine"><span><i style="background:' +
          g.color +
          '"></i>' +
          g.name +
          '</span><canvas class="spark" id="spark' +
          i +
          '"></canvas><b id="th' +
          i +
          '"></b></div>',
      )
      .join('');
    $('#joints').innerHTML = ['肘关节', '髋俯仰', '膝关节', '踝俯仰']
      .map(
        (s, i) =>
          '<div class="jointLine"><span>' +
          s +
          '</span><b id="jl' +
          i +
          '"></b><b id="jr' +
          i +
          '"></b></div>',
      )
      .join('');
    $('#disLabel').textContent = this.stationary ? '相对转角' : '航程';
    $('#disUnit').textContent = this.stationary ? '°' : 'm';
    $('#speedLabel').textContent = this.stationary ? '角速度' : '质心速度';
    $('#speedUnit').textContent = this.stationary ? '°/s' : 'm/s';
    $('#mapLabel').textContent = this.stationary ? '机体朝向' : '质心航线';
    $('#mapValue').textContent = this.stationary ? 'SO(3)' : this.meta.distance_m.toFixed(0) + ' m';
    const b = this.meta;
    const rows = [
      ['用时', b.total_s.toFixed(2) + ' s'],
      this.stationary
        ? ['末姿余量', (100 * b.reserve_end).toFixed(1) + '%']
        : ['净位移', b.net_m.toFixed(2) + ' m'],
      this.stationary
        ? ['关节正功', b.work_kJ.toFixed(1) + ' kJ']
        : ['等效耗剂', b.fuel_kg.toFixed(1) + ' kg'],
    ];
    $('#brief').innerHTML = rows
      .map(([x, y]) => '<div class="brLine"><span>' + x + '</span><b>' + y + '</b></div>')
      .join('');
    $('#passed').lastChild.textContent = b.passed
      ? b.coasts
        ? b.coasts.length + ' 次断控通过'
        : '断控 2 s 通过'
      : '需复核';
    $('#metric option[value="gimbal"]').disabled = !b.gimbal;
    $('#metric').value = this.stationary ? 'rotation' : b.gimbal ? 'gimbal' : 'thrust';
    this.makeMap();
    this.plot();
  }
  makeMap() {
    const xyz = (a) => {
      if (!this.stationary) return [a[27], a[28], a[29]];
      const [w, x, y, z] = a.subarray(3, 7);
      return [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)];
    };
    const a = this.all.map(xyz);
    // Axonometric projection. Use the signed lateral basis as the horizontal
    // direction in the weaving course.
    const k = this.meta.course?.weave ? 1.22 : 0.43;
    const p = a.map(([x, y, z]) => [
      Math.cos(k) * x + Math.sin(k) * y,
      -z + 0.37 * (Math.sin(k) * x - Math.cos(k) * y),
    ]);
    const axis = (i) => p.map((v) => v[i]);
    const X = axis(0),
      Y = axis(1),
      x0 = Math.min(...X),
      y0 = Math.min(...Y);
    const L = Math.max(Math.max(...X) - x0, 1e-6),
      H = Math.max(Math.max(...Y) - y0, 1e-6);
    this.path = { p, x0, y0, L, H };
  }
  map(t) {
    const { ctx, w, h } = canvas($('#map'));
    const { p, x0, y0, L, H } = this.path,
      s = Math.min((w - 20) / L, (h - 20) / H);
    const f = ([x, y]) => [(x - x0 - L / 2) * s + w / 2, (y - y0 - H / 2) * s + h / 2];
    const i = Math.round((t / this.duration) * (this.all.length - 1));
    const points = p.map(f);
    draw(ctx, points, '#8295a1', 1.65);
    draw(ctx, points.slice(0, i + 1), amber, 1.9);
    for (const entry of this.meta.gates_s) {
      const pos = points[Math.round((entry / this.duration) * (points.length - 1))];
      mark(ctx, ...pos, 2.3, '#c0cdd1');
    }
    const pt = points[i];
    mark(ctx, ...pt, 6.3, light + '40');
    mark(ctx, ...pt, 3.3, light);
    mark(ctx, ...pt, 1.4, 'white');
  }
  plot() {
    const metric = $('#metric').value;
    const s = (name, fn, color) => ({ name, color, series: this.all.map(fn) });
    const choices = {
      gimbal: () => {
        const g = this.meta.gimbal;
        const angles = (a, i) => {
          const j = 42 + this.meta.ports.length + i * 3;
          const x = a[j],
            y = a[j + 1],
            z = a[j + 2],
            b = g.nominal_axes[i];
          return Math.acos(clip((b[0] * x + b[1] * y + b[2] * z) / Math.hypot(x, y, z), -1, 1)) * RAD;
        };
        const main = g.names.flatMap((v, i) => (v.startsWith('main_') ? [i] : []));
        const leg = g.names.flatMap((v, i) => (v.startsWith('main_') ? [] : [i]));
        const lines = main.map((i, k) => s(k ? '右背' : '左背', (a) => angles(a, i), k ? cyan : light));
        if (leg.length) lines.push(s('腿部最大', (a) => Math.max(...leg.map((i) => angles(a, i))), amber));
        return lines;
      },
      thrust: () => this.jets,
      power: () => [s('累计', (a) => a[40], amber)],
      speed: () => [s('速度', speed, light)],
      rotation: () => [s('角速度', omega, light)],
      leg: () => [
        s('髋', (a) => a[15] * RAD, light),
        s('膝', (a) => a[18] * RAD, amber),
        s('踝', (a) => a[20] * RAD, cyan),
        s('肘', (a) => a[10] * RAD, '#c4abed'),
      ],
      work: () => [s('累计', (a) => a[41], amber)],
    };
    const series = choices[metric]();
    $('#series').innerHTML = series
      .map((r) => '<span><i style="background:' + r.color + '"></i>' + r.name + '</span>')
      .join('');
    const v = series.flatMap((r) => r.series);
    const min = Math.min(...v, 0),
      max = Math.max(...v, 1e-6),
      range = max - min;
    $('#scale').textContent = '峰值 ' + (max < 1e-5 ? 0 : max).toFixed(2);
    const { ctx, w, h } = canvas($('#timeline'));
    const n = this.all.length;
    const base = h - 16;
    const x = (t) => (w * t) / this.duration;
    const y = (u) => base - ((base - 4) * (u - min)) / range;
    ctx.lineWidth = 1;
    const step = [0.25, 0.5, 1, 2, 5, 10, 15, 20, 30, 60].find((x) => (x / this.duration) * w > 62) || 60;
    ctx.fillStyle = '#89aba417';
    const coasts = this.meta.coasts || [{ start_s: this.meta.total_s, end_s: this.duration }];
    for (const c of coasts) ctx.fillRect(x(c.start_s), 0, x(c.end_s) - x(c.start_s), base);
    ctx.font = '11px monospace';
    ctx.textBaseline = 'bottom';
    for (let b = 0; b < this.duration; b += step) {
      const a = Math.round(x(b));
      ctx.fillStyle = '#22313c';
      ctx.fillRect(a, 0, 1, base);
      if (w - a > 28) {
        ctx.fillStyle = '#92a5b4';
        ctx.fillText(b + 's', a, h + 1);
      }
    }
    ctx.fillStyle = '#35424c';
    ctx.fillRect(0, base, w, 1);
    ctx.fillRect(0, y(0), w, 0.6);
    if (this.meta.turn && this.meta.jet_cut_s) {
      ctx.fillStyle = '#e9b25a';
      ctx.fillRect(x(this.meta.jet_cut_s), 0, 1, base);
    }
    for (const r of series) {
      const points = r.series.map((v, i) => [(w * i) / (n - 1), y(v)]);
      draw(ctx, points, r.color, 1.4, metric === 'leg' ? null : r.color + '21', y(0));
    }
  }
  update(a, t) {
    $('#dist').textContent = (this.stationary ? elapsedRotation(a, this.all[0]) : a[39]).toFixed(2);
    $('#speed').textContent = (this.stationary ? omega(a) : speed(a)).toFixed(2);
    $('#fuel').textContent = a[40].toFixed(1);
    $('#work').textContent = a[41].toFixed(1);
    const pct = t / this.duration;
    if (!this.stationary)
      this.jets.forEach((g, i) => {
        $('#th' + i).textContent = g.calc(a).toFixed(1);
        const { ctx, w, h } = canvas($('#spark' + i));
        const pts = g.series.map((f, j) => [
          (j / (this.all.length - 1)) * w,
          h - 2 - ((h - 5) * f) / g.max,
        ]);
        draw(ctx, pts, '#36434e', 1.1);
        draw(ctx, pts.slice(0, Math.round(pct * (pts.length - 1)) + 1), g.color, 1.25);
        mark(ctx, w * pct, h - 2 - ((h - 5) * g.calc(a)) / g.max, 2.4, g.color);
      });
    for (const [i, [l, r]] of [
      [3, 7],
      [8, 14],
      [11, 17],
      [13, 19],
    ].entries()) {
      $('#jl' + i).textContent = (a[7 + l] * RAD).toFixed(1) + '°';
      $('#jr' + i).textContent = (a[7 + r] * RAD).toFixed(1) + '°';
    }
    this.map(t);
    $('#needle').style.left = 'calc(' + pct * 100 + '% - 1px)';
    $('#seek').value = t;
    $('#clock').textContent = t.toFixed(2);
    const m = this.meta,
      closed = t >= m.total_s || m.coasts?.some((s) => t >= s.start_s && t < s.end_s),
      free = t >= m.jet_cut_s;
    const phase = closed
      ? '断控漂浮'
      : free
        ? '纯 AMBAC'
        : t >= m.transfer_s
          ? '末端修正'
          : t >= m.transfer_s * 0.8
            ? '减速段'
            : '连续机动';
    if ($('#phase').textContent !== phase) $('#phase').textContent = phase;
    const n = m.gates_s.length - 1;
    $('#gate').textContent = '航段 ' + clip(m.gates_s.filter((x) => x <= t).length, 1, n) + ' / ' + n;
  }
}
