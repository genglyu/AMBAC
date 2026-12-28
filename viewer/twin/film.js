// Render the same time-stamped samples into a presentation canvas. All time
// compression is explicit. No synthesized poses, hidden thrust or music.
import { Stage, colors } from './stage.js';
import { elapsedRotation, speed } from './plots.js';

const chapters = [
  ['双机', 4, 'rx78_vector_fast', 'zaku_vector_fast'],
  ['背部与足底', 7.6, 'rx78_vector_short'],
  ['背部与小腿', 7.6, 'zaku_vector_short'],
  ['平均速度与方向', 9.7, 'rx78_vector_fast'],
  ['同指令对照', 10.1, 'rx78_vector_common', 'zaku_vector_common'],
  ['末端转向', 6.4, 'rx78_arrival'],
  ['无喷掉头', 8.7, 'rx78_flip'],
  ['主喷口偏转', 6.4, 'rx78_vector_short', 'zaku_vector_short'],
  ['实验结果', 5.5, 'rx78_vector_common', 'zaku_vector_common'],
];
const white = '#eef5fa',
  mid = '#b5c9d8',
  sub = '#87a0b1',
  blue = '#79e1ef',
  orange = '#ffb16a';
const fmt = (v, d = 1) => Number(v).toFixed(d);
function ease(t) {
  t = Math.max(0, Math.min(1, t));
  return t * t * (3 - 2 * t);
}
const map = (x, a, b) => a + (b - a) * x;

export async function prepare(lab, W = 1600, H = 900) {
  const frame = document.createElement('canvas');
  frame.width = W;
  frame.height = H;
  const ctx = frame.getContext('2d', { alpha: false }),
    k = W / 1600;
  ctx.scale(k, k);
  const a = lab.stage,
    b = new Stage(document.createElement('div'), a.models);
  const label = (text, x, y, size, color = white, weight = 500, align = 'left', mono = false) => {
    ctx.font =
      weight +
      ' ' +
      size +
      'px ' +
      (mono ? '"Liberation Mono",monospace' : '"Noto Sans CJK SC","Microsoft YaHei",sans-serif');
    ctx.textAlign = align;
    ctx.fillStyle = color;
    ctx.fillText(text, x, y);
  };
  function line(x1, y1, x2, y2, color, width = 1) {
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.lineWidth = width;
    ctx.strokeStyle = color;
    ctx.stroke();
  }
  function gradient(x, y, w, h, c0, c1, vertical = false) {
    const g = ctx.createLinearGradient(x, y, vertical ? x : x + w, vertical ? y + h : y);
    g.addColorStop(0, c0);
    g.addColorStop(1, c1);
    ctx.fillStyle = g;
    ctx.fillRect(x, y, w, h);
  }
  function heading(text, detail) {
    gradient(0, 0, 1600, 290, '#06101aff', '#06101a00', true);
    label(text, 54, 80, 43, white, 700);
    label(detail, 56, 126, 22, mid, 400);
    label('AMBAC', 1545, 68, 30, white, 800, 'right');
    label('0 g    /    60 t    /    20 轴', 1546, 107, 18, mid, 500, 'right');
  }
  function progress(x, y, w, m, t, rate) {
    line(x, y, x + w, y, '#566773', 2);
    const f = x + (w * t) / (m.total_s + m.drift_s);
    line(x, y, f, y, blue, 3);
    for (const s of m.gates_s) {
      const j = x + (w * s) / (m.total_s + m.drift_s);
      line(j, y - 4, j, y + 4, '#acc6cf', 2);
    }
    ctx.beginPath();
    ctx.arc(f, y, 5, 0, 2 * Math.PI);
    ctx.fillStyle = white;
    ctx.fill();
    label('T + ' + fmt(t, 2) + ' s', x, y - 18, 23, white, 500, 'left', true);
    label(fmt(rate, 2) + ' ×', x + w, y - 18, 22, mid, 400, 'right', true);
  }
  function field(tag, value, x, y, ink = white) {
    label(tag, x, y, 19, mid, 500);
    label(value, x, y + 41, 30, ink, 600, 'left', true);
  }
  function force(plan, v, g) {
    return plan.ports.reduce((x, q, i) => (q.group === g ? x + v[i + 42] / 1000 : x), 0);
  }
  const states = [];
  async function load(stage, id, w) {
    const rec = lab.cases[id],
      m = rec.meta,
      samples = lab.unpack(rec);
    const rig = await stage.load(m.key);
    stage.renderer.setPixelRatio(1);
    stage.renderer.setSize(Math.round(k * w), H, false);
    stage.camera.aspect = w / 900;
    stage.camera.updateProjectionMatrix();
    stage.use(rig, m, samples);
    stage.vectors = false;
    stage.look = 'paint';
    stage.plumes = true;
    stage.track.group.visible = true;
    return { m, stage, w, samples, dt: rec.step, model: stage.models[m.key].plant };
  }
  let last = -1;
  async function setup(index) {
    if (index === last) return;
    const [, , left, right] = chapters[index];
    states[0] = await load(a, left, right ? 800 : 1600);
    if (right) states[1] = await load(b, right, 800);
    else states.length = 1;
    last = index;
  }
  function actor(which, t, az, alt, zoom, mode = 'follow', track = true, look = 'paint') {
    const s = states[which],
      stage = s.stage;
    const f = lab.sample(s.samples, s.dt, t);
    stage.look = look;
    stage.mode = mode;
    stage.az = az;
    stage.alt = alt;
    stage.zoom = zoom;
    stage.track.group.visible = track;
    stage.render(f);
    ctx.drawImage(stage.renderer.domElement, which * 800, 0, s.w, 900);
    return f;
  }
  function values(state, v, y) {
    const { model, m } = state;
    const leg = m.key === 'rx78' ? 'sole' : 'calf';
    field('主推', fmt(force(model, v, 'main')) + ' kN', 62, y, colors.main);
    field(leg === 'sole' ? '足底' : '小腿', fmt(force(model, v, leg)) + ' kN', 300, y, colors[leg]);
    field('姿态喷口', fmt(force(model, v, 'rcs')) + ' kN', 550, y, colors.rcs);
    field('速度', fmt(speed(v), 2) + ' m/s', 791, y);
    field('航程', fmt(v[39], 1) + ' m', 1070, y);
    field('等效耗剂', fmt(v[40]) + ' kg', 1310, y);
  }
  function darkFoot(h = 225) {
    gradient(0, 900 - h, 1600, h, '#07111a00', '#050b11fa', true);
  }
  function make(index, time) {
    const sec = chapters[index][1],
      s = time / sec,
      u = ease(s),
      m = states[0].m,
      T = m.total_s + m.drift_s;
    ctx.fillStyle = '#07101a';
    ctx.fillRect(0, 0, 1600, 900);
    if (index === 0) {
      actor(0, 4.1 + 1.9 * s, -0.83 + u * 0.39, 0.12, 1.31, 'body', false);
      actor(1, 3.2 + 1.9 * s, 0.91 - u * 0.35, 0.15, 1.29, 'body', false);
      line(800, 0, 800, 900, '#57616b70');
      gradient(0, 0, 1600, 204, '#040a12e8', '#040a1200', true);
      label('AMBAC    /    零重力机动实验', 800, 85, 46, white, 700, 'center');
      label('同一套 18 米、60 吨的多刚体模型，两种喷口布局', 800, 134, 24, mid, 400, 'center');
      darkFoot(210);
      for (const [x, name, detail] of [
        [400, 'RX-78-02', '背推与足底协同'],
        [1200, '红扎古 II', '背推与小腿协同'],
      ]) {
        label(name, x, 792, 34, white, 700, 'center');
        label(detail, x, 835, 22, mid, 400, 'center');
      }
    } else if (index === 1 || index === 2) {
      const t = s * T,
        rx = index === 1;
      const a = actor(
        0,
        t,
        (rx ? -1 : 1) * map(ease((s - 0.06) / 0.7), 1.22, 2.38),
        -0.08 - 0.21 * Math.sin(Math.PI * s),
        1.22,
        'body',
        true,
      );
      heading(
        rx ? 'RX-78-02 · 背推与足底' : '红扎古 II · 背推与小腿',
        '60 m 快速转弯   /   ' +
          (rx ? '髋、膝、踝协同改变足底方向' : '每侧三只喷口随小腿转动，足底改装未启用'),
      );
      darkFoot(244);
      values(states[0], a, 761);
      progress(62, 863, 1476, m, t, T / sec);
      if (t > m.total_s) label('断控漂浮', 1545, 176, 21, blue, 600, 'right');
    } else if (index === 3) {
      const t = s * T;
      const a = actor(
        0,
        t,
        -1.39 + 0.4 * u,
        0.4 + 0.16 * u,
        1.21,
        'wide',
        true,
        s > 0.38 && s < 0.64 ? 'blocks' : 'paint',
      );
      heading('84 m 连续变向', '起终点相距 63.15 m，峰速 5.26 m/s，弯道最小半径约 8 m。');
      if (s > 0.38 && s < 0.64) label('简化刚体 · 20 轴', 1544, 156, 21, blue, 600, 'right');
      darkFoot();
      values(states[0], a, 761);
      progress(62, 863, 1476, m, t, T / sec);
    } else if (index === 4) {
      const t = s * T;
      for (let j = 0; j < 2; j++) {
        const f = actor(j, t, 2.16 + 0.28 * u, -0.07 - 0.14 * Math.sin(s * Math.PI), 1.38, 'body', false);
        const x = 800 * j;
        gradient(x, 638, 800, 262, '#040a1000', '#050b11ff', true);
        label(j ? '红扎古 II' : 'RX-78-02', x + 50, 755, 29, white, 600);
        label('等效耗剂   ' + fmt(f[40]) + ' kg', x + 50, 798, 25, j ? orange : blue, 600);
      }
      line(800, 0, 800, 900, '#7d8c9855');
      heading(
        '同轨迹、同姿态下的喷口布局对照',
        '两侧采用相同的关节和时间指令，腿部总推力上限均为 120 kN。',
      );
      progress(54, 863, 1492, m, t, T / sec);
    } else if (index === 5) {
      const t = m.jet_cut_s - 1.02 + s * 3.08;
      const f = actor(0, t, 0.66, 0.11, 1.09, 'follow', false);
      heading('到达后，关喷口再转向', '0.92 s 内完成 22.16° 三轴转向，末姿保留关节行程。');
      const a = lab.sample(states[0].samples, states[0].dt, m.jet_cut_s);
      darkFoot();
      field('末端转角', fmt(elapsedRotation(f, a), 2) + '°', 64, 760, blue);
      field('关喷口后耗剂增量', fmt(Math.max(0, f[40] - a[40]), 3) + ' kg', 432, 760);
      field('三轴姿态调整', t < m.jet_cut_s ? '准备' : t < m.total_s ? '纯 AMBAC' : '断控漂浮', 830, 760);
      field('关节正功增量', fmt(Math.max(0, f[41] - a[41])) + ' kJ', 1220, 760);
      progress(64, 863, 1472, m, t, 3.08 / sec);
    } else if (index === 6) {
      const t = s * T,
        v = actor(0, t, 0.57, 0.21, 1.21, 'follow', false);
      heading('纯 AMBAC · 180° 掉头', '8 次闭合回环，四肢复位。全程无推力，随后关闭关节电机。');
      darkFoot();
      field('回环次数', Math.min(8, Math.floor((t / m.total_s) * 8)) + ' / 8', 64, 760);
      field('相对转角', fmt(elapsedRotation(v, states[0].samples[0])) + '°', 410, 760, blue);
      field('等效耗剂', '0.00 kg', 825, 760);
      field('关节正功', fmt(v[41] / 1000, 2) + ' MJ', 1240, 760);
      progress(64, 863, 1472, m, t, T / sec);
    } else if (index === 7) {
      for (let j = 0; j < 2; j++) {
        const shot = states[j],
          stage = shot.stage;
        const t = 0.2 + s * 4.5;
        stage.portIndex = 0;
        const f = actor(j, t, 2.3 + 0.18 * u, -0.42, 1.01, 'port', false);
        const x = 800 * j;
        gradient(x, 610, 800, 290, '#040a1000', '#050b11ff', true);
        label(j ? '红扎古 II' : 'RX-78-02', x + 52, 741, 30, white, 600);
        field('偏转角', fmt(stage.portAngle, 2) + '°', x + 52, 791, j ? orange : blue);
        field('左主推', fmt(f[42] / 1000, 1) + ' kN', x + 316, 791);
        field('时间', fmt(t, 2) + ' s', x + 578, 791);
      }
      line(800, 0, 800, 900, '#7d8c9855');
      heading('背包主喷口 · 矢量控制', '圆环标示 15° 偏转范围，亮点跟随排气方向。每秒最多偏转 30°。');
    } else {
      actor(0, 10 + s * 2, -0.83 + 0.28 * u, 0.09, 1.33, 'body', false);
      actor(1, 10 + s * 2, 0.81 - 0.22 * u, 0.14, 1.33, 'body', false);
      ctx.fillStyle = 'rgba(4,11,18,.84)';
      ctx.fillRect(0, 0, 1600, 900);
      label('84 m 同轨同姿 · 矢量喷口', 140, 133, 48, white, 700);
      label('均用时 38.24 s，另有 2 s 断控漂浮。改装后足底与小腿各分配 60 kN。', 142, 192, 25, mid, 400);
      const row = (y, s, a, b, c, hue = white, size = 31) => {
        label(s, 145, y, size, hue);
        label(a, 900, y, size, hue, 500, 'right');
        label(b, 1190, y, size, hue, 500, 'right');
        label(c, 1450, y, size, hue, 500, 'right');
      };
      row(300, '布局', '等效耗剂 / kg', '关节正功 / kJ', '峰速 / m/s', mid, 24);
      line(143, 329, 1452, 329, '#718997');
      for (const [i, key] of ['rx78', 'zaku', 'kit'].entries()) {
        const value = lab.cases[key + '_vector_common'].meta;
        row(
          400 + 82 * i,
          ['RX-78-02', '红扎古 II', '扎古 · 足底改装'][i],
          fmt(value.fuel_kg),
          fmt(value.work_kJ),
          fmt(value.speed_m_s, 2),
          [blue, orange, white][i],
        );
      }
      line(143, 605, 1452, 605, '#516677');
      label('固定质量 · 比冲假设 220 s · 结果仅适用于本实验的简化参数', 144, 668, 24, mid, 400);
      label('外观素材经重新绑定和减面，仅作显示及喷口布局参考。', 144, 762, 20, mid, 400);
      label(
        'Gundam (THE ORIGIN ver)  /  みそ太郎       Red Zaku  /  wintrez       Sketchfab · CC BY 4.0',
        144,
        808,
        20,
        mid,
        400,
      );
    }
    if ((index === 0 && time < 0.22) || (index === chapters.length - 1 && sec - time < 0.45)) {
      ctx.fillStyle = 'rgba(4,10,16,' + (1 - ease(index === 0 ? time / 0.22 : (sec - time) / 0.45)) + ')';
      ctx.fillRect(0, 0, 1600, 900);
    }
    return frame.toDataURL('image/jpeg', 0.953).split(',')[1];
  }
  return { chapters, setup, make };
}
