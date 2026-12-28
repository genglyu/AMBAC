// All poses come from the same MuJoCo samples as the interactive views.
export function prepareOperations(lab, W, H) {
  const chapters = [
    ['后仰、转身、再加速', 4.4, 'arc', 7.2, 8.3],
    ['连续脱离', 15.2, 'arc', 0, 22.8],
    ['航向变化', 6.4, 'arc', 8.8, 24.8],
    ['转向时机', 8.4, 'turn_now', 8.04, 9.24],
    ['直线滚转', 7.2, 'roll', 6.4, 20.8],
    ['定距停稳', 10.96, 'flip_60', 0, 21.92],
    ['双脚承重', 7.6, 'shift', 0.48, 15.68],
    ['起跳与落地', 11.72, 'left', 0, 11.72],
    ['无喷口腾空转向', 6.4, 'clear', 3.45, 6.65],
    ['数值复核', 6.8, 'arc', 14, 17],
  ];
  const frame = document.createElement('canvas'),
    s = lab.stage;
  frame.width = W;
  frame.height = H;
  const g = frame.getContext('2d', { alpha: false });
  g.scale(W / 1600, W / 1600);
  const ice = '#79e3ee',
    warm = '#ffb16b',
    ink = '#f0f5f8',
    mute = '#b4c9d8',
    line = '#465763';
  const norm = (x, i) => Math.hypot(x[i], x[i + 1], x[i + 2]),
    deg = 180 / Math.PI;
  const format = (x, d = 1) => (Math.abs(x) < 0.5 * 10 ** -d ? (0).toFixed(d) : x.toFixed(d));
  const txt = (m, x, y, k = 23, c = ink, w = 500, a = 'left', mono = false) => {
    g.font = w + ' ' + k + 'px ' + (mono ? '"Liberation Mono",monospace' : '"Noto Sans CJK SC",sans-serif');
    g.fillStyle = c;
    g.textAlign = a;
    g.fillText(m, x, y);
  };
  const rect = (x, y, w, h, c) => {
    g.fillStyle = c;
    g.fillRect(x, y, w, h);
  };
  function fade(y, h, a, b) {
    const color = g.createLinearGradient(0, y, 0, y + h);
    color.addColorStop(0, a);
    color.addColorStop(1, b);
    rect(0, y, 1600, h, color);
  }
  function dot(x, y, r, c) {
    g.fillStyle = c;
    g.beginPath();
    g.arc(x, y, r, 0, Math.PI * 2);
    g.fill();
  }
  function setup(index) {
    const i = index > 3 ? index - 1 : index;
    const [, , k] = chapters[index];
    lab.select(k);
    lab.cam('follow');
    s.look = i === 7 ? 'blocks' : 'paint';
    s.vectors = ![0, 2, 8].includes(i);
    s.plumes = true;
    s.renderer.setPixelRatio(1);
    s.renderer.setSize(W, H, false);
    s.camera.aspect = W / H;
    s.camera.updateProjectionMatrix();
  }
  function bar(x, v, tag, color = ink) {
    txt(tag, x, 781, 20, mute);
    txt(v, x, 829, 31, color, 600, 'left', true);
  }
  function lineChart(f, t, ground) {
    const rows = lab.frames;
    const max = ground ? lab.meta.peak_normal_kN : lab.meta.speed_m_s;
    const p = ground ? (x) => x[90] * 0.001 : (x) => norm(x, 30);
    const x = (r) => 74 + (300 * r.at(-1)) / lab.extent,
      y = (r) => 657 - (103 * p(r)) / max;
    rect(54, 491, 340, 191, 'rgba(10,18,26,.74)');
    txt(ground ? '足底法向反力' : '质心速率', 74, 528, 20, mute);
    txt(format(p(f)) + (ground ? ' kN' : ' m/s'), 373, 528, 21, ice, 500, 'right', true);
    for (let i = 0; i < 3; i++) rect(74, 555 + i * 51, 300, 1, '#304351');
    for (const future of [true, false]) {
      g.strokeStyle = future ? line : ice;
      g.lineWidth = future ? 1.7 : 2.7;
      g.beginPath();
      for (const f of rows) {
        if (!future && f.at(-1) > t) break;
        g.lineTo(x(f), y(f));
      }
      g.stroke();
    }
    dot(x(f), y(f), 4.4, warm);
  }
  function heading(main, sub, status, i) {
    fade(0, 276, '#050c14ef', '#050c1400');
    fade(670, 230, '#050c1400', '#050c14fb');
    txt(main, 54, 76, 41, ink, 700);
    txt(sub, 55, 120, 22, mute);
    txt('AMBAC   /   0' + (i + 1), 1546, 71, 24, ink, 700, 'right');
    txt(status, 1546, 118, 22, ice, 500, 'right');
  }
  function timingFrame(clock, duration) {
    const rows = Object.values(lab.cases)
      .map((d) => d.meta)
      .filter((m) => m.exit_course?.handover_s);
    const progress = Math.min(1, Math.max(0, (clock - 0.65) / 4.6));
    const gate = 37 + Math.round(23 * progress * progress * (3 - 2 * progress));
    const best = rows
      .filter((m) => m.stages[1].rear_m >= gate)
      .reduce((x, y) => (x.speed_m_s >= y.speed_m_s ? x : y));
    const entry = best.stages[1],
      c = best.exit_course;
    rect(0, 0, 1600, 900, '#08111b');
    heading(
      '拉开多远再转向',
      '前 8.04 秒完全相同。把转向时刻每次延后 40 ms，测量 22.8 秒时的离场速度。',
      '61 条航迹',
      3,
    );
    const X = (d) => 130 + (d - 35) * 22.3,
      Y = (v) => 673 - (v - 104) * 20.5;
    txt('末速 / m/s', 72, 217, 19, mute);
    for (let y = 104; y <= 124; y += 4) {
      rect(130, Y(y), 840, 1, '#2c404c');
      txt(y, 109, Y(y) + 7, 20, mute, 500, 'right', true);
    }
    for (let x = 35; x <= 70; x += 5) {
      rect(X(x), Y(124), 1, 412, '#1c3340');
      txt(x, X(x), 705, 20, mute, 500, 'center', true);
    }
    txt('转向前的后撤距离 / m', 970, 751, 20, mute, 500, 'right');
    rect(130, 250, X(gate) - 130, 423, '#8ca2b412');
    rect(X(gate) - 1, 245, 2, 427, '#c0ccda');
    txt('≥ ' + gate + ' m', X(gate), 226, 22, ink, 600, 'center', true);
    for (const m of rows) {
      g.globalAlpha = m.stages[1].rear_m < gate ? 0.27 : 1;
      dot(X(m.stages[1].rear_m), Y(m.speed_m_s), 4.9, m.exit_course.preburn_fraction ? warm : ice);
    }
    g.globalAlpha = 1;
    g.strokeStyle = ink;
    g.lineWidth = 2.5;
    g.beginPath();
    g.arc(X(entry.rear_m), Y(best.speed_m_s), 12, 0, Math.PI * 2);
    g.stroke();
    dot(139, 747, 5, ice);
    txt('滑行', 156, 754, 21, ice);
    dot(241, 747, 5, warm);
    txt('继续以九成加速度后退', 258, 754, 21, warm);
    rect(1045, 239, 1, 477, '#304351');
    txt('满足距离且末速最高的样本', 1098, 271, 24, mute);
    txt(
      c.delay_s ? (c.preburn_fraction ? '继续加速 ' : '滑行 ') + format(c.delay_s, 2) + ' s' : '立即转向',
      1097,
      347,
      40,
      ink,
      700,
    );
    const pairs = [
      ['转向时刻', format(entry.t_s, 2) + ' s'],
      ['后撤距离', format(entry.rear_m, 2) + ' m'],
      ['离场速度', format(best.speed_m_s, 2) + ' m/s'],
      ['等效耗剂', format(best.fuel_kg) + ' kg'],
    ];
    pairs.forEach(([label, value], i) => {
      const y = 435 + i * 78;
      txt(label, 1098, y, 23, mute);
      txt(value, 1525, y, 29, i === 2 ? ice : ink, 600, 'right', true);
    });
    txt('统一水平偏转 30°、上仰 15°，正向滚转半圈。距离要求越高，留给转向的时间越短。', 71, 833, 22, mute);
    rect(54, 861, 1492, 2, line);
    rect(54, 860, (1492 * clock) / duration, 4, ice);
    return frame.toDataURL('image/jpeg', 0.953).split(',')[1];
  }
  function make(index, clock) {
    if (index === 3) return timingFrame(clock, chapters[index][1]);
    const i = index > 3 ? index - 1 : index;
    const [title, duration, , a, b] = chapters[index],
      u = clock / duration,
      e = u * u * (3 - 2 * u),
      t = a + (b - a) * u;
    const f = lab.sample(t),
      meta = lab.meta;
    const [az, alt, zoom] = [
      [1.28 + e * 0.45, 0.06 + e * 0.16, 1.14],
      [1.31, 0.12, 1.2],
      [1.22, 0.28, 1.17],
      [-1.67, 0.21, 1.2],
      [1.25, 0.17, 1.18],
      [-0.18 + 0.36 * e, 0.16, 1.29],
      [0.58, 0.065, 1.31],
      [-0.62 + e * 0.2, 0.21, 1.3],
      [1.27, 0.19, 1.17],
    ][i];
    s.zoom = zoom;
    s.az = az;
    s.alt = alt;
    lab.go(t);
    g.drawImage(s.renderer.domElement, 0, 0, 1600, 900);
    if (i === 2) {
      rect(0, 0, 1600, 900, '#08111b');
      const X = (x) => 94 - 0.99 * x[27],
        Y = (x) => 246 - 0.99 * x[28];
      for (let j = 0; j <= 10; j++) rect(94 + 99 * j, 216, 1, 453, '#20323d');
      for (let j = 0; j <= 4; j++) rect(94, 246 + 99 * j, 991, 1, '#2c404c');
      for (let j = 0; j <= 4; j++) txt(String(j * 100), 80, 252 + 99 * j, 16, mute, 400, 'right', true);
      for (let j = 0; j <= 5; j++) txt(String(j * 200), 94 + 198 * j, 206, 16, mute, 400, 'center', true);
      txt('向后 / m', 94, 176, 18, mute);
      txt('向右 / m', 94, 703, 18, mute);
      for (const passed of [false, true]) {
        g.beginPath();
        g.strokeStyle = passed ? ink : '#6b8897';
        g.lineWidth = passed ? 3.5 : 2;
        g.setLineDash(passed ? [] : [8, 7]);
        for (const r of lab.frames) {
          if (passed && r.at(-1) > t) break;
          g.lineTo(X(r), Y(r));
        }
        g.stroke();
      }
      g.setLineDash([]);
      const direction = (a, b, c, scale) => {
        if (Math.hypot(a, b) < 0.1) return;
        g.save();
        g.translate(X(f), Y(f));
        g.rotate(Math.atan2(b, a));
        const n = Math.max(1, Math.min(Math.hypot(a, b) * scale, 1089 - X(f)));
        rect(0, -2, n, 4, c);
        g.beginPath();
        g.moveTo(n + 10, 0);
        g.lineTo(n - 8, 7);
        g.lineTo(n - 8, -7);
        g.fillStyle = c;
        g.fill();
        g.restore();
      };
      direction(-f[30], -f[31], warm, 1.8);
      direction(-f[36] * 0.001, -f[37] * 0.001, ice, 0.23);
      dot(X(f), Y(f), 6, ink);
      const box = s.renderer.domElement;
      g.drawImage(box, W * 0.19, 0, W * 0.62, H, 1110, 216, 444, 403);
      txt('质心速度', 1150, 664, 21, warm);
      txt('喷口合力', 1363, 664, 21, ice);
      txt('俯视投影 • 各箭头独立缩放', 1150, 704, 18, mute);
    }
    if (i === 0) {
      fade(0, 255, '#050c14cc', '#050c1400');
      fade(599, 301, '#050c1400', '#050c14fa');
      txt('AMBAC     /     RX-78-02', 800, 103, 31, ice, 700, 'center', true);
      txt('后仰、转身、再加速', 800, 767, 48, ink, 700, 'center');
      txt('18 m   ·   60 t   ·   20 个关节   ·   自由基座动力学', 800, 825, 24, mute, 500, 'center');
    } else if (i <= 4) {
      const n = norm(f, 30),
        course = n > 0.05 ? deg * Math.atan2(Math.hypot(f[31], f[32]), -f[30]) : 0;
      const label = meta.stages.find((x) => x.t_s > t)?.key;
      const status =
        {
          lean: '后仰',
          open: '拉开距离',
          roll: '滚转',
          curve: '滚转与变向',
          boost: '背包与脚底满推',
          flip: '翻转制动',
          recover: '恢复姿态',
        }[label] || (t < meta.total_s ? '精调' : '断控检验');
      const sub = [
        '',
        '后退约 50 m 后开始滚转。让合力偏向目标航向外侧，再把推力与速度对齐。',
        '沿原后方偏侧 30°、上仰 15° 飞离。转弯时先积累侧向速度，关机后继续直线漂移。',
        '保持原来的后退方向。机身滚转 180°，速度方向几乎不变。',
        '后退 60 m 后停稳。翻转方案用时 19.92 s，保持直立需 30.04 s。',
      ];
      heading(title, sub[i], status, index);
      if (i === 2) {
        bar(56, format(-f[27]) + ' m', '向后位移', ice);
        bar(381, format(-f[28]) + ' m', '向右位移');
        bar(700, format(f[29]) + ' m', '向上位移');
        bar(1010, format(course, 2) + ' °', '速度相对原后方', warm);
      } else {
        lineChart(f, t, false);
        const main = (f[42] + f[43]) * 0.001,
          feet = f.slice(44, 52).reduce((a, b) => a + b, 0) * 0.001;
        bar(56, format(-f[27]) + ' m', '向后位移', ink);
        bar(381, format(main) + ' kN', '背包推力', ice);
        bar(700, format(feet) + ' kN', '脚底推力', warm);
        bar(1010, format(f[40]) + ' kg', '等效耗剂');
      }
    } else if (i < 8) {
      const total = f[77] + f[78],
        psi = deg * Math.atan2(2 * (f[3] * f[6] + f[4] * f[5]), 1 - 2 * (f[5] * f[5] + f[6] * f[6]));
      const air = t >= meta.takeoff_s && t < meta.touchdown_s;
      const sub = [
        '月面重力 1.624 m/s²。踝、膝、髋共同控制平衡，两只脚始终保留载荷。',
        '关闭所有喷口。以地面反力为零的连续区间测量空中转向，落地后屈膝缓冲。',
        '切换到简化刚体。起跳后延迟 0.17 秒再摆腿，回收时保留约 15° 的偏航。',
      ];
      heading(title, sub[i - 5], air ? '腾空 · 无支撑' : i === 5 ? '双脚支撑' : '地面接触', index);
      lineChart(f, t, true);
      if (i === 5) {
        bar(56, format(f[77] * 0.001) + ' kN', '左脚反力', ice);
        bar(381, format(f[78] * 0.001) + ' kN', '右脚反力', warm);
        bar(700, format(100 * f[28]) + ' cm', '质心向左偏移');
      } else {
        bar(56, format(f[29], 2) + ' m', '质心高度', ice);
        bar(381, format(psi, 2) + ' °', '偏航角', warm);
        bar(700, format(total * 0.001, 1) + ' kN', '地面总反力');
      }
      bar(1010, format(f[41]) + ' kJ', '关节正功');
    } else {
      rect(0, 0, 1600, 900, 'rgba(5,12,20,.89)');
      txt('连续机动结束时，机体保留了多少速度？', 121, 138, 43, ink, 700);
      txt('末段满推 2 秒，再关机漂移 2 秒。各路线用时不同，第三项还改变了速度方向。', 123, 193, 24, mute);
      const line = (y, a, size, c) =>
        a.forEach((str, j) =>
          txt(str, [123, 633, 913, 1196, 1470][j], y, size, c, 500, j ? 'right' : 'left'),
        );
      line(298, ['动作', '用时 / s', '末速 / m/s', '后退 / m', '耗剂 / kg'], 24, mute);
      ['dash', 'roll', 'arc'].forEach((key, k) => {
        const m = lab.cases[key].meta;
        rect(124, 327 + k * 86, 1346, 1, '#374758');
        line(
          382 + k * 86,
          [
            ['仅后仰', '后仰与滚转', '后仰与三轴变向'][k],
            format(m.total_s, 2),
            format(m.stages.at(-1).speed_m_s, 2),
            format(m.rear_m),
            format(m.fuel_kg),
          ],
          31,
          k === 2 ? ice : ink,
        );
      });
      txt('质量恒定，等效耗剂按 220 s 比冲折算。喷口与关节能力为实验假设。', 123, 685, 25, warm);
      txt('MuJoCo   /   机体与喷口使用简化力学模型，外观按测得姿态重新绑定。', 123, 763, 21, mute);
      txt('Gundam (THE ORIGIN ver)    /    みそ太郎    /    Sketchfab · CC BY 4.0', 123, 811, 20, mute);
    }
    if (i > 0 && i < 8) {
      bar(1310, format(t, 2) + ' s', '时间   /   ' + format((b - a) / duration, 2) + ' ×');
      rect(54, 861, 1492, 2, line);
      rect(54, 860, 1492 * u, 4, ice);
    }
    const alpha =
      i === 0 ? Math.max(0, 1 - clock / 0.24) : i === 8 ? Math.max(0, 1 - (duration - clock) / 0.48) : 0;
    if (alpha > 0) rect(0, 0, 1600, 900, 'rgba(5,11,18,' + alpha + ')');
    return frame.toDataURL('image/jpeg', 0.953).split(',')[1];
  }
  return { chapters, setup, make };
}
