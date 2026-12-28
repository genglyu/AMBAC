// The comparison uses the same stage and measured samples as operations.html.
// Freeze frames are marked explicitly. Both scenes use a common inertial camera.
export function prepareComparison(lab, W, H, take) {
  const chapters = [
    ['同距转向', 32.4],
    ['变质量配平', 21.2],
  ];
  const groups = [
    [
      ['rx_gate', 'RX-78', '背包 + 足底', '#7de4ed'],
      ['zaku_gate', '红扎古 II', '背包 + 小腿', '#ffa48c'],
      ['kit_gate', '红扎古 II 改装', '背包 + 小腿 + 足底', '#b6caff'],
    ],
    [
      ['pack_replay', '重放原开阀时序', '关节伺服保持开启至关机', '#ffa48c'],
      ['pack_adapt', '动态配平', '转向时摆臂，喷口跟随质心调整', '#7de4ed'],
    ],
  ];
  const s = lab.stage,
    frame = document.createElement('canvas');
  frame.width = W;
  frame.height = H;
  const g = frame.getContext('2d', { alpha: false });
  g.scale(W / 1600, W / 1600);
  const ink = '#eef5f9',
    muted = '#a5b9c8',
    line = '#2b404d',
    ice = '#87e0ec',
    gold = '#ffc078';
  const txt = (m, x, y, k = 23, c = ink, b = 500, align = 'left', num = false) => {
    g.font =
      b + ' ' + k + 'px ' + (num ? '"Liberation Mono",monospace' : '"Noto Sans CJK SC",sans-serif');
    g.fillStyle = c;
    g.textAlign = align;
    g.fillText(m, x, y);
  };
  const rect = (x, y, w, h, color) => {
    g.fillStyle = color;
    g.fillRect(x, y, w, h);
  };
  const fmt = (a, k = 1) => (Math.abs(a) < 0.5 * 10 ** -k ? 0 : a).toFixed(k);
  const norm = (f, i) => Math.hypot(f[i], f[i + 1], f[i + 2]);
  let panels, width;
  function setup(i) {
    panels = groups[i].map(([id, name, description, color]) => ({
      name,
      description,
      color,
      draw: take(id),
      meta: lab.cases[id].meta,
    }));
    width = i ? 752 : 496;
    s.mode = 'follow';
    s.look = 'paint';
    s.vectors = false;
    s.plumes = true;
    s.renderer.setPixelRatio(1);
    s.renderer.setSize(Math.round((width * W) / 1600), Math.round((434 * W) / 1600), false);
    s.camera.aspect = width / 434;
    s.camera.updateProjectionMatrix();
    s.zoom = i ? 0.93 : 0.94;
    s.az = 1.34;
    s.alt = 0.19;
  }
  function metric(x, label, value, color) {
    txt(label, x, 661, 18, muted);
    txt(value, x, 700, 29, color, 600, 'left', true);
  }
  function panel(p, n, t, i) {
    const x = 40 + (width + 16) * n,
      f = p.draw(t);
    g.drawImage(s.renderer.domElement, x, 150, width, 434);
    const shade = g.createLinearGradient(0, 150, 0, 217);
    shade.addColorStop(0, '#0b151ff5');
    shade.addColorStop(1, '#0b151f00');
    rect(x, 150, width, 67, shade);
    rect(x, 150, width, 3, p.color);
    txt(p.name, x + 19, 191, 25, p.color, 700);
    txt(p.description, x + width - 18, 190, 17, muted, 400, 'right');
    rect(x, 584, width, 139, '#111f2a');
    const speed = norm(f, 30),
      rate = (norm(f, 33) * 180) / Math.PI;
    const gated = t >= 11.2;
    if (!i) {
      const a = -f[27],
        b = f[40];
      const terms = p.meta.gimbal.ids.map((k) => f[42 + k] / 1000);
      const thrust = terms.reduce((a, b) => a + b, 0);
      txt('大喷口', x + 20, 618, 16, muted);
      rect(x + 91, 607, width - 216, 6, line);
      rect(x + 91, 607, ((width - 216) * thrust) / 560, 6, p.color);
      txt(fmt(thrust, 0) + ' kN', x + width - 21, 618, 18, ink, 500, 'right', true);
      metric(x + 20, '后撤 / m', fmt(a), ink);
      metric(x + 180, '速率 / m·s⁻¹', fmt(speed, 2), p.color);
      metric(x + 348, '耗剂 / kg', fmt(b, 0), ink);
      const n0 = gated
        ? '初始配平角 ' + fmt(p.meta.tilt_deg, p.meta.tilt_deg % 1 ? 1 : 0) + '°'
        : '屈膝 ' + fmt((f[18] * 180) / Math.PI, 0) + '°';
      txt(n0, x + 17, 562, 18, ink);
      if (t >= 23.2) txt('正功 ' + fmt(f[41]) + ' kJ', x + width - 19, 562, 18, ink, 500, 'right');
    } else {
      const a = f.at(-3);
      txt('姿态误差', x + 22, 618, 16, muted);
      rect(x + 114, 607, width - 255, 6, line);
      rect(x + 114, 607, ((width - 255) * a) / 150, 6, p.color);
      txt(fmt(a, p.meta.stable ? 5 : 2) + '°', x + width - 21, 618, 19, ink, 500, 'right', true);
      metric(x + 22, '双肩俯仰 / °', fmt((f[7] * 180) / Math.PI), ink);
      metric(x + 204, '角速度 / °·s⁻¹', fmt(rate, rate < 0.001 ? 5 : 2), p.color);
      metric(x + 392, '速率 / m·s⁻¹', fmt(speed, 2), ink);
      metric(x + 575, '耗剂 / kg', fmt(f[40], 0), ink);
      txt('质心偏移 ' + fmt(f.at(-2) * 100) + ' cm', x + 20, 562, 18, ink);
    }
  }
  function make(i, playhead) {
    const start = i ? 7.6 : 0,
      stop = i ? 24.8 : 27.2;
    const gate = i ? 22.8 : 11.2,
      pause = i ? 1.6 : 2.4;
    const elapsed = playhead + start;
    const t = Math.min(stop, elapsed >= gate ? Math.max(gate, elapsed - pause) : elapsed);
    const paused = (elapsed >= gate && elapsed < gate + pause) || t === stop;
    rect(0, 0, 1600, 900, '#09131c');
    txt('AMBAC', 40, 46, 24, ice, 700, 'left', true);
    txt(
      i ? '02  /  背包储箱    ·    自由基座仿真' : '01  /  喷口布局    ·    自由基座仿真',
      154,
      46,
      19,
      muted,
    );
    const story = i
      ? t < 11
        ? [
            '储箱位置改变配平需求',
            '双机初始均为 60 吨，背包内含 4.5 吨推进剂。两边都随耗剂更新质量与惯量。',
          ]
        : t < 20.8
          ? [
              '同一机身姿态指令，两种控制方式',
              '左侧沿用定质量飞行的喷口指令。右侧按实耗重新规划，摆臂使推力线靠近质心。',
            ]
          : t < 22.8
            ? [
                '最后两秒，背包与脚底同时满推',
                '背包减重后，如果推力线偏离了新的质心，继续加速也会改变角速度。',
              ]
            : t < 24.8
              ? [
                  '关闭喷口与关节电机',
                  '左侧关机时仍在以 21.5°/s 旋转。右侧已把剩余角速度降到 0.00001°/s 以下。',
                ]
              : ['两秒自由漂移后', '左侧姿态偏差已达 145.18°，膝关节触及限位。右侧保持在 0.001° 以内。']
      : t < 4
        ? [
            '先后仰拉开距离，再转身加速',
            '三种推进布局共用 18 米、60 吨的力学模型。每台机体都从静止出发，朝原后方 −X 机动。',
          ]
        : t < 11.2
          ? [
              '屈髋、屈膝，改变推力线',
              '背包的安装角不同。扎古用更大的后仰角，双臂前举、髋部后伸，为小腿喷口配平。',
            ]
          : t < 11.21
            ? ['同一时刻到达转向点', '三台机体都已后退 60 米，速率 24 m/s，横向和竖直速度接近零。']
            : t < 17.8
              ? [
                  '机身滚转，合力向外侧偏转',
                  '机身滚转 180°，速度方向靠喷口积累的横向冲量改变。目标是侧转 30°、上仰 15°。',
                ]
              : t < 23.2
                ? [
                    '把合力收回到出口方向',
                    '合力先越过目标方向，再转回来。这样能消除起初后退速度中垂直于新航向的分量。',
                  ]
                : t < 25.2
                  ? [
                      '背包与腿部同时满推',
                      '三者都用满 440 + 120 kN 的推力额度。改装扎古在小腿和足底各分配 60 kN。',
                    ]
                  : [
                      '关机后，沿新航向匀速飞行',
                      'RX 和原生扎古的末速只差 0.27 m/s。两者完成这套动作的关节正功分别为 33.4 和 71.0 kJ。',
                    ];
    txt(story[0], 40, 111, 39, ink, 700);
    txt(paused ? '定格' : '实速', 1308, 47, 19, paused ? gold : muted, 500, 'right');
    txt('T + ' + fmt(t, 2) + ' s', 1560, 51, 25, ink, 600, 'right', true);
    const phase = i ? '按实际耗剂更新质量' : '定质量  ·  220 s 比冲';
    txt(phase, 1560, 109, 21, muted, 400, 'right');
    panels.forEach((p, j) => panel(p, j, t, i));
    txt(story[1], 42, 775, 25, ink, 500);
    const x = (n) => 54 + ((n - start) / (stop - start)) * 1492;
    rect(54, 817, 1492, 4, line);
    rect(54, 817, x(t) - 54, 4, ice);
    const marks = i
      ? [
          [7.6, '后仰'],
          [8.8, '转向'],
          [20.8, '满推'],
          [22.8, '关机'],
          [24.8, '漂移结束'],
        ]
      : [
          [0, '起步'],
          [11.2, '转向'],
          [23.2, '满推'],
          [25.2, '关机'],
          [27.2, '漂移结束'],
        ];
    marks.forEach(([time, tag], j) => {
      rect(x(time) - 1, 812, 2, 14, t >= time ? ice : muted);
      txt(
        tag,
        x(time),
        857,
        18,
        t >= time ? ice : muted,
        500,
        j === 0 ? 'left' : j === marks.length - 1 ? 'right' : 'center',
      );
    });
    return frame.toDataURL('image/jpeg', 0.955).split(',')[1];
  }
  return { chapters, setup, make };
}
