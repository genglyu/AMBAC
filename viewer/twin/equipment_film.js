// Numeric samples and scene are identical to the interactive shield study.
export function prepareGear(lab, W, H) {
  const chapters = [
    ['持握', 4, 'balanced', 'wide', 0.8, 0.8],
    ['手指与夹具', 4, 'balanced', 'left', 0, 0.8],
    ['单臂甩盾', 6.8, 'swing', 'wide', 0, 6.8],
    ['配合抛盾', 8, 'balanced', 'wide', 0.8, 6.8],
    ['动量分离', 6, 'balanced', 'wide', 1.2, 4.2],
    ['结果对照', 6, 'balanced', 'wide', 4.8, 6.8],
    ['举盾护胸', 6, 'guard', 'wide', 0.6, 3.6],
    ['偏置前护', 5, 'escort', 'wide', 0.8, 3.3],
    ['定向反冲与转身', 8, 'retreat', 'wide', 0.6, 8.6],
    ['强化甩盾', 6, 'boosted', 'wide', 0.6, 3.6],
    ['同一目标的代价', 6, 'retreat', 'wide', 1.6, 4.6],
  ];
  const frame = document.createElement('canvas'),
    s = lab.stage;
  frame.width = W;
  frame.height = H;
  const ctx = frame.getContext('2d', { alpha: false });
  ctx.scale(W / 1600, W / 1600);
  const blue = '#74e5ee',
    orange = '#ffb771',
    ink = '#edf5fc',
    grey = '#b8cede';
  const put = (str, x, y, size = 22, c = ink, b = 500, a = 'left', mono = false) => {
    ctx.font =
      b + ' ' + size + 'px ' + (mono ? '"Liberation Mono", monospace' : '"Noto Sans CJK SC", sans-serif');
    ctx.fillStyle = c;
    ctx.textAlign = a;
    ctx.fillText(str, x, y);
  };
  function fade(y, h, a, b) {
    const g = ctx.createLinearGradient(0, y, 0, y + h);
    g.addColorStop(0, a);
    g.addColorStop(1, b);
    ctx.fillStyle = g;
    ctx.fillRect(0, y, 1600, h);
  }
  function setup(i) {
    const [, , key, camera] = chapters[i];
    lab.select(key, 0);
    lab.setCamera(camera);
    s.look = i === 4 ? 'blocks' : 'paint';
    s.renderer.setPixelRatio(1);
    s.renderer.setSize(i === 1 ? W / 2 : W, H, false);
    s.camera.aspect = (i === 1 ? W / 2 : W) / H;
    s.camera.updateProjectionMatrix();
  }
  function draw(t, az, alt, zoom, x = 0, w = 1600) {
    s.az = az;
    s.alt = alt;
    s.zoom = zoom;
    lab.go(t);
    ctx.drawImage(s.renderer.domElement, x, 0, w, 900);
  }
  function field(label, value, x, c = ink) {
    put(label, x, 783, 20, grey);
    put(value, x, 830, 31, c, 600, 'left', true);
  }
  function heading(h, d) {
    fade(0, 334, '#040b13ff', '#040b1300');
    put(h, 54, 78, 42, ink, 700);
    put(d, 56, 123, 22, grey);
    put('AMBAC', 1544, 72, 29, ink, 800, 'right');
    put('RX-78-02     /     0 g', 1544, 111, 19, grey, 500, 'right', true);
  }
  const norm = (p, i) => Math.hypot(...p.subarray(i, i + 3));
  function make(i, seconds) {
    const [, duration, , , start, end] = chapters[i],
      u = seconds / duration,
      t = start + (end - start) * u,
      f = lab.sample(t);
    const ease = u * u * (3 - 2 * u);
    if (i === 0) {
      draw(t, -0.57 + 0.43 * ease, 0.06 + 0.1 * ease, 1.24);
      fade(0, 280, '#030813ee', '#03081300');
      fade(618, 282, '#03081300', '#030813ed');
      put('RX-78-02     /     零重力载荷实验', 800, 89, 40, ink, 700, 'center');
      put('盾牌离手后，怎样让机体停转？', 800, 809, 36, ink, 600, 'center');
      put('机体 60 t    ·    盾牌 3 t    ·    步枪 1.5 t', 800, 856, 22, grey, 500, 'center');
    } else if (i === 1) {
      lab.setCamera('left');
      draw(t, -1.28, -0.63, 1.17, 0, 800);
      lab.setCamera('right');
      draw(t, 1.45, -0.72, 1.17, 800, 800);
      ctx.fillStyle = '#8192a8aa';
      ctx.fillRect(799, 0, 2, 900);
      fade(663, 237, '#040a1200', '#040a12ff');
      heading('双手持握', '腕与手指只驱动外观。载荷的质量和转动惯量由前臂上的刚性连接承担。');
      put('左手 · 盾牌', 53, 818, 30, ink, 600);
      put('右手 · 步枪', 853, 818, 30, ink, 600);
      put('T + ' + t.toFixed(2) + ' s    /    0.2 ×', 1544, 819, 22, grey, 500, 'right', true);
    } else if (i < 5) {
      draw(t, i === 4 ? -0.22 : 0.19, i === 4 ? 0.28 : 0.12, 1.24);
      fade(654, 246, '#050c1400', '#050c14ff');
      const a = i === 2 ? '单臂甩盾' : i === 3 ? '配合抛盾' : '两套独立的自由刚体';
      const d =
        i === 2
          ? '单独抬起左肩，盾牌带走角动量，机体随后持续漂转。'
          : i === 3
            ? '双臂、髋与膝协调，让盾牌的自转抵消其绕质心运动的角动量。'
            : '橙色为盾牌质心，青色为机体质心。回收手臂后，机体仍有约 0.078 m/s 的反冲。';
      heading(a, d);
      const status =
        t < 1.8
          ? '仍连接'
          : t < 2.8
            ? '盾牌飞离'
            : t < lab.shoulder[lab.key].switches_s[0]
              ? '左肩喷流受挡'
              : '左肩喷流已净空';
      put(status, 1545, 164, 23, t < lab.shoulder[lab.key].switches_s[0] ? orange : blue, 500, 'right');
      field('机体角速度', ((norm(f, 44) * 180) / Math.PI).toFixed(3) + ' °/s', 54, blue);
      field('盾牌速度', norm(f, 47).toFixed(2) + ' m/s', 390, orange);
      field('关节正功', f[57].toFixed(1) + ' kJ', 682);
      field('等效耗剂', f[56].toFixed(2) + ' kg', 979);
      field('时间    /    ' + ((end - start) / duration).toFixed(2) + ' ×', t.toFixed(2) + ' s', 1288);
      ctx.fillStyle = '#405069';
      ctx.fillRect(54, 864, 1492, 2);
      ctx.fillStyle = blue;
      ctx.fillRect(54, 863, 1492 * u, 4);
    } else if (i === 5) {
      draw(t, 0.02 + ease * 0.25, 0.14, 1.18);
      ctx.fillStyle = 'rgba(5,12,20,.87)';
      ctx.fillRect(0, 0, 1600, 900);
      put('相同的 3 t 盾牌，四种释放方案', 137, 136, 43, ink, 700);
      put('离手速度均为 1.6 m/s。制动方案多用 2 秒，其余在 2.8 秒时断控。', 138, 188, 24, grey);
      const row = (y, list, size, c) =>
        list.forEach((v, i) => put(v, [140, 763, 1110, 1460][i], y, size, c, 500, i ? 'right' : 'left'));
      row(285, ['释放方式', '正功 / kJ', '等效耗剂 / kg', '断控 4 s 漂转'], 24, grey);
      ['swing', 'brake', 'radial', 'balanced'].forEach((k, j) => {
        const m = lab.cases[k].meta;
        ctx.fillStyle = '#304453';
        ctx.fillRect(140, 314 + j * 78, 1320, 1);
        row(
          367 + j * 78,
          [
            ['单臂甩盾', '甩盾后制动', '径向抛盾', '配合抛盾'][j],
            m.work_kJ.toFixed(2),
            m.fuel_kg.toFixed(3),
            Math.abs(m.free_drift_deg) < 0.001 ? '< 0.001°' : m.free_drift_deg.toFixed(3) + '°',
          ],
          31,
          j === 3 ? blue : ink,
        );
      });
      put('配合抛盾后，左肩侧喷口仍受遮挡约 2.02 秒。', 140, 704, 27, orange);
      put('推力、质量、惯量和喷流范围均为试验假设。', 140, 778, 20, grey);
      put(
        'Gundam (THE ORIGIN ver)   /   みそ太郎   /   Sketchfab · CC BY 4.0     ·     已重新绑定',
        140,
        820,
        20,
        grey,
      );
    } else if (i < 10) {
      const protect = i < 8,
        m = lab.meta;
      draw(
        t,
        protect ? -0.32 + 0.43 * ease : i === 8 ? -1.03 - 0.24 * ease : 0.12 + 0.11 * ease,
        protect ? 0.1 : 0.19,
        protect ? 1.21 : 1.26,
      );
      fade(648, 252, '#050c1400', '#050c14ff');
      const sub = [
        '左肘弯曲 100°，前臂旋转 91°。下肢补偿上肢运动，保留原朝向。',
        '让出一个胸部喷口，提高头部覆盖。覆盖率按简化模型的平行投影计算。',
        '将盾沿 +X 甩出，机体以 0.20 m/s 后退。利用剩余角动量转身，再开姿态喷口制动。',
        '沿用横向反冲动作，限速加倍、力矩上限四倍。反冲速度达到 0.40 m/s。',
      ];
      heading(chapters[i][0], sub[i - 6]);
      if (protect) {
        const blocked = t < lab.shoulder[lab.key].switches_s[0];
        put(
          blocked ? '左肩喷流受挡' : '左肩喷流已净空',
          1544,
          155,
          22,
          blocked ? orange : blue,
          600,
          'right',
        );
        field('胸部覆盖', f.at(-3).toFixed(1) + ' %', 54, orange);
        field('头部覆盖', f.at(-2).toFixed(1) + ' %', 395, orange);
        field('前臂旋转', ((f.at(-4) * 180) / Math.PI).toFixed(1) + ' °', 710, blue);
        field('关节正功', f[57].toFixed(1) + ' kJ', 1005);
      } else {
        const status =
          t < m.mid_s
            ? '发力'
            : t < m.sweep_end_s
              ? '释放'
              : t < m.cut_s - m.brake_s
                ? '保持关节'
                : t < m.cut_s
                  ? '喷口制动'
                  : '断控漂移';
        put(status, 1544, 155, 23, t < m.mid_s ? orange : blue, 600, 'right');
        field(
          '机身转角',
          ((2 * Math.acos(Math.min(1, Math.abs(f[3]))) * 180) / Math.PI).toFixed(2) + ' °',
          54,
          blue,
        );
        field('盾牌速度', norm(f, 47).toFixed(2) + ' m/s', 395, orange);
        field('关节正功', f[57].toFixed(1) + ' kJ', 710);
        field('等效耗剂', f[56].toFixed(2) + ' kg', 1005);
      }
      field('时间    /    ' + ((end - start) / duration).toFixed(2) + ' ×', t.toFixed(2) + ' s', 1288);
      ctx.fillStyle = '#405069';
      ctx.fillRect(54, 864, 1492, 2);
      ctx.fillStyle = blue;
      ctx.fillRect(54, 863, 1492 * u, 4);
    } else {
      draw(t, -0.85, 0.2, 1.2);
      ctx.fillStyle = 'rgba(5,12,20,.88)';
      ctx.fillRect(0, 0, 1600, 900);
      put('同样的终点、速度与朝向', 126, 133, 44, ink, 700);
      put('起始手位按任务给定。持盾时固定关节，甩盾时允许全身发力。', 126, 187, 25, grey);
      const row = (y, list, size, c) =>
        list.forEach((v, j) => put(v, [128, 746, 1108, 1466][j], y, size, c, 500, j ? 'right' : 'left'));
      row(300, ['动作', '持盾耗剂 / kg', '甩盾耗剂 / kg', '甩盾正功 / kJ'], 24, grey);
      ['sidestep', 'retreat', 'compound'].forEach((name, j) => {
        const m = lab.cases[name].meta;
        ctx.fillStyle = '#354659';
        ctx.fillRect(128, 326 + 92 * j, 1338, 1);
        row(
          381 + 92 * j,
          [
            ['横向反冲', '后退与转身', '三轴转向'][j],
            m.control.fuel_kg.toFixed(2),
            m.fuel_kg.toFixed(2),
            m.work_kJ.toFixed(1),
          ],
          32,
          j === 1 ? blue : ink,
        );
      });
      put('一次性代价是失去整块 3 吨盾牌。表中仅统计推进剂和关节正功。', 128, 701, 27, orange);
      put(
        'RX-78-02    /    Gundam (THE ORIGIN ver)    /    みそ太郎    /    Sketchfab · CC BY 4.0    ·    重新绑定',
        128,
        811,
        20,
        grey,
      );
    }
    if (i === 0 || i === chapters.length - 1) {
      const alpha = i === 0 ? Math.max(0, 1 - seconds / 0.2) : Math.max(0, 1 - (duration - seconds) / 0.4);
      if (alpha) {
        ctx.fillStyle = 'rgba(5,11,18,' + alpha + ')';
        ctx.fillRect(0, 0, 1600, 900);
      }
    }
    return frame.toDataURL('image/jpeg', 0.953).split(',')[1];
  }
  return { chapters, setup, make };
}
