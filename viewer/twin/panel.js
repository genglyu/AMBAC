import { speed, omega } from './plots.js';
export const labels = {
  vector: '连续变向 · 矢量推进',
  vector_fast: '矢量推进 · 竞速',
  range: '连续变向 · 固定喷口',
  vector_common: '同轨同姿 · 矢量推进',
  vector_short: '快速转弯 · 矢量推进',
  vector_pack: '仅背推允许偏转',
  vector_limb: '仅腿部允许偏转',
  short: '快速转弯',
  short_eco: '节能转弯',
  short_moving: '节能转弯 · 保留摆肢',
  fast: '学习策略 · 竞速',
  saving: '学习策略 · 节能',
  common: '同轨同姿对照',
  rigid: '锁定肢体',
  pair: '同速对照 · 摆肢',
  pair_locked: '同速对照 · 锁定',
  main: '停用腿部推力',
  leg: '停用背部主推',
  rcs: '仅姿态喷口',
  shoulder_off: '关闭肩侧喷口',
  fixed_face: '定向飞行',
  omni_ready: '定向 · 准备姿势',
  omni: '定向 · 全向待机',
  omni_deploy: '定向 · 展开再复位',
  weave: '空间折返',
  arrival: '抵达后无喷转向',
  pure: '纯 AMBAC',
  sequence: '连续四次无喷转向',
  mixed_base: '三轴转向 · 基准',
  mixed_time: '三轴转向 · 只计时间',
  mixed_fast: '三轴转向 · 竞速',
  mixed_mid: '三轴转向 · 综合',
  mixed_eco: '三轴转向 · 节能',
  halfturn: '无喷掉头 · 基准',
  flip: '无喷掉头 · 竞速',
  flip_mid: '无喷掉头 · 均衡',
  flip_eco: '无喷掉头 · 节能',
  return_pose: '关节回环',
  custom: '自定义实验',
};
export const layouts = { rx78: 'RX-78-02', zaku: '红扎古 II', kit: '扎古 · 足底改装' };
export const layout = (m) => (m.variant === 'kit' ? 'kit' : m.key);
export const title = (m) =>
  (m.installation && m.installation !== 'reference-layout' ? '测绘 · ' : '') +
  (m.transfer_s ? m.distance_m.toFixed(0) + ' m · ' : '') +
  (labels[m.experiment] || '自定义实验') +
  (m.id?.startsWith('trial_') ? ' ' + m.id.slice(-5) : '');
export const strategies = {
  sweep: '全幅摆动',
  bank: '侧倾',
  fold: '屈膝',
  reverse: '反相摆动',
  economy: '小幅反倾',
  short: '短行程',
  rigid: '锁定肢体',
  ready: '固定准备姿势',
  omni: '固定全向待机',
  deploy: '展开再复位',
};
export function subtitle(m) {
  const body =
    layout(m) === 'kit'
      ? '背推与小腿、足底联动'
      : m.key === 'rx78'
        ? '背部主推与足底联动'
        : '背部主推与小腿联动';
  const arm = '肩侧喷口辅助调姿';
  switch (m.experiment) {
    case 'custom': {
      const end = m.goal_zyx
        ? '目标偏航、俯仰、滚转 ' + m.goal_zyx.join('° / ') + '°'
        : m.relative_rotvec
          ? '相对旋转向量 ' + m.relative_rotvec.join('° / ') + '°'
          : '';
      const start = m.transfer_s
        ? m.variant === 'main'
          ? '停用腿部推进'
          : m.variant === 'leg'
            ? '停用背推'
            : m.variant === 'rcs'
              ? '仅姿态喷口'
              : body
        : '纯 AMBAC';
      return [
        start,
        m.coasts ? m.coasts.length + ' 个朝向，逐次断控' : end || strategies[m.style],
        Number.isFinite(m.loss) ? 'J = ' + m.loss.toFixed(3) : null,
      ]
        .filter(Boolean)
        .join(' · ');
    }
    case 'mixed_base':
      return '偏航 17°、俯仰 −21°、滚转 33° · 5 次闭合回环后收尾';
    case 'sequence':
      return '保留上一动作末姿 · 每次转向后关节电机断控 2 秒';
    case 'mixed_time':
    case 'mixed_fast':
    case 'mixed_mid':
    case 'mixed_eco':
      return '偏航 17°、俯仰 −21°、滚转 33° · 单次连续摆肢';
    case 'short_eco':
      return '节能权重 · 优化飞行时间，允许保持固定姿势';
    case 'short_moving':
      return '节能权重 · 优化飞行时间，限定四肢参与';
    case 'vector':
    case 'vector_common':
    case 'vector_short':
      return body + ' · 背部 ±15°，腿部 ±10°';
    case 'vector_pack':
      return '背推半角 15° · 腿部随关节转动，喷口自身不偏转';
    case 'vector_limb':
      return '腿部半角 10° · 背部主推固定';
    case 'range':
      return body + ' · ' + arm;
    case 'weave':
      return '两次起伏 · 纵向速度多次换向';
    case 'common':
      return '三个布局使用相同轨迹、朝向和关节指令';
    case 'pair':
    case 'pair_locked':
      return '与另一组共用轨迹、朝向和速度指令';
    case 'main':
      return '背部主推 · 姿态喷口辅助';
    case 'leg':
      return '腿部推力 · 姿态喷口辅助';
    case 'rcs':
      return '背部主推和腿部推进组全部关闭';
    case 'fixed_face':
      return '固定偏航 35°、俯仰 −15°、滚转 12°';
    case 'omni_ready':
      return '保持朝向 · 四肢固定在准备姿势';
    case 'omni':
      return '保持朝向 · 从全向待机姿势起飞，四肢固定';
    case 'omni_deploy':
      return '保持朝向 · 途中切换至全向待机，终点回到准备姿势';
    case 'shoulder_off':
      return body + ' · 肩侧喷口关闭';
    case 'rigid':
      return '关节保持准备姿势 · 独立优化时间';
    case 'arrival':
      return '先稳住质心，再关喷口转向 22.2°';
    case 'pure':
      return '所有喷口关闭 · 单次三轴转向';
    case 'flip':
    case 'flip_mid':
    case 'flip_eco':
    case 'halfturn':
      return '偏航 180° · ' + m.turn.closed_cycles + ' 次闭合回环';
    case 'return_pose':
      return '偏航 −20°、俯仰 8°、滚转 4° · 四肢复位';
    default:
      return m.learned ? '模型选择' + strategies[m.learned.style] + ' · ' + body : body;
  }
}
const $ = (s) => document.querySelector(s);
export function saveCSV(samples, m, step) {
  const header = ['t_s', 'base_x', 'base_y', 'base_z', 'qw', 'qx', 'qy', 'qz'];
  for (const name of ['shoulder_pitch', 'shoulder_out', 'shoulder_twist', 'elbow']
    .map((x) => x + '_l')
    .concat(
      ['shoulder_pitch', 'shoulder_out', 'shoulder_twist', 'elbow'].map((x) => x + '_r'),
      ...['l', 'r'].map((s) =>
        ['hip_pitch', 'hip_out', 'hip_twist', 'knee', 'ankle_roll', 'ankle_pitch'].map((x) => x + '_' + s),
      ),
    ))
    header.push(name + '_rad');
  header.push(
    'com_x',
    'com_y',
    'com_z',
    'vx',
    'vy',
    'vz',
    'wx_body',
    'wy_body',
    'wz_body',
    'Fx',
    'Fy',
    'Fz',
    'arc_m',
    'mass_equiv_kg',
    'work_kJ',
    ...m.ports.map((s) => s + '_N'),
    ...(m.gimbal?.names || []).flatMap((s) => ['x', 'y', 'z'].map((k) => s + '_axis_link_' + k)),
    'speed_m_s',
    'rate_deg_s',
  );
  const csv = [
    header.join(','),
    ...samples.map((v, i) => [(i * step).toFixed(4), ...v, speed(v), omega(v)].join(',')),
  ].join('\r\n');
  const url = URL.createObjectURL(new Blob([csv], { type: 'text/csv;charset=utf-8;' })),
    a = document.createElement('a');
  a.href = url;
  a.download = m.id + '_playback.csv';
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 2000);
}
function open(title, html) {
  $('#modalTitle').textContent = title;
  $('#details').innerHTML = html;
  $('#panel').showModal();
  $('#panel').scrollTop = 0;
}
const fmt = (x, p = 1) => Number(x).toFixed(p);
function authorityTable(rows) {
  const cases = rows.filter((r) => !r.blocked);
  const body = cases
    .map((r) => {
      const off = rows.find((x) => x.blocked && x.pose === r.pose && layout(x) === layout(r));
      const pose = r.pose === 'ready' ? '准备' : '全向';
      const cols = [r.radius, off.radius, ...[5, 0, 4, 1, 3, 2].map((i) => r.axes[i])];
      return (
        '<tr><td>' +
        layouts[layout(r)] +
        '　' +
        pose +
        '</td>' +
        cols.map((x) => '<td>' + fmt(x, 2) + '</td>').join('') +
        '</tr>'
      );
    })
    .join('');
  return (
    '<h3>固定姿势的可用合力 · kN</h3><p>全向下限是保持零合力矩时，任意方向都能达到的推力。关肩侧列仅停用两只侧向喷口，其余六列给出所有可用喷口工作时的单向极限。</p>' +
    '<div class="scroll"><table id="authority"><thead><tr><th>机体与姿势</th><th>全向下限</th><th>关肩侧</th><th>前</th><th>后</th><th>左</th><th>右</th><th>上</th><th>下</th></tr></thead><tbody>' +
    body +
    '</tbody></table></div>'
  );
}
export function compare(bundle, meta, select) {
  const version = (x) => x.installation || 'reference-layout';
  const cases = Object.values(bundle.cases).map((x) => x.meta).filter((x) => version(x) === version(meta));
  open(
    '实验对照',
    '<p>总用时包括推进后的 3 秒修正和所选终端动作。所有结果再断控 2 秒检查漂移，检查时间单列。耗剂按 220 秒比冲换算，关节正功逐轴累计。</p>' +
      '<div class="options"><label>对照范围　<select id="subset"><option value="common">同一航线与时间表</option><option value="range">独立优化速度</option><option value="gimbal">喷口偏转对照</option><option value="retime">矢量推进与竞速</option><option value="steered">同轨同姿与矢量推进</option><option value="ablate">推进组开关</option><option value="motion">肢体运动对照</option><option value="omni">定向飞行姿势</option><option value="ml">本地策略</option><option value="tempo">60 m 速度与消耗</option><option value="mixed">无喷三轴转向</option><option value="flip">无喷掉头</option><option value="all">全部回放</option></select></label>' +
      '<label>损失权重　<select id="cost"><option value="balanced">综合</option><option value="fast">竞速</option><option value="saving">节能</option></select></label></div><div id="explain"></div><div class="scroll" id="table"></div><div id="weights"></div>',
  );
  if (cases.some((x) => x.experiment === 'custom')) {
    $('#subset').add(new Option('自定义试飞', 'custom'));
    if (meta.experiment === 'custom') $('#subset').value = 'custom';
  }
  if (meta.experiment.startsWith('mixed_')) $('#subset').value = 'mixed';
  const redraw = () => {
    const opt = $('#subset').value,
      pref = $('#cost').value;
    const groups = {
      common: ['common'],
      custom: ['custom'],
      range: ['range'],
      retime: ['range', 'vector', 'vector_fast'],
      gimbal: ['range', 'vector', 'vector_pack', 'vector_limb'],
      steered: ['common', 'vector_common'],
      motion: ['pair', 'pair_locked'],
      omni: ['omni_ready', 'omni', 'omni_deploy'],
      ablate: ['range', 'main', 'leg', 'rcs', 'shoulder_off', 'fixed_face'],
      ml: ['fast', 'saving'],
      tempo: ['short', 'short_eco', 'short_moving'],
      mixed: ['mixed_base', 'mixed_time', 'mixed_fast', 'mixed_mid', 'mixed_eco'],
      flip: ['halfturn', 'flip', 'flip_mid', 'flip_eco'],
    };
    const filtered = cases.filter((s) => opt === 'all' || groups[opt].includes(s.experiment));
    const p = {
      common: '相同的位移、机体朝向、20 轴关节指令和相位时钟。此组可以单独比较喷口布局。',
      custom:
        '当前页面已加载的试飞。下表按统一权重重新评分，模型说明保留每次求解的原始权重。请在相同航线和终端要求下比较。',
      retime:
        '每组先把喷口偏转用于节省耗剂，再优化飞行的阶段用时。竞速组仍沿原轨迹飞行，耗剂与关节正功会随速度改变。',
      gimbal: '每种布局复用原 84 m 航线、时刻和姿态。只改变喷口偏转权限，所有喷口仍可独立调节推力。',
      steered: '三种布局共用 38.24 秒指令。分别固定喷口方向，或给主推和腿部喷口增加两轴偏转。',
      range: '相同质心航线，各布局选择自己的机体俯仰基准和速度曲线。时间与耗剂应结合看。',
      motion: '每对实验共用机体姿态和速度指令。锁定组仍需关节保持力矩，静止关节的机械功为零。',
      omni: '固定偏航 35°、俯仰 −15°、滚转 12°，分别优化速度。全向待机组预先摆好姿势。展开再复位组从准备姿势开始，计入两次变姿的时间和做功。',
      ablate: '分别优化每一组的速度曲线。定向飞行额外约束机体朝向，其他组允许连续翻转。',
      tempo:
        '同一条 60 m 航线。快速组采用竞速权重，两个节能组同时选择姿势和整体时长。保留摆肢组排除关节固定策略。',
      ml: '用偏重速度和节能的两组权重选择动作。切换下方的评价权重只对已有结果重新评分。',
      mixed:
        '两机从静止转到相同的绝对朝向，允许四肢保留新姿势。全部喷口关闭，共用质量和惯量，因此两种布局的结果一致。基准采用五次回环，优化后可以单次摆肢抵达。',
      flip: '关节回到同一姿势，机体偏航 180°。优化组采用相同的几何回环，以三套速度曲线权衡时间与做功。',
      all: '点选任一实验查看回放。航线、初末条件和目标不同的实验不能直接排名。',
    };
    $('#explain').innerHTML = '<p>' + p[opt] + '</p>';
    const w = { fast: [0.07, 0.04], balanced: [0.4, 0.15], saving: [0.85, 0.65] }[pref];
    $('#table').innerHTML =
      '<table><thead><tr><th>机体与实验</th><th>用时 s</th><th>峰速 m/s</th><th>耗剂 kg</th><th>正功 kJ</th><th>损失 J</th><th></th></tr></thead><tbody>' +
      filtered
        .map((s) => {
          const value = s.total_s / 30 + (w[0] * s.fuel_kg) / 1000 + (w[1] * s.work_kJ) / 300;
          return (
            '<tr class="' +
            (s.id === meta.id ? 'selected' : '') +
            '"><td>' +
            layouts[layout(s)] +
            '　' +
            title(s) +
            '</td><td>' +
            fmt(s.total_s, 2) +
            '</td><td>' +
            fmt(s.speed_m_s, 2) +
            '</td><td>' +
            fmt(s.fuel_kg) +
            '</td><td>' +
            fmt(s.work_kJ) +
            '</td><td>' +
            fmt(value, 3) +
            '</td><td><button data-open="' +
            s.id +
            '">查看</button></td></tr>'
          );
        })
        .join('') +
      '</tbody></table>';
    $('#weights').innerHTML =
      (opt === 'omni' && bundle.studies.authority ? authorityTable(bundle.studies.authority) : '') +
      '<h3>无量纲损失</h3><p>J = 用时 / 30 s + ' +
      w[0] +
      ' × 耗剂 / 1000 kg + ' +
      w[1] +
      ' × 关节正功 / 300 kJ。数值越小越好。这里仅重算现有轨迹的分数。要重新优化，请在本机启动“新试飞”或运行 Python 命令。</p>';
    document.querySelectorAll('[data-open]').forEach(
      (b) =>
        (b.onclick = () => {
          $('#panel').close();
          select(b.dataset.open, 0);
        }),
    );
  };
  if (!cases.some((x) => x.experiment === 'common')) {
    $('#subset').value = 'all';
    $('#subset').parentElement.hidden = true;
  }
  $('#subset').onchange = $('#cost').onchange = redraw;
  redraw();
}
export function explain(bundle, m) {
  const b = bundle.studies;
  const row = (x, y) => '<tr><td>' + x + '</td><td>' + y + '</td></tr>';
  const stops = m.coasts
    ? '<h3>连续转向 · 每次断控 2 秒</h3><p>各行给出转向结束时刻、指定目标、与初始关节角相比的最大变化，以及随后断控窗口内的最大姿态误差。用时含中间漂浮，最后 2 秒单列。</p><div class="scroll"><table><thead><tr><th>时刻 / s</th><th>目标 / °</th><th>关节变化 / °</th><th>姿态误差 / °</th></tr></thead><tbody>' +
      m.coasts
        .map((c, i) => {
          const target = i ? m.next_goals[i - 1] : m.goal_zyx || m.relative_rotvec;
          return (
            '<tr><td>' +
            fmt(c.start_s, 2) +
            '</td><td>' +
            (!i && m.relative_rotvec ? '相对 XYZ ' : 'ZYX ') +
            target.join(' / ') +
            '</td><td>' +
            fmt(c.posture_change_deg, 2) +
            '</td><td>' +
            c.hold_error_deg.toExponential(3) +
            '</td></tr>'
          );
        })
        .join('') +
      '</tbody></table></div>'
    : '';
  const trial =
    (m.experiment === 'custom' || m.experiment.startsWith('mixed_')) && m.weights
      ? '<h3>本次求解</h3><table>' +
        row('肢体控制', strategies[m.style] || '纯 AMBAC') +
        row('用时 / 耗剂 / 正功权重', [m.weights.time, m.weights.fuel, m.weights.work].join(' / ')) +
        row(
          '原始损失 J',
          fmt(
            m.loss ??
              (m.weights.time * m.total_s) / 30 +
                (m.weights.fuel * m.fuel_kg) / 1000 +
                (m.weights.work * m.work_kJ) / 300,
            5,
          ),
        ) +
        (m.turn?.search
          ? row(
              '无喷转向动作',
              {
                single: '单次连续摆肢',
                uniform: '固定速度曲线',
                retimed: '调整速度曲线',
                closed: '闭合回环',
                hybrid: '回环后摆肢',
                rest: '保持静止',
              }[m.turn.search.selected],
            ) +
            row('回环次数', m.turn.closed_cycles) +
            row('转向候选搜索耗时', fmt(m.turn.search.search_ms, 2) + ' ms')
          : '') +
        (Number.isFinite(m.route_ms) ? row('推进段规划', fmt(m.route_ms, 2) + ' ms') : '') +
        row('时域积分耗时', fmt(m.sim_seconds, 3) + ' s') +
        (m.trial ? row('求解与验证耗时', fmt(m.trial.elapsed_s, 3) + ' s') : '') +
        '</table>' +
        (m.id.startsWith('trial_')
          ? '<p>记录保存在 results/custom/twin/' +
            m.id +
            '。保留链接末尾的 #' +
            m.id +
            '，可以在本机再次打开。选择“新试飞”可沿用参数。</p>'
          : '')
      : '';
  const h =
    b.latency && b.transfer_test
      ? '<h3>本地模型验证</h3><p>三轴转向使用 8,192 个学习样本，256 个留出目标全部通过。求解中位耗时由 ' +
        fmt(b.latency.slew.sqp_ms.median, 2) +
        ' ms 降至 ' +
        fmt(b.latency.slew.learned_ms.median, 2) +
        ' ms。推进策略在 7 种动作中选取姿态和相位曲线。192 条留出航线均通过，复核后中位规划耗时 ' +
        fmt(b.latency.transfer.network_ms.median, 1) +
        ' ms，完整搜索为 ' +
        fmt(b.latency.transfer.search_ms.median, 1) +
        ' ms。两者都不含回放积分与几何审查。</p>'
      : '';
  if (m.installation && m.installation !== 'reference-layout') {
    const p = bundle.rigs[m.installation + '/' + m.key].plant;
    open(
      '测绘构型与验收',
      '<p>模型、固定作用线和安装点均取自本次计算所用的测绘构型。机体质量 ' +
        fmt(p.mass_kg / 1000, 2) + ' t，安装 ' + p.ports.length +
        ' 个喷口。当前双机回放使用随关节运动的固定轴，偏转试验见五机试飞场。</p>' +
        '<table>' + p.ports.map((jet,i) => row(jet.name, jet.link+'　'+fmt(m.caps[i]/1000,2)+' kN')).join('') +
        '</table><p>显示本次可用上限。喷流长度示意开度。外观使用工作区提供的模型。</p>' +
        stops + trial + '<h3>断控与几何检查</h3><table>' +
        row('最大姿态误差', m.hold_error_deg.toExponential(3) + '°') +
        row('最大角速率', m.hold_rate_deg_s.toExponential(3) + '°/s') +
        row('几何检查', m.geometry.passed ? '采样通过' : '需复核') +
        row('原始表面喷流检查', m.geometry.mesh_checked ? '已执行' : '未执行') + '</table>',
    );
    return;
  }
  const credits = Object.values(bundle.rigs)
    .filter((x) => !x.plant.installation)
    .map((x) => {
      const [title, person, url] = x.appearance.author;
      return '<a href="' + url + '" target="_blank" rel="noreferrer">' + title + '</a> · ' + person;
    })
    .join('　/　');
  open(
    '模型与验收标准',
    (m.gimbal
      ? '<h3>两轴矢量推进</h3><p>从各自安装轴起算，两个背推和各腿部喷口能独立转向、节流。曲线包含熄火时的预转向。下表峰值只计额定推力 5% 以上的时刻。</p><table>' +
        row('背推半角 / 最大转速', m.gimbal.limits.main_deg + '° / ' + m.gimbal.limits.main_deg_s + '°/s') +
        row('腿部半角 / 最大转速', m.gimbal.limits.leg_deg + '° / ' + m.gimbal.limits.leg_deg_s + '°/s') +
        row(
          '有效点火峰值 · 背推 / 腿部',
          fmt(m.gimbal.main_deg, 2) + '° / ' + fmt(m.gimbal.leg_deg, 2) + '°',
        ) +
        (m.gimbal.retries?.length
          ? row(
              '重算次数 / 收小偏转的喷口',
              m.gimbal.retries.length +
                ' / ' +
                m.gimbal.names.filter((_, i) => m.gimbal.gains[i] < 1).join('、'),
            )
          : '') +
        (m.vector_time
          ? row('重排航段用时', m.vector_time.selected === 'refit' ? '采用新时间表' : '沿用原时间表')
          : '') +
        row('方向规划耗时', fmt(m.gimbal.fit_ms, 1) + ' ms') +
        '</table><p>角度上限按圆锥半角计算。喷口方向在积分子步连续更新，推力每 40 毫秒分配一次。未计偏转机构的惯量和能耗。</p>'
      : '') +
      stops +
      trial +
      '<p><em>统一采用 18 m、60 t、20 轴的自由漂浮多刚体模型。</em> 外观网格用于显示和喷口布局参考。切换到刚体可见用于动力学计算的几何体和受力点。装甲视图有独立的骨架偏角，扎古髋部内旋和持物侧抬肩在显示时有柔和限幅。喷流从装甲安装点画出。</p>' +
      '<p>背部主推每侧 220 kN，每条腿合计 60 kN，姿态喷口单口 4 kN、全组共用 24 kN。RX 足底四个标记按假设喷口处理。红扎古每侧小腿有三个推进喷口，加装足底会与小腿平分额度。固定质量、真空、无外部扰动。参数均为研究假设。</p>' +
      '<p>蓝色、橙色和淡紫色喷流指向排气一侧，长度按开度示意。矢量从质心出发，黄色为速度，青色为合力，长度仅供辨认。参考格距 10 m。姿态和关节按相邻采样插值，喷口每 40 ms 更新。</p>' +
      '<h3>当前实验的断控检查</h3><table>' +
      row('最大位置误差 / 限值 0.1 mm', (m.hold_error_m * 1000).toExponential(3) + ' mm') +
      row('最大残速 / 限值 0.01 mm/s', (m.hold_speed_m_s * 1000).toExponential(3) + ' mm/s') +
      row('最大姿态误差 / 限值 0.001°', m.hold_error_deg.toExponential(3) + '°') +
      row('最大角速度 / 限值 0.001°/s', m.hold_rate_deg_s.toExponential(3) + '°/s') +
      row('最小行程余量', fmt(m.reserve * 100) + '%') +
      row('尾流与非相邻包络', m.geometry.passed ? '采样通过' : '需复核') +
      '</table>' +
      h +
      '<h3>外观与软件</h3><p>' +
      credits +
      '。以上本地素材采用 <a href="https://creativecommons.org/licenses/by/4.0/" target="_blank" rel="noreferrer">CC BY 4.0</a>，重新分件、绑定和缩放，扎古预览使用减面网格。原素材中的动作未参与训练。</p><p>MuJoCo · HiGHS · Three.js · Tabler Icons</p>',
  );
}
