// The local server and the printed CLI command share one structured request.
import { layout } from './panel.js';
const $ = (id) => document.getElementById(id);
const numeric = (id) => $(id).valueAsNumber;
const value = (id) => $(id).value;
const checked = (id) => $(id).checked;
const online = document.documentElement.dataset.live === '1';
const weights = ['timeW', 'fuelW', 'workW'];
const steerInputs = ['coneMain', 'coneLeg', 'rateMain', 'rateLeg'];
const defaults = { fast: [1, 0.07, 0.04], balanced: [1, 0.4, 0.15], saving: [1, 0.85, 0.65] };
const names = { goal: ['偏航', '俯仰', '滚转'], turn_vector: ['X', 'Y', 'Z'] };
const next = [
  [28, -12, 28],
  [11, -6, 21],
  [24, -14, 15],
];

function orientation(id, mode, initial) {
  $(id).innerHTML = names[mode]
    .map(
      (s, i) =>
        '<label>' +
        s +
        ' / °<input type="number" min="-180" max="180" step="any" required value="' +
        initial[i] +
        '"></label>',
    )
    .join('');
}
const angles = (id) => Array.from($(id).querySelectorAll('input'), (x) => x.valueAsNumber);
function state() {
  const mode = value('kind');
  const data = { mode, layout: value('craft'), reference_layout: checked('referenceLayout') };
  if (mode !== 'pure') {
    Object.assign(data, {
      length: numeric('metres'),
      turns: +value('circuits'),
      stance: value('posture'),
      shoulder_off: checked('cutSide'),
      relax_time: checked('relaxTime'),
      weights: weights.map(numeric),
    });
    for (const k of ['bearing', 'climb', 'side', 'wave']) data[k] = numeric(k);
    if (checked('keepFace')) data.face = angles('fixedAngles');
    if (data.reference_layout && checked('useGimbal')) {
      data.gimbal = steerInputs.map(numeric);
      if (checked('optVector') && (data.gimbal[0] || data.gimbal[1])) data.optimize_vector = true;
    } else data.fixed_nozzles = true;
  }
  if (mode !== 'transfer')
    Object.assign(data, {
      target: value('targetKind'),
      angles: angles('endAngles'),
      reset: checked('returnJoints'),
      optimize_turn: checked('optTurn'),
    });
  if (mode === 'pure' && data.optimize_turn) data.weights = [numeric('timeW'), 0, numeric('workW')];
  if (mode !== 'transfer' && +value('extraTurns'))
    data.follow = next.slice(0, +value('extraTurns')).map((_, i) => angles('extra' + (i + 1)));
  return data;
}

export function command(data) {
  const parts = ['python', '-m', 'ambac.twin', '--vehicle', data.layout === 'kit' ? 'zaku' : data.layout];
  if (data.reference_layout) parts.push('--reference-layout');
  if (data.layout === 'kit') parts.push('--variant', 'kit');
  if (data.mode === 'pure') parts.push('--pure');
  else {
    parts.push('--length', data.length, '--turns', data.turns);
    for (const [k, d] of Object.entries({ bearing: -20, climb: 8, side: 0.4, wave: 0.08 })) {
      if (data[k] !== d) parts.push('--' + k, data[k]);
    }
    if (data.face) parts.push('--face', ...data.face);
    if (data.stance === 'moving') parts.push('--moving');
    else if (data.stance !== 'auto') parts.push('--stance', data.stance);
    if (data.shoulder_off) parts.push('--shoulder-off');
    if (data.gimbal) parts.push('--gimbal', ...data.gimbal);
    if (data.fixed_nozzles) parts.push('--fixed-nozzles');
    parts.push('--weights', ...data.weights);
    if (data.optimize_vector) parts.push('--optimize-vector');
    if (data.relax_time) parts.push('--relax-time');
  }
  if (data.angles) parts.push(data.target === 'goal' ? '--goal' : '--turn-vector', ...data.angles);
  for (const target of data.follow || []) parts.push('--next-goal', ...target);
  if (data.reset) parts.push('--reset');
  if (data.optimize_turn) parts.push('--optimize-turn');
  if (data.mode === 'pure' && data.weights) parts.push('--weights', ...data.weights);
  parts.push('--html');
  return parts.join(' ');
}

function show(id, visible) {
  const el = $(id);
  el.hidden = !visible;
  if (el.tagName === 'FIELDSET') el.disabled = !visible;
  else el.querySelectorAll('input').forEach((x) => (x.disabled = !visible));
}
function refresh() {
  const mode = value('kind'),
    pure = mode === 'pure';
  show('routeSet', !pure);
  show('endSet', mode !== 'transfer');
  show('costSet', !pure || checked('optTurn'));
  show('fuelWeight', !pure);
  show('slowerTransfer', !pure);
  $('weightedInputs').classList.toggle('triple', !pure);
  show('fixedAngles', checked('keepFace'));
  const legacy = checked('referenceLayout');
  show('surveyLayout', !legacy);
  show('gimbalConfig', legacy);
  const kit = $('craft').querySelector('[value="kit"]');
  kit.hidden = kit.disabled = !legacy;
  if (!legacy && value('craft') === 'kit') $('craft').value = 'zaku';
  show('shoulderOption', legacy || value('craft') === 'rx78');
  if (!legacy && value('craft') !== 'rx78') $('cutSide').checked = false;
  show('gimbalInputs', checked('useGimbal'));
  show('optVectorLabel', checked('useGimbal'));
  next.forEach((_, i) => show('extra' + (i + 1), i < +value('extraTurns')));
  $('posture').querySelector('[value="omni"]').disabled = mode === 'arrival';
  if (mode === 'arrival' && value('posture') === 'omni') $('posture').value = 'deploy';
  const p = state();
  const baseline = p.shoulder_off || p.face || ['omni', 'ready', 'deploy'].includes(p.stance);
  const init = pure ? '从单位朝向起步' : '在航线末端关掉喷口';
  $('turnInfo').textContent =
    init +
    '。' +
    (p.target === 'goal'
      ? '目标相对于惯性系，按偏航、俯仰、滚转的顺序输入。'
      : '相对向量使用机体系，长度为转角，方向为转轴。');
  $('plannerInfo').textContent =
    (pure
      ? '纯肢体调姿，必要时采用多次闭合回环。'
      : baseline
        ? '保持指定约束，使用数值规划。损失权重用于评分及可选的时长优化。'
        : '本地策略选择动作和速度，随后按执行器限额校正。') +
    (p.optimize_turn ? '无喷转向按用时和关节正功选动作，耗剂为零。' : '') +
    '所有结果都经过完整积分与 2 秒断控检查。';
  $('trialCommand').textContent = command(p);
}
function chooseAngles() {
  const mode = value('targetKind');
  orientation('endAngles', mode, mode === 'goal' ? [17, -21, 33] : [3, -11, 19]);
}
function applyParameters(p) {
  $('referenceLayout').checked = !!p.reference_layout;
  $('kind').value = p.mode || 'transfer';
  if (p.mode !== 'pure') {
    $('metres').value = p.length ?? 60;
    $('circuits').value = p.turns ?? 1;
    $('posture').value = p.stance || 'auto';
    $('cutSide').checked = !!p.shoulder_off;
    $('keepFace').checked = !!p.face;
    $('useGimbal').checked = !p.fixed_nozzles;
    $('optVector').checked = !!p.optimize_vector;
    steerInputs.forEach((id, i) => ($(id).value = (p.gimbal || [15, 10, 30, 45])[i]));
    $('relaxTime').checked = !!p.relax_time;
    orientation('fixedAngles', 'goal', p.face || [35, -15, 12]);
    for (const [k, d] of Object.entries({ bearing: -20, climb: 8, side: 0.4, wave: 0.08 })) {
      $(k).value = p[k] ?? d;
    }
  }
  const w = p.weights || defaults.fast;
  const preset = Object.keys(defaults).find((k) =>
    defaults[k].every((x, i) => (p.mode === 'pure' && i === 1) || x === w[i]),
  );
  weights.forEach((id, i) => ($(id).value = preset ? defaults[preset][i] : w[i]));
  $('preset').value = preset || 'custom';
  if (p.angles) {
    $('targetKind').value = p.target || 'goal';
    orientation('endAngles', value('targetKind'), p.angles);
    $('returnJoints').checked = !!p.reset;
    $('optTurn').checked = !!p.optimize_turn;
    $('extraTurns').value = p.follow?.length ?? 0;
    $('followUp').open = !!p.follow;
    next.forEach((angles, i) => orientation('extra' + (i + 1), 'goal', p.follow?.[i] || angles));
  }
}
export async function restore(k) {
  if (!online || !/^trial_[a-f0-9]{12}$/.test(k)) return null;
  const response = await fetch('/trial/' + k);
  if (!response.ok) return null;
  return response.json();
}

export function attachPlanner(getMeta, insert, pause) {
  const dialog = $('experiment'),
    form = $('flightForm'),
    status = $('trialStatus'),
    submit = $('runTrial');
  $('newTrial').hidden = false;
  submit.hidden = !online;
  $('offlineInfo').hidden = online;
  $('commandBox').open = !online;
  let lastTrial = '';
  $('newTrial').onclick = () => {
    pause();
    if (!submit.disabled) {
      const m = getMeta();
      if (m.trial && lastTrial !== m.id) {
        applyParameters(m.trial.parameters);
        lastTrial = m.id;
      }
      $('craft').value = layout(m);
      if (!m.trial) $('referenceLayout').checked = false;
    }
    refresh();
    dialog.showModal();
    dialog.scrollTop = 0;
  };
  $('quitTrial').onclick = () => dialog.close();
  $('kind').onchange = () => {
    $('targetKind').value = value('kind') === 'arrival' ? 'turn_vector' : 'goal';
    $('optTurn').checked = value('kind') === 'pure';
    chooseAngles();
    refresh();
  };
  $('targetKind').onchange = () => {
    chooseAngles();
    refresh();
  };
  $('preset').onchange = () => {
    const w = defaults[value('preset')];
    if (w) {
      weights.forEach((id, i) => ($(id).value = w[i]));
      $('relaxTime').checked = value('preset') === 'saving';
    }
    refresh();
  };
  orientation('fixedAngles', 'goal', [35, -15, 12]);
  next.forEach((angles, i) => orientation('extra' + (i + 1), 'goal', angles));
  chooseAngles();
  form.oninput = (e) => {
    if (weights.includes(e.target.id)) $('preset').value = 'custom';
    if (!submit.disabled) status.textContent = '';
    refresh();
  };
  form.addEventListener(
    'invalid',
    (e) => {
      const item = e.target.closest('details');
      if (item) item.open = true;
    },
    true,
  );
  $('copyTrial').onclick = async () => {
    if (!form.reportValidity()) return;
    const line = command(state());
    try {
      await navigator.clipboard.writeText(line);
      status.textContent = '已复制试飞命令';
    } catch {
      $('commandBox').open = true;
      const r = document.createRange();
      r.selectNodeContents($('trialCommand'));
      const selection = getSelection();
      selection.removeAllRanges();
      selection.addRange(r);
      status.textContent = '已选中命令，可手动复制';
    }
  };
  form.onsubmit = async (e) => {
    e.preventDefault();
    if (!online || submit.disabled) return;
    submit.disabled = true;
    const config = state();
    form.querySelectorAll('fieldset, .planRow').forEach((el) => (el.inert = true));
    status.textContent = '正在本机求解并验证飞行轨迹…';
    try {
      const response = await fetch('/plan', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(config),
      });
      const record = await response.json();
      if (!response.ok) throw new Error(record.error || '无法完成试飞');
      const active = dialog.open;
      await insert(record, active);
      if (active) dialog.close();
      status.textContent = '已保存 ' + record.meta.id + ' · J = ' + record.meta.loss.toFixed(3);
    } catch (err) {
      status.textContent =
        err.message === 'Failed to fetch' ? '无法连接本地仿真器，请检查启动终端。' : err.message;
    } finally {
      submit.disabled = false;
      form.querySelectorAll('fieldset, .planRow').forEach((el) => (el.inert = false));
    }
  };
}
