import { bindDisplay } from './display.js';
import { prepare } from './film.js';
import { attachPlanner, restore } from './planner.js';
import { unzlibSync } from 'three/addons/libs/fflate.module.js';
import { Stage, binary } from './stage.js';
import { Plots } from './plots.js';
import { compare, explain, saveCSV, labels, layout, layouts, title, subtitle } from './panel.js';

const $ = (s) => document.querySelector(s);
const all = (s) => Array.from(document.querySelectorAll(s));
const set = (s, k, v) =>
  all(s + ' button').forEach((x) => x.setAttribute('aria-pressed', String(x.dataset[k] === v)));
const bundle = JSON.parse($('#payload').textContent);
$('#payload').remove();
const cases = bundle.cases;
const entries = Object.keys(cases);
all('.gearLink').forEach((link) => (link.hidden = !cases.rx78_range));
const choices = Object.keys(layouts).filter((k) => entries.some((id) => layout(cases[id].meta) === k));
let stage,
  plots,
  meta,
  samples,
  total,
  dt,
  clock = 0,
  playing = false,
  updated = 0,
  dirty = false,
  opening = 0,
  lastTime = 0;
function error(e) {
  console.error(e);
  $('#loading').hidden = false;
  $('#loading').textContent = '无法载入回放，请在支持 WebGL 2 的浏览器中打开。' + String(e.message || e);
}
function unpack(record) {
  if (!record.samples) {
    const raw = unzlibSync(binary(record.raw)),
      a = new Float32Array(raw.buffer, raw.byteOffset, raw.byteLength / 4);
    const [n, w] = record.shape;
    record.samples = Array.from({ length: n }, (_, i) => a.subarray(w * i, w * (i + 1)));
    record.samples.steering = 42 + record.meta.ports.length;
    delete record.raw;
  }
  return record.samples;
}
function sample(samples, dt, t) {
  const x = Math.min(samples.length - 1, Math.max(0, t / dt)),
    i = Math.floor(x + 1e-7);
  if (i >= samples.length - 1) return samples.at(-1);
  const a = samples[i],
    b = samples[i + 1],
    f = Math.max(0, x - i);
  if (!f) return a;
  const r = a.slice();
  const flip = a[3] * b[3] + a[4] * b[4] + a[5] * b[5] + a[6] * b[6] < 0;
  for (let j = 0; j < 42; j++) r[j] = a[j] * (1 - f) + b[j] * (flip && j >= 3 && j <= 6 ? -f : f);
  for (let j = samples.steering; j < r.length; ++j) r[j] = a[j] * (1 - f) + b[j] * f;
  return r;
}
function at(t) {
  return sample(samples, dt, t);
}
function play(flag) {
  playing = flag;
  if (flag && clock >= total - 0.00001) clock = 0;
  $('#play span:first-child').hidden = flag;
  $('#play span:last-child').hidden = !flag;
  $('#play').setAttribute('aria-label', flag ? '暂停' : '播放');
  lastTime = performance.now();
  dirty = true;
}
function render() {
  if (!meta) return;
  const a = at(clock);
  stage.render(a);
  if (stage.mode === 'port') {
    const i = stage.portIndex;
    const f = a[42 + i],
      cap = meta.caps[i];
    $('#portThrust').textContent = (f / 1000).toFixed(1) + ' kN · ' + ((100 * f) / cap).toFixed(0) + '%';
    $('#portAngle').textContent = stage.portLimit
      ? stage.portAngle.toFixed(1) + '° / ' + stage.portLimit + '°'
      : '固定轴';
    $('#portHint').textContent = stage.portLimit
      ? '虚线为安装轴，圆环为偏转范围，亮点为实际排气方向'
      : '安装轴固定，喷口随所在部件转动';
  }
  plots.update(a, clock);
  dirty = false;
  updated = clock;
}
function seek(t) {
  if (!meta) return;
  clock = Math.max(0, Math.min(total, t));
  if (clock === total && playing) play(false);
  dirty = true;
}
function tick(time) {
  if (playing && meta) {
    const elapsed = Math.max(0, Math.min(0.2, (time - lastTime) / 1000));
    seek(clock + elapsed * Number($('#rate').value));
  }
  lastTime = time;
  if (meta && (dirty || stage.dirty || clock !== updated)) render();
  requestAnimationFrame(tick);
}
function mode(k) {
  if (k === 'port' && $('#portCam').hidden) k = 'follow';
  stage.mode = k;
  $('#portFocus').hidden = k !== 'port';
  $('#sceneInfo').hidden = k === 'port';
  $('.chartInset').hidden = k === 'port';
  $('.camHud').classList.toggle('portMode', k === 'port');
  stage.home();
  set('#cameras', 'cam', k);
}
function look(k) {
  stage.look = k;
  set('#looks', 'look', k);
  stage.dirty = true;
}
function toggle(k) {
  stage[k] = !stage[k];
  stage.dirty = true;
  $('#' + k).setAttribute('aria-pressed', String(stage[k]));
  $('#vecLegend').hidden = !stage.vectors;
}
function navigate(delta) {
  if (!meta) return;
  const points = [...meta.gates_s, meta.total_s, total];
  const target =
    delta > 0 ? points.find((x) => x > clock + 0.025) : points.reverse().find((x) => x < clock - 0.025);
  seek(target ?? (delta > 0 ? total : 0));
}
async function select(id, t = 0) {
  const n = ++opening;
  if (!cases[id] && id.startsWith('trial_')) {
    const restored = await restore(id);
    if (restored) register(restored);
    if (n !== opening) return;
  }
  if (!cases[id]) id = cases.rx78_vector ? 'rx78_vector' : entries[0];
  const rec = cases[id];
  const k = layout(rec.meta);
  const previous = meta;
  play(false);
  $('#loading').hidden = false;
  try {
    const installed = rec.meta.installation && rec.meta.installation !== 'reference-layout';
    const tree = installed ? rec.meta.installation + '/' + rec.meta.key : rec.meta.key;
    const plant = bundle.rigs[tree]?.plant;
    if (!plant || plant.ports.length !== rec.meta.ports.length ||
        plant.ports.some((p, i) => p.name !== rec.meta.ports[i]) ||
        (installed && (plant.urdf_sha256 !== rec.meta.urdf_sha256 ||
          plant.survey_sha256 !== rec.meta.survey_sha256))) {
      throw Error('回放构型与实装测绘不符，请使用同版模型重新导出');
    }
    const rig = await stage.load(tree);
    if (n !== opening) return;
    meta = rec.meta;
    samples = unpack(rec);
    dt = rec.step;
    total = meta.total_s + meta.drift_s;
    $('#tasks').innerHTML = Object.keys(labels)
      .flatMap((test) =>
        entries.filter((j) => layout(cases[j].meta) === k && cases[j].meta.experiment === test),
      )
      .map((key) => '<option value="' + key + '">' + title(cases[key].meta) + '</option>')
      .join('');
    if (!all('#tasks option').some((x) => x.value === id)) $('#tasks').add(new Option(title(meta), id));
    $('#tasks').value = id;
    $('#sceneTitle').textContent = title(meta);
    $('#sceneInfo').textContent = (installed ? '实装测绘 · ' + meta.ports.length + ' 口　' : '历史构型　') + subtitle(meta);
    $('#seek').max = total;
    $('#end').textContent = ' / ' + total.toFixed(2) + ' s';
    set('#rigs', 'rig', k);
    const pick = $('#portSelect');
    const saved = previous?.ports[stage.portIndex];
    pick.replaceChildren();
    meta.ports.forEach((p, i) => {
      if (p.startsWith('rcs_') || !meta.caps[i] || meta.transfer_s === 0) return;
      const [g, slot, end] = p.split('_');
      const side = end || slot;
      const name = g
        .replace('shoulder', slot === 'fore' ? '肩前' : '肩后')
        .replace('main', '背推')
        .replace('sole', '足底 ')
        .replace('calf', '小腿 ')
        .replace('kit', '加装足底 ');
      pick.add(new Option((side === 'l' ? '左' : '右') + name, i, false, p === saved));
    });
    $('#portCam').hidden = !pick.options.length;
    stage.portIndex = Number(pick.value);
    if (stage.mode === 'port' && !pick.options.length) mode('follow');
    const previousView = [stage.az, stage.alt, stage.zoom];
    stage.use(rig, meta, samples);
    if (previous && previous.experiment === meta.experiment)
      [stage.az, stage.alt, stage.zoom] = previousView;
    stage.resize();
    plots = new Plots(samples, plant, meta);
    $('#rate').value = meta.total_s < 2 ? '.25' : meta.total_s > 70 ? '4' : '1';
    seek(t);
    render();
    history.replaceState(null, '', '#' + id);
    $('#loading').hidden = true;
    window.current = id;
  } catch (e) {
    error(e);
    throw e;
  }
}
function register(record) {
  const id = record.meta.id;
  if (!cases[id]) entries.unshift(id);
  cases[id] = record;
}
async function insert(record, active) {
  register(record);
  if (active) {
    await select(record.meta.id);
    play(true);
  } else if (layout(meta) === layout(record.meta))
    $('#tasks').add(new Option(title(record.meta), record.meta.id));
}
function bind() {
  $('#rigs').innerHTML = choices
    .map((k) => '<button data-rig="' + k + '">' + layouts[k] + '</button>')
    .join('');
  for (const button of all('#rigs button'))
    button.onclick = () => {
      const key = button.dataset.rig;
      if (!meta || key === layout(meta)) return;
      const id =
        meta.experiment !== 'custom' &&
        entries.find((k) => layout(cases[k].meta) === key && cases[k].meta.experiment === meta.experiment);
      const fallback =
        entries.find((k) => layout(cases[k].meta) === key && cases[k].meta.experiment === 'range') ||
        entries.find((k) => layout(cases[k].meta) === key);
      const t = id ? (clock / total) * (cases[id].meta.total_s + cases[id].meta.drift_s) : 0;
      select(id || fallback, t);
    };
  $('#tasks').onchange = (e) => {
    const k = e.target.value;
    const paired =
      ['pair', 'pair_locked'].includes(meta.experiment) &&
      ['pair', 'pair_locked'].includes(cases[k].meta.experiment);
    select(k, paired ? clock : 0);
  };
  bindDisplay($('#looks'), look);
  all('#cameras button').forEach((b) => (b.onclick = () => mode(b.dataset.cam)));
  $('#portSelect').onchange = (e) => {
    stage.portIndex = Number(e.target.value);
    stage.home();
  };
  $('#vectors').onclick = () => toggle('vectors');
  $('#plumes').onclick = () => toggle('plumes');
  $('#resetCamera').onclick = () => stage.home();
  $('#play').onclick = () => play(!playing);
  $('#rewind').onclick = () => {
    play(false);
    seek(0);
  };
  $('#seek').oninput = (e) => {
    play(false);
    seek(+e.target.value);
  };
  $('#prev').onclick = () => navigate(-1);
  $('#next').onclick = () => navigate(1);
  $('#metric').onchange = () => plots.plot();
  $('#data').onclick = () => saveCSV(samples, meta, dt);
  const compact = matchMedia('(min-width:841px) and (max-height:740px)');
  function moveExport() {
    if (compact.matches) $('.headActions').prepend($('#data'));
    else $('.result').append($('#data'));
  }
  compact.addEventListener('change', moveExport);
  moveExport();
  $('#full').onclick = async () => {
    try {
      if (document.fullscreenElement) await document.exitFullscreen();
      else await document.documentElement.requestFullscreen();
    } catch {
      $('#full').hidden = true;
    }
  };
  if (!document.fullscreenEnabled) $('#full').hidden = true;
  $('#help').onclick = () => {
    if (meta) {
      play(false);
      explain(bundle, meta);
    }
  };
  $('#survey').onclick = () => {
    if (meta) {
      play(false);
      compare(bundle, meta, select);
    }
  };
  $('#close').onclick = () => $('#panel').close();
  $('#panel').onclick = (e) => {
    if (e.target === $('#panel')) {
      const r = e.target.getBoundingClientRect();
      if (e.x < r.left || e.x > r.right || e.y < r.top || e.y > r.bottom) e.target.close();
    }
  };
  document.addEventListener('keydown', (e) => {
    if (
      !meta ||
      $('#panel').open ||
      $('#experiment').open ||
      ['SELECT', 'BUTTON', 'INPUT'].includes(e.target.tagName)
    )
      return;
    if (e.code === 'Space') {
      e.preventDefault();
      play(!playing);
    }
    if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') {
      e.preventDefault();
      play(false);
      seek(clock + (e.key === 'ArrowLeft' ? -1 : 1) * (e.shiftKey ? 1 : dt));
    }
    if (e.key === 'Home') {
      play(false);
      seek(0);
    }
  });
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) play(false);
  });
  window.addEventListener('hashchange', () => {
    const k = location.hash.slice(1);
    if ((cases[k] || k.startsWith('trial_')) && k !== meta?.id) select(k);
  });
  new ResizeObserver(() => {
    stage.resize();
    plots?.plot();
    dirty = true;
  }).observe($('main'));
}
async function init() {
  stage = new Stage($('#scene'), bundle.rigs);
  bind();
  const first = location.hash.slice(1);
  await select(first, first ? 0 : cases.rx78_range ? 6.26 : 0);
  if (cases.rx78_range)
    attachPlanner(
      () => meta,
      insert,
      () => play(false),
    );
  // The capture entry point uses the same decoder and renderer as the UI.
  window.lab = {
    prepare,
    unpack,
    sample,
    select,
    look,
    mode,
    at,
    seek,
    play,
    toggle,
    render,
    stage,
    cases,
    get time() {
      return clock;
    },
    get stats() {
      return meta;
    },
    get duration() {
      return total;
    },
    get plots() {
      return plots;
    },
  };
  window.ready = true;
  requestAnimationFrame(tick);
}
init().catch(error);
