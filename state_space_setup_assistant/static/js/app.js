/* Wizard state machine: 7 steps, all state on the server session. */

import { initViewer, loadRobot, setJointValue } from './viewer.js';
import { renderPoleMap } from './poles.js';
import { renderLines } from './plots.js';

const state = {
  robot: null,        // /api/robot/load payload
  lin: null,          // /api/model/linearize payload
  design: null,
  benchmark: null,
  controllers: null,  // /api/controllers payload
};

const $ = (sel) => document.querySelector(sel);
const $$ = (sel) => [...document.querySelectorAll(sel)];

/* ---------- helpers ---------- */

async function api(path, body) {
  const opts = body === undefined ? {} : {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(body),
  };
  const r = await fetch(path, opts);
  const data = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(data.error || `${path}: HTTP ${r.status}`);
  return data;
}

const fmt = (v) => {
  if (v === null || v === undefined) return 'n/a';
  if (typeof v === 'boolean') return v ? 'yes' : 'no';
  if (typeof v !== 'number') return String(v);
  if (!Number.isFinite(v)) return v > 0 ? '∞' : (v < 0 ? '-∞' : 'n/a');
  return Math.abs(v) < 1e-12 ? '0' : v.toPrecision(4);
};

function showError(sel, err) {
  $(sel).innerHTML = err
    ? `<div class="banner error">${escapeHtml(err.message || String(err))}</div>` : '';
}

function escapeHtml(s) {
  return s.replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;',
    '"': '&quot;', "'": '&#39;' }[c]));
}

function matrixTable(data, rowLabels, colLabels, title) {
  const rows = data.map((row, i) =>
    `<tr><th>${escapeHtml(rowLabels?.[i] ?? String(i))}</th>` +
    row.map(v => `<td>${fmt(v)}</td>`).join('') + '</tr>').join('');
  const head = '<tr><th></th>' +
    (colLabels || data[0].map((_, j) => String(j)))
      .map(c => `<th>${escapeHtml(String(c))}</th>`).join('') + '</tr>';
  return `<h3>${title}</h3><div class="matrix-wrap">` +
    `<table class="matrix">${head}${rows}</table></div>`;
}

/** '' -> undefined; '3' -> 3; '1,2,3' -> [1,2,3]; '[..]/{..}' -> JSON. */
function parseParam(text) {
  const s = text.trim();
  if (!s) return undefined;
  if (s.startsWith('[') || s.startsWith('{')) return JSON.parse(s);
  if (s.includes(',')) return s.split(',').map(x => {
    const v = parseFloat(x);
    if (!Number.isFinite(v)) throw new Error(`not a number: '${x.trim()}'`);
    return v;
  });
  const v = parseFloat(s);
  if (!Number.isFinite(v)) throw new Error(`not a number: '${s}'`);
  return v;
}

/* ---------- navigation ---------- */

const STEP_ORDER = ['robot', 'joints', 'outputs', 'linearize', 'controller',
                    'benchmark', 'export'];
const VIEWER_STEPS = new Set(['robot', 'joints', 'outputs']);

function stepEnabled(name) {
  const blocked = state.robot?.blocked;
  switch (name) {
    case 'robot': return true;
    case 'joints': case 'outputs': case 'linearize':
      return !!state.robot && !blocked;
    case 'controller': case 'benchmark': case 'export':
      return !!state.lin;
  }
}

function refreshNav() {
  $$('#sidebar .step').forEach(el => {
    const name = el.dataset.step;
    el.classList.toggle('disabled', !stepEnabled(name));
    el.classList.toggle('done',
      (name === 'robot' && !!state.robot) ||
      (name === 'linearize' && !!state.lin) ||
      (name === 'controller' && !!state.design) ||
      (name === 'benchmark' && !!state.benchmark));
  });
  $('#next-robot').disabled = !stepEnabled('joints');
  $('#next-linearize').disabled = !state.lin;
}

function goto(name) {
  if (!stepEnabled(name)) return;
  $$('#sidebar .step').forEach(el =>
    el.classList.toggle('active', el.dataset.step === name));
  $$('section.step-panel').forEach(el =>
    el.classList.toggle('active', el.dataset.step === name));
  $('#app').classList.toggle('no-viewer', !VIEWER_STEPS.has(name));
  if (name === 'outputs') buildOutputJoints();
  if (name === 'controller') ensureControllers();
  if (name === 'benchmark') ensureControllers().then(buildBenchList);
  if (name === 'export' && !$('#export-dir').value) {
    $('#export-dir').value = `ss_setup_${state.robot?.robot_name || 'robot'}`;
  }
  refreshNav();
}

/* ---------- step 1: robot ---------- */

function renderValidation(findings) {
  const icon = { ok: '✓', warn: '⚠', error: '✗' };
  $('#validation-list').innerHTML = findings.map(f =>
    `<div class="finding ${f.level}"><span class="icon">${icon[f.level]}</span>` +
    `<span><strong>${escapeHtml(f.code)}</strong> — ` +
    `${escapeHtml(f.message)}</span></div>`).join('');
}

function applyLoad(data) {
  state.robot = data;
  state.lin = null; state.design = null; state.benchmark = null;
  $('#robot-summary').hidden = false;
  $('#robot-title').textContent =
    `${data.robot_name} — ${data.links.length} links, ` +
    `${data.joints.filter(j => j.movable).length} movable joints`;
  renderValidation(data.validation);
  buildJointTable(data.joints);
  refreshNav();
  if (viewerOk) {
    loadRobot().catch(err =>
      $('#viewport-status').textContent = `viewer: ${err.message}`);
  }
}

$('#btn-load').addEventListener('click', async () => {
  showError('#load-error', null);
  try {
    const data = await api('/api/robot/load',
      { source: $('#urdf-source').value.trim() });
    applyLoad(data);
    if (data.blocked) {
      showError('#load-error', new Error(
        'validation errors block the wizard — fix the URDF and reload'));
    }
  } catch (err) { showError('#load-error', err); }
});

/* ---------- step 2: joints & operating point ---------- */

function sliderRange(j) {
  const lo = j.lower ?? -3.1416, hi = j.upper ?? 3.1416;
  return { lo, hi, init: Math.min(Math.max(0, lo), hi) };
}

function buildJointTable(joints) {
  const tbody = $('#joint-table tbody');
  tbody.innerHTML = '';
  for (const j of joints.filter(j => j.movable)) {
    const { lo, hi, init } = sliderRange(j);
    const continuous = j.type === 'continuous';
    const tr = document.createElement('tr');
    tr.dataset.joint = j.name;
    tr.innerHTML = `
      <td><code>${escapeHtml(j.name)}</code><br>
          <span class="hint">${j.type} [${fmt(lo)}, ${fmt(hi)}]</span></td>
      <td><input type="checkbox" class="actuated" checked></td>
      <td><input type="number" class="damping" value="0" min="0" step="0.01"></td>
      <td><input type="range" class="qslider" min="${lo}" max="${hi}"
                 step="0.001" value="${init}" ${continuous ? 'disabled' : ''}>
      </td>
      <td><input type="number" class="qval" value="${init}" step="0.01"
                 ${continuous ? 'disabled title="q_eq unsupported for continuous joints"' : ''}></td>`;
    tbody.appendChild(tr);
    const slider = tr.querySelector('.qslider');
    const box = tr.querySelector('.qval');
    slider.addEventListener('input', () => {
      box.value = slider.value;
      setJointValue(j.name, parseFloat(slider.value));
    });
    box.addEventListener('input', () => {
      const v = parseFloat(box.value);
      if (Number.isFinite(v)) {
        slider.value = Math.min(Math.max(v, lo), hi);
        setJointValue(j.name, v);
      }
    });
    setJointValue(j.name, init);
  }
}

function jointConfig() {
  const cfg = {};
  for (const tr of $$('#joint-table tbody tr')) {
    cfg[tr.dataset.joint] = {
      actuated: tr.querySelector('.actuated').checked,
      damping: parseFloat(tr.querySelector('.damping').value) || 0,
      q_eq: parseFloat(tr.querySelector('.qval').value) || 0,
    };
  }
  return cfg;
}

function setSlider(name, value) {
  const tr = $$('#joint-table tbody tr').find(t => t.dataset.joint === name);
  if (!tr) return;
  const slider = tr.querySelector('.qslider'), box = tr.querySelector('.qval');
  slider.value = value; box.value = fmt(value);
  setJointValue(name, value);
}

$('#btn-zero-pose').addEventListener('click', () => {
  for (const tr of $$('#joint-table tbody tr')) {
    const slider = tr.querySelector('.qslider');
    setSlider(tr.dataset.joint,
      Math.min(Math.max(0, parseFloat(slider.min)), parseFloat(slider.max)));
  }
  $('#eq-result').innerHTML = '';
});

$('#btn-auto-eq').addEventListener('click', async () => {
  const cfg = jointConfig();
  const actuated = Object.keys(cfg).filter(n => cfg[n].actuated);
  const q_seed = Object.fromEntries(
    Object.entries(cfg).map(([n, e]) => [n, e.q_eq]));
  try {
    const out = await api('/api/model/equilibrium', { actuated, q_seed });
    for (const [name, val] of Object.entries(out.q_eq)) setSlider(name, val);
    const ueq = Object.entries(out.u_eq)
      .map(([n, v]) => `${n}: ${fmt(v)} N·m`).join(', ');
    $('#eq-result').innerHTML = out.converged
      ? `<div class="banner ok">equilibrium found ` +
        `(residual ${fmt(out.residual_norm)}); ` +
        `u_eq = { ${escapeHtml(ueq)} }` +
        (out.free_joints.length
          ? `; solved for: ${escapeHtml(out.free_joints.join(', '))}` : '') +
        `</div>`
      : `<div class="banner warn">no equilibrium found near this seed ` +
        `(residual ${fmt(out.residual_norm)} N·m on unactuated joints) — ` +
        `try a different starting pose</div>`;
  } catch (err) {
    $('#eq-result').innerHTML =
      `<div class="banner error">${escapeHtml(err.message)}</div>`;
  }
});

/* ---------- step 3: outputs ---------- */

function buildOutputJoints() {
  const cfg = jointConfig();
  const prev = new Set([...$$('#output-joints input:checked')]
    .map(i => i.value));
  const usePrev = prev.size > 0;
  $('#output-joints').innerHTML = Object.keys(cfg).map(name => {
    const checked = usePrev ? prev.has(name) : cfg[name].actuated;
    return `<label style="margin-right:14px">` +
      `<input type="checkbox" value="${escapeHtml(name)}" ` +
      `${checked ? 'checked' : ''}> <code>${escapeHtml(name)}</code></label>`;
  }).join('');
}

/* ---------- step 4: linearize ---------- */

$('#btn-linearize').addEventListener('click', async () => {
  showError('#lin-error', null);
  const outputs = { velocities: $('#out-velocities').checked };
  const outJoints = [...$$('#output-joints input:checked')].map(i => i.value);
  if (outJoints.length) outputs.joints = outJoints;
  const body = { joints: jointConfig(), outputs };
  const dt = parseFloat($('#lin-dt').value);
  if (Number.isFinite(dt) && dt > 0) body.dt = dt;
  try {
    const data = await api('/api/model/linearize', body);
    state.lin = data; state.design = null; state.benchmark = null;
    renderLinearize(data);
    refreshNav();
  } catch (err) { showError('#lin-error', err); }
});

function renderLinearize(data) {
  $('#lin-results').hidden = false;
  $('#lin-badges').innerHTML =
    `<span class="badge ${data.controllable ? 'ok' : 'bad'}">` +
    `${data.controllable ? '' : 'NOT '}controllable</span>` +
    `<span class="badge ${data.observable ? 'ok' : 'bad'}">` +
    `${data.observable ? '' : 'NOT '}observable</span>` +
    `<span class="hint">${data.n_states} states · ${data.n_inputs} inputs · ` +
    `${data.n_outputs} outputs</span>`;
  $('#lin-warnings').innerHTML = (data.warnings || []).map(w =>
    `<div class="banner warn">${escapeHtml(w)}</div>`).join('');
  renderPoleMap($('#pole-map'), data.poles, null);
  $('#lin-summary').textContent = data.summary +
    (data.discrete ? `\n\ndiscrete (dt=${data.discrete.dt}s) poles: ` +
      data.discrete.poles.map(p => `${fmt(p.re)}${p.im >= 0 ? '+' : ''}${fmt(p.im)}j`).join(', ') : '');
  const sn = data.state_names, on = data.output_names,
        an = data.actuated_joint_names;
  $('#lin-matrices').innerHTML =
    matrixTable(data.A, sn, sn, 'A') + matrixTable(data.B, sn, an, 'B') +
    matrixTable(data.C, on, sn, 'C') + matrixTable(data.D, on, an, 'D');
}

/* ---------- step 5: controller ---------- */

async function ensureControllers() {
  if (state.controllers) return state.controllers;
  const data = await api('/api/controllers');
  state.controllers = data.controllers;
  const sel = $('#ctrl-select');
  sel.innerHTML = state.controllers
    .filter(c => !c.advanced)
    .map(c => `<option value="${c.name}" ${c.available ? '' : 'disabled'}>` +
      `${c.name}${c.available ? '' : ' (unavailable: ' + c.install_hint + ')'}` +
      `</option>`).join('');
  sel.addEventListener('change', renderParamForm);
  renderParamForm();
  return state.controllers;
}

function paramHint(p) {
  if (!state.lin) return p.help || '';
  const dims = { n_states: state.lin.n_states, n_inputs: state.lin.n_inputs,
                 n_outputs: state.lin.n_outputs };
  const labels = { state_names: state.lin.state_names,
                   input_names: state.lin.actuated_joint_names,
                   output_names: state.lin.output_names };
  if (p.kind === 'square_weight') {
    return `${p.help} — scalar or ${dims[p.dim]} comma-separated diagonal ` +
      `values (${(labels[p.labels] || []).join(', ')})`;
  }
  if (p.kind === 'per_input') {
    return `${p.help} — scalar or ${dims.n_inputs} comma-separated values`;
  }
  if (p.kind === 'tf_weight') {
    return `${p.help} — scalar gain or {"num": [...], "den": [...]}`;
  }
  return p.help || '';
}

function paramFormHtml(ctrl, prefix) {
  return ctrl.params.map(p => `
    <div class="param-row">
      <label>${escapeHtml(p.name)}</label>
      <input type="text" id="${prefix}-${ctrl.name}-${p.name}"
             value="${p.default === null || p.default === undefined ? '' : p.default}">
      <span class="hint">${escapeHtml(paramHint(p))}</span>
    </div>`).join('');
}

function collectParams(ctrl, prefix) {
  const params = {};
  for (const p of ctrl.params) {
    const el = document.getElementById(`${prefix}-${ctrl.name}-${p.name}`);
    if (!el) continue;
    const v = parseParam(el.value);
    if (v !== undefined) params[p.name] = v;
  }
  return params;
}

function currentController() {
  return state.controllers.find(c => c.name === $('#ctrl-select').value);
}

function renderParamForm() {
  const ctrl = currentController();
  if (!ctrl) return;
  $('#ctrl-desc').textContent = ctrl.description;
  $('#ctrl-params').innerHTML = paramFormHtml(ctrl, 'p');
}

$('#btn-design').addEventListener('click', async () => {
  showError('#design-error', null);
  const ctrl = currentController();
  try {
    const data = await api('/api/controller/design',
      { controller: ctrl.name, params: collectParams(ctrl, 'p') });
    state.design = data;
    renderDesign(data);
    refreshNav();
  } catch (err) { showError('#design-error', err); }
});

function renderDesign(data) {
  $('#design-results').hidden = false;
  const info = Object.entries(data.info || {})
    .map(([k, v]) => `${k} = ${fmt(v)}`).join(' · ');
  $('#design-badges').innerHTML =
    `<span class="badge ${data.stable ? 'ok' : 'bad'}">` +
    `closed loop ${data.stable ? 'stable' : 'UNSTABLE'}</span>` +
    `<span class="hint">${escapeHtml(info)}</span>`;
  renderPoleMap($('#design-pole-map'), data.open_loop_poles,
    data.closed_loop_poles);
  $('#design-summary').textContent = data.summary;
  $('#design-damping').textContent = data.damping_report;

  const t = data.step.t;
  const ySeries = data.step.output_names.slice(0, 4).map((n, i) => ({
    name: n, values: data.step.y.map(row => row[i]) }));
  renderLines($('#design-step-y'), t, ySeries, { xlabel: 't [s]' });
  const m = data.step.u[0]?.length || 0;
  const uSeries = Array.from({ length: m }, (_, i) => ({
    name: `u${i}`, values: data.step.u.map(row => row[i]) }));
  renderLines($('#design-step-u'), t, uSeries, { xlabel: 't [s]' });

  if (data.K) {
    $('#design-gain').innerHTML = matrixTable(
      data.K, state.lin.actuated_joint_names, state.lin.state_names,
      'K (u = u_eq − Kx)');
  } else if (data.dynamic) {
    $('#design-gain').innerHTML =
      `<p class="hint">dynamic output-feedback controller with ` +
      `${data.dynamic.n_states} states (y → u); matrices are saved in ` +
      `controller.npz</p>`;
  }
}

/* ---------- step 6: benchmark ---------- */

function buildBenchList() {
  const host = $('#bench-controllers');
  if (!state.controllers || host.dataset.built) return;
  host.dataset.built = '1';
  host.innerHTML = '<h3>Controllers to compare</h3>' +
    state.controllers.filter(c => !c.advanced).map(c => `
      <div class="bench-ctrl">
        <label><input type="checkbox" class="bench-check" value="${c.name}"
          ${c.available ? 'checked' : 'disabled'}>
          <strong>${c.name}</strong></label>
        <span class="hint">${escapeHtml(c.description)}</span>
        <div>${paramFormHtml(c, 'b')}</div>
      </div>`).join('');
}

$('#btn-benchmark').addEventListener('click', async () => {
  showError('#bench-error', null);
  const entries = [];
  for (const check of $$('.bench-check:checked')) {
    const ctrl = state.controllers.find(c => c.name === check.value);
    try {
      entries.push({ controller: ctrl.name,
                     params: collectParams(ctrl, 'b') });
    } catch (err) {
      showError('#bench-error',
        new Error(`${ctrl.name}: ${err.message}`));
      return;
    }
  }
  try {
    const data = await api('/api/benchmark', { entries });
    state.benchmark = data;
    renderBenchmark(data);
    refreshNav();
  } catch (err) { showError('#bench-error', err); }
});

function renderBenchmark(data) {
  $('#bench-results').hidden = false;
  const cols = ['controller', 'stable', 'settling [s]', 'overshoot [%]',
                'effort ∫u²dt', 'Ms', 'GM [dB]', 'PM [°]'];
  const rows = data.table.map(r => {
    if (r.error) {
      return `<tr><td>${escapeHtml(r.controller)}</td>` +
        `<td colspan="7" class="error-text">${escapeHtml(r.error)}</td></tr>`;
    }
    return `<tr><td>${escapeHtml(r.controller)}</td>` +
      `<td>${r.stable ? '✓' : '<span class="error-text">✗</span>'}</td>` +
      `<td>${fmt(r.settling_time)}</td><td>${fmt(r.overshoot_pct)}</td>` +
      `<td>${fmt(r.control_effort)}</td><td>${fmt(r.Ms)}</td>` +
      `<td>${fmt(r.gain_margin_db)}</td><td>${fmt(r.phase_margin_deg)}</td></tr>`;
  }).join('');
  $('#bench-table').innerHTML = `<div class="matrix-wrap"><table class="bench">` +
    `<thead><tr>${cols.map(c => `<th>${c}</th>`).join('')}</tr></thead>` +
    `<tbody>${rows}</tbody></table></div>`;

  const t = data.traces.t;
  renderLines($('#bench-plot-y'), t,
    Object.entries(data.traces.y).map(([name, values]) => ({ name, values })),
    { xlabel: 't [s]', width: 620 });
  renderLines($('#bench-plot-u'), t,
    Object.entries(data.traces.u).map(([name, u]) => ({
      name, values: u.map(row => row.reduce((s, v) => s + v * v, 0)) })),
    { xlabel: 't [s]', width: 620 });
}

/* ---------- step 7: export ---------- */

$('#btn-export').addEventListener('click', async () => {
  showError('#export-error', null);
  try {
    const data = await api('/api/export', {
      output_dir: $('#export-dir').value.trim(),
      include_mat: $('#export-mat').checked,
    });
    $('#export-results').hidden = false;
    $('#export-files').innerHTML = data.files.map(f =>
      `<li><code>${escapeHtml(data.output_dir)}/${escapeHtml(f)}</code></li>`)
      .join('');
    $('#export-commands').textContent =
      `cd ${data.output_dir}\n` + data.commands.join('\n');
  } catch (err) { showError('#export-error', err); }
});

/* ---------- boot ---------- */

$$('#sidebar .step').forEach(el =>
  el.addEventListener('click', () => goto(el.dataset.step)));
$$('button[data-goto]').forEach(el =>
  el.addEventListener('click', () => goto(el.dataset.goto)));
$('#next-robot').addEventListener('click', () => goto('joints'));
$('#urdf-source').addEventListener('keydown', (e) => {
  if (e.key === 'Enter') $('#btn-load').click();
});

let viewerOk = false;
try {
  initViewer($('#viewport'), $('#viewport-status'));
  viewerOk = true;
} catch (err) {
  console.error('3D viewer unavailable:', err);
  $('#viewport-status').textContent =
    `3D viewer unavailable (${err.message}) — the wizard still works`;
}

(async () => {
  try {
    const st = await api('/api/state');
    if (st.prefill_urdf) $('#urdf-source').value = st.prefill_urdf;
    if (st.output_dir) $('#export-dir').value = st.output_dir;
    if (st.load) applyLoad(st.load);
    if (st.linearize) {
      state.lin = st.linearize;
      renderLinearize(st.linearize);
    }
    if (st.design) { state.design = st.design; renderDesign(st.design); }
    if (st.benchmark) {
      state.benchmark = st.benchmark;
      renderBenchmark(st.benchmark);
    }
    refreshNav();
    if (st.prefill_urdf && !st.load) $('#btn-load').click();
  } catch (err) {
    console.error('state rehydration failed:', err);
  }
})();
