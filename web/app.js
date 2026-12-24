// K2 motor tuning panel: talks to Moonraker over its websocket, reads the
// k2_motor_tuning and motor_control status, sends the plugin's G-code
// commands and draws the reports. It moves or writes nothing by itself:
// every command that does is behind a confirmation.
//
// This file may be distributed under the terms of the GNU GPLv3 license.
'use strict';

const qs = new URLSearchParams(location.search);
const HOST = qs.get('moonraker') || location.host;   // ?moonraker=ip:7125 to develop
const SECURE = location.protocol === 'https:';
const HTTP = (SECURE ? 'https://' : 'http://') + HOST;
const WS = (SECURE ? 'wss://' : 'ws://') + HOST + '/websocket';
const DATA = 'k2_motor_tuning';
const OBJECTS = {
  k2_motor_tuning: null,
  motor_control: ['params', 'motor_ready', 'faults', 'temperatures', 'readiness'],
  toolhead: ['homed_axes'],
  print_stats: ['state'],
  webhooks: ['state', 'state_message'],
};
// the parameters the tuning commands change (plugin's bounds.py)
const TUNED = [
  ['spd_kp', 'controller_spd_loop_pid_param_kp', 'speed loop kp'],
  ['spd_ki', 'controller_spd_loop_pid_param_ki', 'speed loop ki'],
  ['pos_kp', 'controller_pos_loop_pid_param_kp', 'position loop kp'],
  ['leso_b0k', 'controller_leso_param_b0k', 'plant gain scale b0k'],
  ['iaib_filter_fc', 'controller_cur_filter_param_fc', 'current filter corner'],
  ['leso_z3k', 'controller_leso_param_z3k', 'disturbance compensation z3k (experimental)'],
];
const METRICS = ['settle_um', 'cruise_um', 'rest_um', 'hf', 'ring_hz', 'accel_ratio'];
const UNITS = {settle_um: 'µm', cruise_um: 'µm', rest_um: 'µm', hf: 'mm/s²',
  ring_hz: 'Hz', accel_ratio: ''};
const TABS = [['overview', 'Overview'], ['parameters', 'Parameters'],
  ['tests', 'Tests'], ['reports', 'Reports'], ['calibration', 'Motor calibration'],
  ['console', 'Console']];

const S = {connected: false, klippy: null, status: {}, api: null, files: [],
  reports: [], report: null, reportName: null, stock: {}, verify: null, resonance: null, console: [], readAt: null,
  calibrateStep: sessionStorage.getItem('k2mt-calibrate'), errors: []};
const gated = [];  // [button, need] pairs, enabled by updateUi()
let showCurrent = () => {};  // the compare form's "now" hint, set by buildTests()

// -- DOM helpers ------------------------------------------------------------
function h(tag, props, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(props || {})) {
    if (v == null || v === false) continue;
    if (k.startsWith('on')) el.addEventListener(k.slice(2), v);
    else if (k === 'class') el.className = v;
    else if (k === 'style') el.style.cssText = v;
    else el.setAttribute(k, v === true ? '' : v);
  }
  for (const k of kids.flat(Infinity)) {
    if (k != null && k !== false) el.append(k instanceof Node ? k : String(k));
  }
  return el;
}
const NS = 'http://www.w3.org/2000/svg';
function s(tag, attrs, ...kids) {
  const el = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs || {})) el.setAttribute(k, v);
  for (const k of kids.flat()) {
    if (k != null) el.append(k instanceof Node ? k : String(k));
  }
  return el;
}
const $ = id => document.getElementById(id);
function fmt(v, digits = 4) {
  if (v == null) return '–';
  if (typeof v !== 'number') return String(v);
  return Number.isInteger(v) ? String(v) : String(+v.toPrecision(digits));
}
const pct = v => v == null ? '–' : (v > 0 ? '+' : '') + (100 * v).toFixed(1) + ' %';
function button(text, onclick, need, cls) {
  const b = h('button', {class: 'b ' + (cls || ''), onclick}, text);
  if (need) gated.push([b, need]);
  return b;
}

// -- Moonraker --------------------------------------------------------------
let ws = null;
let nextId = 1;
const pending = new Map();

function connect() {
  ws = new WebSocket(WS);
  ws.onopen = () => { S.connected = true; start(); };
  ws.onclose = () => {
    S.connected = false;
    for (const p of pending.values()) p.reject(new Error('connection lost'));
    pending.clear();
    updateUi();
    setTimeout(connect, 3000);
  };
  ws.onmessage = ev => {
    const m = JSON.parse(ev.data);
    if (m.id != null && pending.has(m.id)) {
      const p = pending.get(m.id);
      pending.delete(m.id);
      if (m.error) p.reject(new Error(m.error.message)); else p.resolve(m.result);
      return;
    }
    const arg = (m.params || [])[0];
    switch (m.method) {
      case 'notify_status_update': merge(arg); break;
      case 'notify_gcode_response': log(arg); break;
      case 'notify_klippy_ready': start(); break;
      case 'notify_klippy_shutdown':
      case 'notify_klippy_disconnected':
        S.klippy = m.method.slice(14); updateUi(); break;
      case 'notify_filelist_changed':
        if (JSON.stringify(arg).includes(DATA)) refreshFiles();
        break;
    }
  };
}

function rpc(method, params) {
  return new Promise((resolve, reject) => {
    if (!ws || ws.readyState !== 1) return reject(new Error('not connected'));
    const id = nextId++;
    pending.set(id, {resolve, reject});
    ws.send(JSON.stringify({jsonrpc: '2.0', method, params, id}));
  });
}

async function start() {
  try {
    const info = await rpc('printer.info');
    S.klippy = info.state;
    if (info.state === 'ready') {
      const r = await rpc('printer.objects.subscribe', {objects: OBJECTS});
      S.status = r.status;
      const q = await rpc('printer.objects.query',
        {objects: {motor_control: ['param_api']}});
      S.api = (q.status.motor_control || {}).param_api || null;
    }
  } catch (e) {
    alertError('Moonraker: ' + e.message);
  }
  refreshFiles();
  renderAll();
}

function merge(diff) {
  let params = false;
  for (const [obj, fields] of Object.entries(diff || {})) {
    S.status[obj] = Object.assign({}, S.status[obj], fields);
    if (obj === 'motor_control' && 'params' in fields) params = true;
  }
  const mt = S.status.k2_motor_tuning || {};
  if (mt.last_report && mt.last_report !== S.lastReport) {
    S.lastReport = mt.last_report;
    refreshFiles();
  }
  if (params) { renderParams(); renderOverview(); renderCalibration(); showCurrent(); }
  updateUi();
}

async function gcode(script) {
  log(script, 'cmd');
  try {
    await rpc('printer.gcode.script', {script});
  } catch (e) {
    alertError(script.split(' ')[0] + ': ' + e.message);
  }
}

async function refreshFiles() {
  for (const [key, path] of [['files', DATA], ['reports', DATA + '/reports']]) {
    try {
      const r = await rpc('server.files.get_directory', {path: 'config/' + path});
      S[key] = (r.files || []).sort((a, b) => b.modified - a.modified);
    } catch (e) {
      S[key] = [];
    }
  }
  await loadSaved();
  renderReports();
  renderOverview();
}

function fileUrl(path) {
  return HTTP + '/server/files/config/' + path.split('/').map(encodeURIComponent).join('/');
}

// -- state ------------------------------------------------------------------
const mt = () => S.status.k2_motor_tuning;
const axes = () => ((S.status.motor_control || {}).params || {}).axes || {};

function table() {
  // the API's parameter table of the motors' firmware, {} when unknown
  const fw = (axes().x || {}).firmware;
  return (S.api && fw && S.api.tables && S.api.tables[fw]) ? S.api.tables[fw].params : {};
}
function nameOf(key) {
  for (const [n, p] of Object.entries(table())) if (p.key === key || n === key) return n;
  return key;
}
const ram = (axis, name) => ((axes()[axis] || {}).values || {})[name];
const hasValues = () => Object.keys((axes().x || {}).values || {}).length > 0;

function apiProblem() {
  if (!S.api) return 'this Kalico has no motor parameter API (kalico-k2pro PR #121)';
  if (S.api.version !== 1) return 'unknown motor parameter API version ' + S.api.version;
  const x = axes().x || {};
  if (x.param_version != null && !x.writable) {
    return 'the motors report parameter version ' + x.param_version +
      ', which the API cannot write';
  }
  return null;
}

function blocker(need) {
  if (!S.connected) return 'not connected to Moonraker';
  if (S.klippy !== 'ready') return 'Klipper is ' + (S.klippy || 'not ready');
  const m = mt();
  if (!m) return 'the k2_motor_tuning plugin is not loaded';
  if (m.state !== 'idle') return 'a ' + m.state + ' run is active';
  const ps = (S.status.print_stats || {}).state;
  if (ps === 'printing' || ps === 'paused') return 'a print is ' + ps;
  const homed = (S.status.toolhead || {}).homed_axes || '';
  if (need.includes('move') && ![...'xy'].every(a => homed.includes(a))) {
    return 'home X and Y first';
  }
  if (need.includes('zhomed') && !homed.includes('z')) {
    return 'home all axes first, with the bed clear: the resonance test moves to its probe point';
  }
  if (need.includes('api') && !S.api) return 'needs Kalico\'s motor parameter API (PR #121)';
  if (need.includes('write')) return apiProblem();
  return null;
}

// -- confirmation dialog ----------------------------------------------------
function confirmDialog(title, body, okText, mustTick) {
  const dlg = $('dialog');
  return new Promise(resolve => {
    const ok = h('button', {class: 'b primary', disabled: !!mustTick}, okText || 'Start');
    const tick = mustTick ? h('input', {type: 'checkbox', onchange: e => {
      ok.disabled = !e.target.checked;
    }}) : null;
    const close = v => { dlg.close(); resolve(v); };
    ok.onclick = () => close(true);
    dlg.replaceChildren(h('h2', {}, title), ...[body].flat(),
      tick && h('p', {}, h('label', {}, tick, mustTick)),
      h('div', {class: 'row', style: 'justify-content:flex-end'},
        h('button', {class: 'b', onclick: () => close(false)}, 'Cancel'), ok));
    dlg.onclose = () => resolve(false);
    dlg.showModal();
  });
}
const BED = 'The bed is clear and nothing can hit the toolhead';
const MOVES = h('p', {}, 'The toolhead moves at the bed centre along X, Y and the ' +
  'two diagonals: at the plugin\'s z_height when Z is homed, else at the current ' +
  'height without moving Z.');

// -- header, alerts, run card -----------------------------------------------
function alertError(text, info) {
  S.errors.push({text, info});
  renderAlerts();
}
function renderAlerts() {
  const m = mt() || {};
  const items = S.errors.map((e, i) => h('div', {class: 'alert' + (e.info ? ' info' : '')},
    h('span', {}, e.text), button('dismiss', () => { S.errors.splice(i, 1); renderAlerts(); })));
  if (m.interrupted) items.unshift(h('div', {class: 'alert'}, h('span', {}, m.interrupted)));
  $('alerts').replaceChildren(...items);
}

function updateUi() {
  const st = S.status;
  const m = mt();
  const ps = (st.print_stats || {}).state;
  const homed = (st.toolhead || {}).homed_axes || '';
  const mc = st.motor_control || {};
  const chip = (t, c) => h('span', {class: 'chip ' + (c || '')}, t);
  $('facts').replaceChildren(
    chip(S.connected ? 'Moonraker' : 'offline', S.connected ? 'good' : 'bad'),
    chip('Klipper ' + (S.klippy || '?'), S.klippy === 'ready' ? 'good' : 'bad'),
    chip(m ? 'plugin ' + m.state : 'plugin missing', m ? (m.state === 'idle' ? 'good' : 'warn') : 'bad'),
    chip('print ' + (ps || '?'), ps === 'printing' || ps === 'paused' ? 'warn' : ''),
    chip('homed ' + (homed || 'none'), homed.includes('x') && homed.includes('y') ? 'good' : 'warn'),
    chip(mc.motor_ready ? 'motors ready' : 'motors not ready', mc.motor_ready ? 'good' : 'bad'),
    chip(apiProblem() ? 'writes off' : 'writes on', apiProblem() ? 'warn' : 'good'));
  for (let i = gated.length; i--;) if (!gated[i][0].isConnected) gated.splice(i, 1);
  for (const [b, need] of gated) {
    const why = blocker(need);
    b.disabled = !!why;
    b.title = why || '';
  }
  const run = $('run');
  run.hidden = !m || m.state === 'idle';
  if (!run.hidden) {
    const p = m.progress || {};
    const frac = p.total ? Math.min(1, p.done / p.total) : null;
    run.replaceChildren(
      h('h2', {}, 'Running: ' + m.state),
      h('div', {}, p.text || ''),
      frac != null && h('div', {class: 'bar'}, h('div', {style: 'width:' + (100 * frac) + '%'})),
      h('div', {class: 'row'},
        button(m.stop_requested ? 'Stop requested' : 'Stop after this stroke', stop),
        button('Emergency stop', emergency, null, 'danger')),
      h('div', {class: 'dim small'}, 'A stopped or failed run writes its starting ' +
        'motor values back. An emergency stop needs FIRMWARE_RESTART afterwards.'));
  }
  renderAlerts();
}

async function stop() {
  try { await rpc('printer.k2_motor_tuning.stop'); } catch (e) { alertError('stop: ' + e.message); }
}
async function emergency() {
  if (await confirmDialog('Emergency stop', h('p', {}, 'Klipper stops at once and ' +
      'needs FIRMWARE_RESTART.'), 'Emergency stop')) {
    rpc('printer.emergency_stop').catch(e => alertError(e.message));
  }
}

// -- tabs -------------------------------------------------------------------
function showTab(name) {
  for (const [t] of TABS) $('tab-' + t).hidden = t !== name;
  for (const b of $('tabs').children) b.classList.toggle('on', b.dataset.tab === name);
  history.replaceState(null, '', '?' + new URLSearchParams(
    Object.assign(Object.fromEntries(qs), {tab: name})));
}

function renderAll() {
  renderOverview(); renderParams(); renderCalibration(); renderReports(); showCurrent(); updateUi();
}

// -- names, groups, values --------------------------------------------------
// the parameters that matter for tuning, in the order the findings rank them
const KEY_PARAMS = ['spd_kp', 'leso_wp', 'leso_ws', 'cur_kp', 'zazen_gain_spd_kp', 'pos_kp', 'spd_ki'];
const LABELS = {
  pos_kp: 'position loop gain', spd_kp: 'speed loop gain', spd_ki: 'speed loop integral gain',
  cur_kp: 'current loop gain', cur_ki: 'current loop integral gain',
  iaib_filter_en: 'current filter on', iaib_filter_fc: 'current filter corner',
  leso_wp: 'observer bandwidth, position', leso_ws: 'observer bandwidth, speed',
  leso_wd: 'observer bandwidth, disturbance', leso_b0k: 'plant gain scale',
  leso_z3k: 'disturbance compensation', fwc_en: 'field weakening on',
  fwc_I_max: 'field weakening current limit', fwc_wm_base: 'field weakening from',
  zazen_en: 'idle mode on', zazen_trigger_time_s: 'idle mode after',
  zazen_gain_spd_kp: 'idle: speed loop gain factor', zazen_gain_spd_ki: 'idle: speed integral factor',
  zazen_gain_cur_kp: 'idle: current loop gain factor', zazen_gain_cur_ki: 'idle: current integral factor',
  protect_pos_tracking_error_maximum_rad: 'tracking error limit',
  protect_pos_tracking_error_time_s: 'tracking error time',
  stall_cur_A: 'stall current', stall_pos_err_rad: 'stall position error', stall_mode: 'stall mode',
  elec_offset: 'electrical offset', elec_offset_err_deg: 'electrical offset residual',
  motor_R: 'winding resistance', motor_L: 'winding inductance', motor_Ke: 'back-EMF constant',
};
const GROUPS = [
  ['Position and speed loops', /^(pos_|spd_)/],
  ['Observer', /^leso_/],
  ['Current loop', /^(cur_|iaib_|en_ffd_)/],
  ['Idle mode', /^zazen_/],
  ['Field weakening', /^fwc_/],
  ['Protection', /^protect_/],
  ['Stall detection (homing)', /^stall_/],
  ['Electrical calibration', /^(elec_|ud_cal|encoder_|phase_order|motion_dir)/],
  ['Motor and driver board', /^(motor_|driver_board|pwm_|task_|step_|mcu_input|singleturn|emergency_pin)/],
  ['Firmware and flash', /./],
];
const groupOf = n => GROUPS.find(([, re]) => re.test(n))[0];
const label = n => LABELS[n] || n;
const same = (a, b) => a != null && b != null && Math.abs(a - b) <= 1e-5 * Math.max(Math.abs(a), Math.abs(b)) + 1e-9;
const MOTOR_DIAGONAL = {x: '+X−Y', y: '+X+Y'};
function when(stamp) {
  const m = /^(\d{4})(\d\d)(\d\d)-(\d\d)(\d\d)/.exec(stamp || '');
  if (!m) return stamp || '';
  const mon = 'Jan Feb Mar Apr May Jun Jul Aug Sep Oct Nov Dec'.split(' ')[+m[2] - 1];
  return `${+m[3]} ${mon} ${m[1]} ${m[4]}:${m[5]}`;
}
// a change as whole percent, with a real minus sign
const pc = v => v == null ? '–' : (v < 0 ? '−' : '+') + Math.abs(Math.round(100 * v)) + ' %';
const tone = c => !c ? '' : c.verdict === 'better' ? 'better' : c.verdict === 'worse' ? 'worse' : 'flat';
async function fetchJson(path) {
  try {
    const r = await fetch(fileUrl(path), {cache: 'no-store'});
    return r.ok ? await r.json() : null;
  } catch (e) {
    return null;
  }
}
// the stock values (the motors' RAM saved before this tool first changed
// anything), the newest verification and the newest resonance test
async function loadSaved() {
  S.stock = {};
  for (const a of ['x', 'y']) {
    if (S.files.some(f => f.filename === 'stock-' + a + '.json')) {
      S.stock[a] = ((await fetchJson(DATA + '/stock-' + a + '.json')) || {params: {}}).params.ram || null;
    }
  }
  S.verify = S.resonance = null;
  for (const f of S.reports.filter(f => /^(verify|auto|resonance)-.*\.json$/.test(f.filename)).slice(0, 8)) {
    if (S.verify && S.resonance) break;
    const r = await fetchJson(DATA + '/reports/' + f.filename);
    if (!r) continue;
    if (!S.verify && r.motors) S.verify = Object.assign(verifyPart(r), {name: f.filename});
    if (!S.resonance && r.resonance && r.resonance.axes) {
      S.resonance = Object.assign({}, r.resonance, {name: f.filename, created: r.created});
    }
  }
}
// the verification of a report: a verify report itself, or the last part of
// an automatic run
function verifyPart(r) {
  if (r.kind !== 'auto') return r;
  return Object.assign({}, r, {settings: Object.assign({}, r.settings,
    {speeds: r.settings.verify_speeds, pairs: r.settings.verify_pairs})});
}
// the values the verification switched that are no longer in use
function verifyOutdated() {
  const v = S.verify;
  if (!v) return [];
  const out = [];
  for (const [a, m] of Object.entries(v.motors)) {
    for (const [n, val] of Object.entries(m.now || {})) {
      const now = ram(a, n);
      if (now != null && !same(now, val)) out.push('motor ' + a + ' ' + n + ' ' + fmt(val) + ' → ' + fmt(now));
    }
  }
  return out;
}

// -- the verification dialog ------------------------------------------------
const VERIFY_SPEEDS = '8,10,12,15,20,25,30,40,60,100,150';
async function verifyDialog() {
  const motors = h('select', {}, h('option', {value: 'XY'}, 'X and Y'),
    h('option', {value: 'X'}, 'X'), h('option', {value: 'Y'}, 'Y'));
  const pairs = num('pairs', 3, {min: 2, max: 5});
  const speeds = h('input', {value: VERIFY_SPEEDS, size: 34});
  const est = h('span', {class: 'dim'});
  const plan = h('div', {class: 'small'});
  const update = () => {
    const ms = motors.value.toLowerCase().split('');
    const n = speeds.value.split(',').filter(v => v.trim()).length;
    // measured on the reference printer: about 12 s per speed, 25 s per switch
    est.textContent = 'about ' + Math.round(ms.length * pairs.value * 2 * (n * 12 + 25) / 60) + ' minutes';
    plan.replaceChildren(...ms.map(a => {
      const st = S.stock[a];
      if (!st) return h('p', {class: 'worse'}, 'motor ' + a + ': no stock values saved yet');
      const diff = Object.keys(table()).filter(k => table()[k].writable && st[k] != null &&
        ram(a, k) != null && !same(st[k], ram(a, k)));
      return h('p', {}, 'motor ' + a + ': ', diff.length ? diff.map(k => k + ' ' + fmt(st[k]) + ' → ' +
        fmt(ram(a, k))).join(', ') : h('span', {class: 'dim'}, 'runs its stock values, nothing to compare'));
    }));
  };
  for (const el of [motors, pairs, speeds]) el.oninput = el.onchange = update;
  update();
  if (await confirmDialog('Verify: stock values against the values in use', [
    h('p', {}, 'Each motor runs a speed sweep on its own diagonal with its stock values and one ' +
      'with the values in use, in pairs, in random order. The report shows how much of the ' +
      'motor\'s vibration the values in use remove, per speed and overall.'),
    form([['motors', motors], ['pairs', pairs], ['speeds (mm/s)', speeds], ['time', est]]),
    h('div', {}, h('b', {}, 'Values switched'), plan),
    h('p', {class: 'dim small'}, 'Only the motor\'s RAM is written, never its flash; the values in ' +
      'use come back at the end, also after a stop or a failure. X and Y are homed after each ' +
      'switch; Z does not move.')], 'Start', BED)) {
    gcode('MOTOR_TUNING_VERIFY MOTOR=' + motors.value + ' PAIRS=' + pairs.value +
      ' SPEEDS=' + speeds.value.replace(/\s/g, ''));
  }
}
// -- the resonance test -------------------------------------------------------
async function resonanceDialog() {
  const pairs = num('pairs', 2, {min: 1, max: 4});
  const est = h('span', {class: 'dim'});
  // measured on the reference printer: about 4 minutes per turn on X and Y
  pairs.oninput = pairs.onchange = () => { est.textContent = 'about ' + pairs.value * 8 + ' minutes'; };
  pairs.oninput();
  if (await confirmDialog('Resonance test: stock values against the values in use', [
    h('p', {}, 'Runs Klipper\'s resonance test on X and on Y with the stock motor values and with ' +
      'the values in use, in turns, both motors together. The report shows the two spectra, how ' +
      'much vibration the configured input shaper leaves with each, the acceleration a shaper ' +
      'allows for the same vibration left, and the shaper frequency to set if the resonance moved.'),
    form([['pairs of tests per axis', pairs], ['time', est]]),
    h('p', {class: 'dim small'}, 'The toolhead goes to the resonance test\'s probe point and Z moves ' +
      'to its height. Only the motors\' RAM is written; the values in use come back at the end, ' +
      'also after a stop or a failure. A stop takes effect when the test of the axis under way ' +
      'ends. The input shaper is not changed.')], 'Start', BED)) {
    gcode('MOTOR_TUNING_RESONANCE PAIRS=' + pairs.value);
  }
}
// -- the one-click run --------------------------------------------------------
// as the plugin's AUTO_STEPS: group, parameters, values tried above the base
const AUTO_STEPS = [['speed loop gain', ['spd_kp'], [0.04, 0.05]],
  ['observers', ['leso_wp', 'leso_ws'], [6000]], ['current loop gain', ['cur_kp'], [3.25]]];
async function autoDialog() {
  const motors = h('select', {}, h('option', {value: 'XY'}, 'X and Y'),
    h('option', {value: 'X'}, 'X'), h('option', {value: 'Y'}, 'Y'));
  const fromStock = h('input', {type: 'checkbox'});
  const est = h('span', {class: 'dim'});
  const plan = h('div', {class: 'small'});
  const update = () => {
    const ms = motors.value.toLowerCase().split('');
    let steps = 0;
    plan.replaceChildren(...ms.map(a => {
      const st = S.stock[a] || {};
      const base = n => fromStock.checked && st[n] != null ? st[n] : ram(a, n);
      const tries = AUTO_STEPS.flatMap(([g, names, ladder]) => base(names[0]) == null ? []
        : ladder.filter(v => v > base(names[0]) * (1 + 1e-6)).map(v => g + ' ' + fmt(v)));
      steps += tries.length;
      return h('p', {}, 'motor ' + a + ': ', tries.length ? 'tries ' + tries.join(', ')
        : h('span', {class: 'dim'}, 'already at the values this run tries: homing check and verification only'));
    }));
    // measured on the reference printer: about 12 s per speed, 25 s per switch, 10 s per homing
    const s = steps * 2 * 2 * (5 * 12 + 25) + 20 * 10 + ms.length * 3 * 2 * (11 * 12 + 25) +
      (zHomed() ? 16 * 60 : 0);
    est.textContent = 'up to about ' + Math.round(s / 60) + ' minutes';
  };
  for (const el of [motors, fromStock]) el.oninput = el.onchange = update;
  update();
  if (await confirmDialog('Tune the motors automatically', [
    h('p', {}, 'One run does everything, for each motor on its own diagonal:'),
    h('ol', {class: 'small'},
      h('li', {}, h('b', {}, 'Tuning. '), 'Speed loop gain 0.04 then 0.05 (the idle gain follows, so the ' +
        'motor hums no more at rest), observers 6000, current loop gain 3.25. Each step is measured ' +
        'against the best values so far with speed sweeps in pairs, in random order, and kept only ' +
        'when the motor vibrates less and nothing gets worse. A group stops at its first step not kept.'),
      h('li', {}, h('b', {}, 'Homing check. '), '20 homings with the new values. If one fails, the speed ' +
        'loop goes one step back and the check runs again; a second failure keeps nothing.'),
      h('li', {}, h('b', {}, 'Save. '), 'The kept values go into [motor_control], after a dated copy of ' +
        'that file.'),
      h('li', {}, h('b', {}, 'Verification. '), 'Stock values against the new ones: the before and after ' +
        'report on the Overview.'),
      h('li', {}, h('b', {}, 'Resonance test. '), zHomed() ? 'Klipper\'s resonance test on X and Y, stock ' +
        'values against the new ones: what the new values mean for input shaping, and the shaper ' +
        'frequency to set if a resonance moved.' : h('span', {class: 'worse'}, 'Skipped: Z is not ' +
        'homed. Home all axes first to have it, or run it later from the Overview.'))),
    form([['motors', motors], ['start from the stock values', fromStock], ['time', est]]),
    h('div', {}, h('b', {}, 'Steps'), plan),
    h('p', {class: 'dim small'}, 'Only the motor\'s RAM is written, never its flash. A stop or a failure ' +
      'before saving puts the values from before the run back. X and Y are homed after each switch; ' +
      'Z moves only when it is homed: to the plugin\'s z_height and to the resonance test\'s height.')],
  'Start', BED)) {
    gcode('MOTOR_TUNING_AUTO MOTOR=' + motors.value + (fromStock.checked ? ' FROM_STOCK=1' : ''));
  }
}
async function homeDialog() {
  if (await confirmDialog('Home X and Y', h('p', {}, 'Runs G28 X Y; Z is not homed ' +
      'and does not move.'), 'Home', BED)) gcode('G28 X Y');
}

// -- overview ---------------------------------------------------------------
const zHomed = () => ((S.status.toolhead || {}).homed_axes || '').includes('z');
function nextStep() {
  if (!S.connected || S.klippy !== 'ready' || !mt()) return null;
  const mc = S.status.motor_control || {};
  const faulty = ['x', 'y'].filter(a => { const f = (mc.faults || {})[a] || {}; return f.error_code || f.warning_code; });
  if (faulty.length) return [h('span', {}, 'Motor ' + faulty.join(' and ') + ' reports a fault.'),
    button('Motor calibration', () => showTab('calibration'))];
  const homed = (S.status.toolhead || {}).homed_axes || '';
  if (!homed.includes('x') || !homed.includes('y')) return [h('span', {},
    'Verify and the tests need X and Y homed. Z is not homed and does not move.'),
  button('Home X and Y…', homeDialog, 'idle', 'primary')];
  if (!hasValues()) return [h('span', {}, 'Read the motor parameters to see the values in use.'),
    button('Read parameters', () => gcode('MOTOR_PARAM_DUMP AXIS=XY'), 'idle api', 'primary')];
  if (!S.verify) return [h('span', {}, 'Not tuned or verified yet: the automatic run tunes the ' +
    'motors, checks homing, saves and shows the result against stock.'),
  button('Tune automatically…', autoDialog, 'move write', 'primary')];
  const old = verifyOutdated();
  if (old.length) return [h('span', {}, 'The values in use changed since the last verification (' +
    old.join(', ') + ').'), button('Verify…', verifyDialog, 'move write', 'primary')];
  return null;
}

function resultTile(axis) {
  const v = S.verify, m = v && v.motors[axis];
  const head = 'motor ' + axis.toUpperCase() + ' · diagonal ' + MOTOR_DIAGONAL[axis];
  if (!m) return h('div', {class: 'card tile'}, h('div', {class: 'dim small'}, head),
    h('div', {class: 'big flat'}, 'not verified'), h('div', {class: 'dim small'},
      'Tune automatically or Verify compares the stock values with the values in use.'));
  if (m.same) return h('div', {class: 'card tile'}, h('div', {class: 'dim small'}, head),
    h('div', {class: 'big flat'}, 'stock'), h('div', {class: 'dim small'}, 'runs its stock values'));
  const o = m.summary.overall, c = o.motor_um, ps = o.per_speed || {};
  const sp = v.settings.speeds;
  return h('div', {class: 'card tile'},
    h('div', {class: 'dim small'}, head, ' · verified ', when(v.created), ' · ', fmt(Math.min(...sp)), '–',
      fmt(Math.max(...sp)), ' mm/s'),
    h('div', {class: 'big ' + tone(c)}, pc(c.change)),
    h('div', {class: 'dim small'}, 'motor vibration', c.lo != null ? ' · 95 % ' + pc(c.lo) + ' … ' + pc(c.hi) : '',
      ps.best != null ? ' · per speed ' + pc(ps.weakest) + ' … ' + pc(ps.best) : '',
      ' · all vibration ', pc(o.vib_um.change), ' · noise ', pc(o.noise.change),
      c.verdict !== 'better' ? h('div', {}, c.verdict) : ''));
}

function resultChart(axis) {
  const v = S.verify, m = v && v.motors[axis];
  if (!m || m.same) return null;
  return h('div', {class: 'card'},
    h('h2', {}, 'Motor ' + axis.toUpperCase() + ': motor vibration, stock against in use'),
    h('div', {class: 'dim small'}, 'verification ', when(v.created), ' · shaded = vibration removed · ',
      h('a', {href: '#', onclick: e => { e.preventDefault(); showTab('reports'); openReport(v.name); }}, 'details')),
    harmonicsPlot(m));
}

// the newest resonance test in short: per axis the peak, the acceleration a
// shaper allows and what to do with the configured shaper
function shapingCard() {
  const r = S.resonance;
  const open = e => { e.preventDefault(); showTab('reports'); openReport(r.name); };
  return h('div', {class: 'card'}, h('h2', {}, 'Resonance and input shaping'),
    !r ? h('p', {class: 'dim small'}, 'Not measured yet. The motor values move the frame\'s ' +
      'resonances a little, so a tuning run ends with Klipper\'s resonance test: before and after, ' +
      'and the shaper frequency to set.')
      : [h('div', {class: 'dim small'}, 'resonance test ', when(r.created), ' · ',
        r.same ? 'the motors ran their stock values' : 'stock values against the values in use', ' · ',
        h('a', {href: '#', onclick: open}, 'details')),
      h('table', {class: 'compact'}, h('tr', {}, ['axis', 'peak', 'peak height', 'max accel, 1 % left',
        'input shaper'].map((t, i) => h('th', {class: i && i < 4 ? 'num' : ''}, t))),
      Object.entries(r.axes).map(([axis, e]) => {
        const a = e.a, b = e.b, acc = m => m && m.accel[0].max_accel;
        return h('tr', {}, h('td', {}, axis.toUpperCase()),
          h('td', {class: 'num'}, a ? fmt(a.peak_hz, 3) + ' → ' : '', fmt(b.peak_hz, 3), ' Hz'),
          h('td', {class: 'num ' + rtone(ratio(a && a.peak, b.peak), -1)}, a ? pc(ratio(a.peak, b.peak)) : '–'),
          h('td', {class: 'num ' + rtone(ratio(acc(a), acc(b)), 1)}, acc(b) ? fmt(Math.round(acc(b))) : '–',
            a && acc(a) && acc(b) ? ' (' + pc(ratio(acc(a), acc(b))) + ')' : ''),
          h('td', {class: e.proposal ? 'worse' : ''}, shaperAdvice(axis, e)));
      }))],
    h('div', {class: 'row'}, button('Resonance test…', resonanceDialog, 'move write zhomed')));
}

function settingsCard() {
  const mc = S.status.motor_control || {};
  const status = a => {
    const f = (mc.faults || {})[a] || {}, t = (mc.temperatures || {})[a] || {};
    const bad = f.error_code || f.warning_code;
    return h('span', {class: bad ? 'worse' : 'dim'}, 'motor ' + a.toUpperCase() + ': ',
      t.valid ? fmt(t.temperature, 3) + ' °C' : '– °C', ' · ', bad ? [...(f.error_labels || []),
        ...(f.warning_labels || [])].join(', ') || 'fault' : 'no fault');
  };
  const stockOf = n => {
    const sx = (S.stock.x || {})[n], sy = (S.stock.y || {})[n];
    return sx == null ? fmt(sy) : sy == null || same(sx, sy) ? fmt(sx) : fmt(sx) + ' / ' + fmt(sy);
  };
  const cell = (a, n) => {
    const v = ram(a, n), st = (S.stock[a] || {})[n];
    return h('td', {class: 'num' + (v != null && st != null && !same(v, st) ? ' tuned' : '')}, fmt(v));
  };
  return h('div', {class: 'card'}, h('h2', {}, 'Motor settings'),
    h('div', {class: 'row small'}, status('x'), status('y')),
    h('table', {class: 'compact'}, h('tr', {}, h('th', {}, 'parameter'), h('th', {class: 'num'}, 'stock'),
      h('th', {class: 'num'}, 'X'), h('th', {class: 'num'}, 'Y')),
    KEY_PARAMS.map(n => h('tr', {}, h('td', {}, label(n), ' ', h('code', {class: 'dim small'}, n)),
      h('td', {class: 'num dim'}, stockOf(n)), cell('x', n), cell('y', n)))),
    h('div', {class: 'dim small'}, 'Blue: different from stock. ',
      h('a', {href: '#', onclick: e => { e.preventDefault(); showTab('parameters'); }}, 'All parameters'),
      hasValues() ? '' : ' · press "Read parameters" to see the values'));
}

function renderOverview() {
  const next = nextStep();
  const actions = h('div', {class: 'card'}, h('h2', {}, 'Actions'),
    h('div', {class: 'row'},
      button('Tune automatically…', autoDialog, 'move write', 'primary'),
      button('Verify…', verifyDialog, 'move write'),
      button('Speed sweep…', () => showTab('tests')),
      button('Home X and Y…', homeDialog, 'idle'),
      button('Read parameters', () => gcode('MOTOR_PARAM_DUMP AXIS=XY'), 'idle api'),
      button('Save a backup', () => gcode('MOTOR_TUNING_BACKUP'), 'idle write')),
    h('p', {class: 'dim small'}, 'Tune automatically: tuning, homing check, save, verification and ' +
      'resonance test in one run. Verify: only the stock values against the values in use, the result shown ' +
      'above. Change values in Parameters; search limits and check homing in Tests.'),
    apiProblem() && h('p', {class: 'small worse'}, 'Parameter writes: ' + apiProblem() + '.'));
  $('tab-overview').replaceChildren(
    next ? h('div', {class: 'card next'}, next) : '',
    h('div', {class: 'grid'}, resultTile('x'), resultTile('y')),
    h('div', {class: 'grid'}, resultChart('x'), resultChart('y')),
    shapingCard(),
    h('div', {class: 'grid'}, settingsCard(), actions));
  updateUi();
}

// -- parameters: every parameter the API knows, grouped ---------------------
const paramView = {filter: '', all: false};
function renderParams() {
  const tab = $('tab-parameters');
  const tbl = table();
  const x = axes().x || {}, y = axes().y || {};
  const f = paramView.filter.toLowerCase();
  const names = (Object.keys(tbl).length ? Object.keys(tbl) : Object.keys(x.values || {})).filter(n => {
    const p = tbl[n] || {};
    return (!f || n.toLowerCase().includes(f) || label(n).toLowerCase().includes(f) ||
      String(p.id) === f || (p.key || '').toLowerCase().includes(f)) && (paramView.all || f || p.writable);
  });
  const row = n => {
    const p = tbl[n] || {};
    const val = (a, ax) => {
      const v = ram(a, n), st = (S.stock[a] || {})[n], b = (ax.boot || {})[n];
      return h('td', {class: 'num' + (v != null && st != null && !same(v, st) ? ' tuned' : '')}, fmt(v),
        v != null && b != null && !same(v, b) ? h('span', {class: 'unsaved', title: 'not saved: a Kalico ' +
          'restart puts ' + fmt(b) + ' back'}, '*') : '');
    };
    const both = (a, b) => a == null && b == null ? '–' : same(a, b) || b == null ? fmt(a) : fmt(a) + ' / ' + fmt(b);
    return h('tr', {},
      h('td', {}, h('span', {class: LABELS[n] ? '' : 'mono'}, label(n)),
        LABELS[n] ? h('code', {class: 'dim small'}, ' ' + n) : '',
        p.unit ? h('span', {class: 'dim small'}, ' · ' + p.unit) : '',
        p.level && p.level !== 'standard' ? h('span', {class: 'badge ' + p.level}, p.level) : ''),
      val('x', x), val('y', y),
      h('td', {class: 'num dim'}, both((S.stock.x || {})[n], (S.stock.y || {})[n])),
      h('td', {class: 'num dim'}, both((x.flash || {})[n], (y.flash || {})[n])),
      h('td', {class: 'num dim small'}, p.writable ? fmt(p.min) + ' – ' + fmt(p.max) : 'read-only'),
      h('td', {}, p.writable && button('Edit', () => editParam(n, p), 'idle write', 'small')));
  };
  const rows = [];
  for (const [g] of GROUPS) {
    const ns = names.filter(n => groupOf(n) === g);
    if (!ns.length) continue;
    rows.push(h('tr', {class: 'group'}, h('td', {colspan: 7}, g)), ns.map(row));
  }
  const search = h('input', {type: 'search', size: 34, placeholder: 'search: name, description or id',
    value: paramView.filter, oninput: e => { paramView.filter = e.target.value; renderParamsSoon(); }});
  tab.replaceChildren(
    h('div', {class: 'card'},
      h('div', {class: 'row'}, search,
        h('label', {}, h('input', {type: 'checkbox', checked: paramView.all,
          onchange: e => { paramView.all = e.target.checked; renderParams(); }}), 'also read-only'),
        h('span', {style: 'flex:1'}),
        button('Read parameters', () => gcode('MOTOR_PARAM_DUMP AXIS=XY'), 'idle api'),
        button('Restore stock…', () => restore('stock'), 'idle write'),
        button('Restore start-up…', () => restore('boot'), 'idle write')),
      h('p', {class: 'dim small'}, 'Stock: the values the motors ran before this tool changed ' +
        'anything (Creality\'s configuration). Factory: the motor\'s flash, used when the ' +
        'configuration sets nothing. ', h('span', {class: 'tuned'}, 'Blue'), ': different from stock. ',
        h('span', {class: 'unsaved'}, '*'), ': in RAM only; a Kalico restart puts the start-up value ' +
        'back. Every write goes through Kalico\'s parameter API, which checks the range again.'),
      names.length ? h('table', {class: 'compact params'}, h('tr', {}, ['parameter', 'X', 'Y', 'stock',
        'factory', 'range', ''].map((t, i) => h('th', {class: i && i < 6 ? 'num' : ''}, t))), rows)
        : h('p', {}, Object.keys(tbl).length ? 'Nothing matches.' : 'No values yet: press "Read parameters".')));
  const input = tab.querySelector('input[type=search]');
  if (S.focusSearch) { input.focus(); input.setSelectionRange(input.value.length, input.value.length); }
  updateUi();
}
let paramTimer = null;
function renderParamsSoon() {
  clearTimeout(paramTimer);
  paramTimer = setTimeout(() => { S.focusSearch = true; renderParams(); S.focusSearch = false; }, 200);
}
async function editParam(name, p) {
  const motor = h('select', {}, h('option', {value: 'x'}, 'X'), h('option', {value: 'y'}, 'Y'),
    h('option', {value: 'xy'}, 'X and Y'));
  const value = h('input', {type: 'number', step: 'any', value: ram('x', name) ?? ''});
  const save = h('input', {type: 'checkbox', disabled: !p.key});
  const warn = {experimental: 'Experimental: nobody has explored this lever on this printer.',
    expert: 'Expert: the current loop. A wrong value gives noise, heat or instability.'}[p.level];
  const body = [
    h('p', {}, name, p.unit ? ' (' + p.unit + ')' : '', ', allowed ', fmt(p.min), ' … ', fmt(p.max),
      '. Now X ', fmt(ram('x', name)), ', Y ', fmt(ram('y', name)), '.'),
    h('div', {class: 'field'}, 'motor', motor, 'new value', value),
    h('p', {}, h('label', {}, save, 'also save it in [motor_control] (a copy of the file is kept)')),
    h('p', {class: 'dim small'}, 'Written to the motor\'s RAM, never to its flash. The write ' +
      'switches the motor\'s power stage off for a moment, so X and Y must be homed again ' +
      'before moving. Without saving, a Kalico restart puts the start-up value back.'),
    warn && h('p', {class: 'worse'}, warn)];
  const ok = await confirmDialog('Change ' + name, body, 'Write',
    warn ? 'I understand the risk' : null);
  if (!ok) return;
  const v = Number(value.value);
  if (value.value === '' || !Number.isFinite(v) || v < p.min || v > p.max) {
    return alertError(name + ': ' + value.value + ' is outside ' + p.min + ' … ' + p.max);
  }
  gcode('MOTOR_TUNING_SET MOTOR=' + motor.value.toUpperCase() + ' PARAM=' + name +
    ' VALUE=' + v + (warn ? ' EXPERIMENTAL=1' : '') + (save.checked ? ' SAVE=1' : ''));
}

async function restore(from) {
  const motor = h('select', {}, h('option', {value: 'xy'}, 'X and Y'),
    h('option', {value: 'x'}, 'X'), h('option', {value: 'y'}, 'Y'));
  const text = from === 'stock'
    ? 'Writes the stock values of the tuned parameters (saved before the first change) ' +
      'back to the motors and into [motor_control], after a copy of that file.'
    : 'Puts every writable parameter back to its start-up value: the [motor_control] ' +
      'value, else the motor\'s flash value. The configuration file is not changed.';
  if (await confirmDialog('Restore ' + (from === 'stock' ? 'stock' : 'start-up') + ' values',
      [h('p', {}, text), h('div', {class: 'field'}, 'motors', motor),
        h('p', {class: 'dim small'}, 'X and Y must be homed again afterwards.')], 'Restore')) {
    gcode('MOTOR_TUNING_RESTORE MOTOR=' + motor.value.toUpperCase() + ' FROM=' + from);
  }
}

function num(name, value, attrs) {
  return h('input', Object.assign({type: 'number', step: 'any', name, value}, attrs || {}));
}
function form(fields) {
  return h('div', {class: 'field'}, fields.map(([label, input]) => [h('span', {}, label), input]));
}
function dirChecks(defaults) {
  return h('span', {class: 'row'}, ['x', 'y', 'mx', 'my'].map(d =>
    h('label', {}, h('input', {type: 'checkbox', value: d, checked: defaults.includes(d)}), d)));
}
const checked = el => [...el.querySelectorAll('input:checked')].map(i => i.value).join(',');
function motorSelect() {
  return h('select', {}, h('option', {value: 'X'}, 'X (diagonal +X−Y)'),
    h('option', {value: 'Y'}, 'Y (diagonal +X+Y)'));
}
function paramSelect(withAll) {
  return h('select', {}, withAll && h('option', {value: ''}, 'all five, in order'),
    TUNED.map(([short, , label]) => h('option', {value: short}, short + ' – ' + label)));
}

// tests: sweep, homing, limits, compare; older methods folded away
function buildTests() {
  const sMotor = h('select', {}, h('option', {value: 'XY'}, 'X and Y'),
    h('option', {value: 'X'}, 'X'), h('option', {value: 'Y'}, 'Y'));
  const sSpeeds = h('input', {value: '8,10,12,15,20,25,30,40,60,80,100,150,200', size: 36});
  const sweep = h('div', {class: 'card'}, h('h2', {}, 'Speed sweep'),
    h('p', {class: 'dim small'}, 'The vibration at the motor\'s electrical orders against speed, ' +
      'with the values in use, plus noise and hum at standstill. About three minutes per motor. ' +
      'Writes nothing. To compare two sets of values use Verify, which takes its sweeps in turns.'),
    form([['motors', sMotor], ['speeds (mm/s)', sSpeeds]]),
    button('Sweep…', async () => {
      if (await confirmDialog('Speed sweep', MOVES, 'Start', BED)) {
        gcode('MOTOR_TUNING_SWEEP MOTOR=' + sMotor.value + ' SPEEDS=' +
          sSpeeds.value.replace(/\s/g, ''));
      }
    }, 'move', 'primary'));

  const hCount = num('count', 20, {min: 1, max: 100});
  const homing = h('div', {class: 'card'}, h('h2', {}, 'Homing check'),
    h('p', {class: 'dim small'}, 'The K2 homes X and Y by detecting a motor stall, and a speed ' +
      'loop gain that is too high makes that fail. Homes repeatedly with the values in use, ' +
      'after fast moves and after rest, and stops at the first failure. Run it before keeping ' +
      'new gains, and once on a cold printer.'),
    form([['homings', hCount]]),
    button('Check homing…', async () => {
      if (await confirmDialog('Homing check', h('p', {}, 'Homes X and Y ' + hCount.value +
          ' times and moves fast across the bed in between. Z does not move.'), 'Start', BED)) {
        gcode('MOTOR_TUNING_HOMING COUNT=' + hCount.value);
      }
    }, 'move', 'primary'));

  const test = h('select', {}, h('option', {value: 'velocity'}, 'velocity (from 300, steps of 50 mm/s)'),
    h('option', {value: 'accel'}, 'acceleration at 600 mm/s (from 5000, steps of 2500)'),
    h('option', {value: 'scv'}, 'square corner velocity (from 5, steps of 2.5)'));
  const start = num('start', '');
  const end = num('end', '');
  const rounds = num('rounds', 3, {min: 1, max: 5});
  const dirs = dirChecks(['x', 'y', 'mx', 'my']);
  const limits = h('div', {class: 'card'}, h('h2', {}, 'Limit search'),
    h('p', {class: 'dim small'}, 'Steps a limit up until a check fails: a motor fault or warning, ' +
      'measured acceleration below 90 % of the commanded one, vibration three times the first ' +
      'step, lost samples, a controller above 90 °C. Recommends 85 % of the last pass. Caps: ' +
      '1000 mm/s path, 1200 mm/s at a motor, 40000 mm/s², 25 mm/s corner. Start with a small ' +
      'range: the motors\' tracking error is not readable, so a step can still end in a motor ' +
      'fault, which shuts Klipper down.'),
    form([['test', test], ['start (empty: default)', start], ['end (empty: cap)', end],
      ['rounds per step', rounds], ['directions', dirs]]),
    button('Search…', async () => {
      if (await confirmDialog('Limit search: ' + test.value, MOVES, 'Start', BED)) {
        gcode('MOTOR_TUNING_LIMITS TEST=' + test.value + (start.value ? ' START=' + start.value : '') +
          (end.value ? ' END=' + end.value : '') + ' ROUNDS=' + rounds.value +
          (test.value === 'scv' ? '' : ' DIRECTION=' + checked(dirs)));
      }
    }, 'move'));

  const cMotor = motorSelect();
  const cParam = paramSelect(false);
  const cValue = num('value', '');
  const cPairs = num('pairs', 5, {min: 3, max: 10});
  const cNow = h('span', {class: 'dim small'});
  const showNow = () => {
    const short = cParam.value;
    const key = TUNED.find(t => t[0] === short)[1];
    const now = ram(cMotor.value.toLowerCase(), nameOf(key));
    cNow.textContent = now == null ? '' : 'now ' + fmt(now);
  };
  cParam.onchange = cMotor.onchange = showCurrent = showNow;
  const compare = h('div', {class: 'card'}, h('h2', {}, 'Compare one value'),
    h('p', {class: 'dim small'}, 'Current value (A) against a new one (B) in pairs, in random ' +
      'order, by the ringing after acceleration. B is kept, in RAM and in [motor_control], only ' +
      'if its target metric is better and nothing is worse.'),
    form([['motor', cMotor], ['parameter', cParam], ['new value', h('span', {}, cValue, ' ', cNow)],
      ['pairs', cPairs]]),
    button('Compare…', async () => {
      const exp = cParam.value === 'leso_z3k';
      if (await confirmDialog('Compare ' + cParam.value, [MOVES, h('p', {}, 'Every switch ' +
          'between A and B writes the motor\'s RAM and homes X and Y (G28 X Y).')], 'Start', BED)) {
        gcode('MOTOR_TUNING_COMPARE MOTOR=' + cMotor.value + ' PARAM=' + cParam.value +
          ' VALUE=' + cValue.value + ' PAIRS=' + cPairs.value + (exp ? ' EXPERIMENTAL=1' : ''));
      }
    }, 'move write'));

  const mDirs = dirChecks(['x', 'y', 'mx', 'my']);
  const mSpeeds = h('input', {value: '50,150,300'});
  const mAccel = num('accel', 10000);
  const mRep = num('repeats', 3, {min: 2, max: 10});
  const measure = h('div', {class: 'card'}, h('h2', {}, 'Measure'),
    h('p', {class: 'dim small'}, 'Strokes at three speeds on each direction, repeated: ringing, ' +
      'cruise vibration, noise and rest, with their spread. Writes nothing.'),
    form([['directions', mDirs], ['speeds (mm/s)', mSpeeds], ['acceleration', mAccel],
      ['repeats', mRep]]),
    button('Measure…', async () => {
      if (await confirmDialog('Measure', MOVES, 'Start', BED)) {
        gcode('MOTOR_TUNING_MEASURE DIRECTION=' + checked(mDirs) + ' SPEEDS=' +
          mSpeeds.value.replace(/\s/g, '') + ' ACCEL=' + mAccel.value + ' REPEATS=' + mRep.value);
      }
    }, 'move'));

  const kMotor = motorSelect();
  const kParam = paramSelect(true);
  const kPairs = num('pairs', 5, {min: 3, max: 10});
  const kExp = h('input', {type: 'checkbox'});
  const calibrate = h('div', {class: 'card'}, h('h2', {}, 'Automatic calibration (first version)'),
    h('p', {class: 'dim small'}, 'The comparison above, one step of 10 % at a time, on the six ' +
      'parameters of the first version only and judged by ringing only. It cannot reach the ' +
      'values found by hand (docs/FINDINGS.md); a new version is being written.'),
    form([['motor', kMotor], ['parameter', kParam], ['pairs', kPairs],
      ['z3k too', h('label', {}, kExp, 'EXPERIMENTAL=1')]]),
    button('Calibrate…', async () => {
      if (await confirmDialog('Calibrate motor ' + kMotor.value, [MOVES, h('p', {}, 'Writes the ' +
          'motor\'s RAM many times, homing X and Y after each write. A stop or a failure writes ' +
          'the starting values back.')], 'Start', BED)) {
        gcode('MOTOR_TUNING_CALIBRATE MOTOR=' + kMotor.value + (kParam.value ? ' PARAM=' +
          kParam.value : '') + ' PAIRS=' + kPairs.value + (kExp.checked || kParam.value === 'leso_z3k'
          ? ' EXPERIMENTAL=1' : ''));
      }
    }, 'move write'));
  const res = h('div', {class: 'card'}, h('h2', {}, 'Resonance and input shaping'),
    h('p', {class: 'dim small'}, 'Klipper\'s resonance test on X and Y with the stock values and the ' +
      'values in use, in turns: the two spectra, the vibration the configured input shaper leaves, ' +
      'the acceleration a shaper allows and the shaper frequency to set. Needs every axis homed.'),
    button('Resonance test…', resonanceDialog, 'move write zhomed', 'primary'));
  $('tab-tests').replaceChildren(h('div', {class: 'grid'}, sweep, homing, res, limits, compare),
    h('details', {class: 'card'}, h('summary', {}, 'Older methods: measurement by strokes, ' +
      'automatic calibration (first version)'), h('div', {class: 'grid'}, measure, calibrate)));
  showNow();
}
// Creality's own motor calibration (Kalico's MOTOR_CALIBRATE)
function findParam(id, fallback) {
  for (const [n, p] of Object.entries(table())) if (p.id === id) return n;
  return fallback;
}
// At the end of the calibration the controller saves all its parameters from
// RAM to its flash (firmware analysis; not seen from the host). Values that
// differ from flash would become the motor's permanent values.
function ramNotFlash(axis) {
  const a = axes()[axis] || {}, tbl = table();
  if (!a.values || !a.flash) return null;   // not read
  return Object.keys(tbl).filter(n => tbl[n].writable && a.values[n] != null && a.flash[n] != null &&
    Math.abs(a.values[n] - a.flash[n]) > 1e-6 * Math.max(1, Math.abs(a.flash[n])));
}
// -> {known, changed, note} for the motors of 'X', 'Y' or 'XY'
function flashGuard(motors) {
  const per = motors.toLowerCase().split('').map(a => [a, ramNotFlash(a)]);
  const known = per.every(([, d]) => d);
  const changed = known && per.some(([, d]) => d.length);
  const note = !known
    ? h('p', {class: 'worse'}, 'The motors\' RAM and flash values have not been read. Press ' +
        '"Read parameters" first: this page will not start the calibration without them.')
    : !changed ? h('p', {}, 'RAM and flash agree on every writable parameter, so storing the ' +
        'result changes nothing else.')
    : h('div', {class: 'worse'}, h('p', {}, 'When the controller stores the result it saves ' +
        'all its parameters from RAM. These differ from the motor\'s flash now and would ' +
        'become its permanent values, replacing the factory ones, which are then gone from ' +
        'the motor:'),
        per.map(([a, d]) => d.length ? h('p', {class: 'small'}, 'motor ' + a + ': ' +
          d.map(n => n + ' ' + fmt(ram(a, n)) + ' (flash ' + fmt((axes()[a].flash || {})[n]) + ')')
            .join(', ')) : ''),
        h('p', {}, 'To keep the factory values, set each of them to its flash value by hand ' +
          '(Parameters tab), calibrate, then write your values again.'));
  return {known, changed, note};
}
function setCalibrateStep(v) {
  // Kalico runs the calibration on the second identical call: remember the
  // first one across a reload of this page
  S.calibrateStep = v;
  if (v) sessionStorage.setItem('k2mt-calibrate', v); else sessionStorage.removeItem('k2mt-calibrate');
  renderCalibration();
}
function renderCalibration() {
  const off = findParam(9, 'param_elec_offset');
  const err = findParam(25, 'param_elec_offset_err_deg');
  const std = findParam(8, 'param_elec_angle_calibration_standar_deg');
  const rd = (S.status.motor_control || {}).readiness || {};
  const axis = h('select', {}, h('option', {value: 'XY'}, 'X and Y'),
    h('option', {value: 'X'}, 'X'), h('option', {value: 'Y'}, 'Y'));
  const step = S.calibrateStep;
  const blocked = ['x', 'y'].filter(a => (rd[a] || {}).homing_blocked);
  $('tab-calibration').replaceChildren(h('div', {class: 'card'},
    h('h2', {}, 'Motor calibration (Creality)'),
    h('p', {}, 'MOTOR_CALIBRATE is the calibration of the stock firmware. It finds the ' +
      'electrical offset of each closed-loop motor: the angle between its encoder and its ' +
      'rotor, which the controller needs to drive the motor. It is not an endstop calibration, ' +
      'but homing depends on it: the K2 homes X and Y by detecting a motor stall, and Kalico ' +
      'refuses to home with a calibration its start-up check flags as suspicious. The ' +
      'controller stores the result itself, in its flash, together with every other ' +
      'parameter it has in RAM at that moment.'),
    h('p', {class: 'dim small'}, 'Run it when the start-up check flags a calibration or ' +
      'after mechanical work on X/Y. The residual should stay well below the standard.'),
    h('table', {}, h('tr', {}, h('th', {}, 'motor'), h('th', {class: 'num'}, 'electrical offset'),
      h('th', {class: 'num'}, 'residual (°)'), h('th', {class: 'num'}, 'standard (°)'),
      h('th', {}, 'start-up check'), h('th', {}, 'homing')),
    ['x', 'y'].map(a => {
      const r = rd[a] || {};
      const cal = (r.calibration || {}).state;
      return h('tr', {}, h('td', {}, a), h('td', {class: 'num'}, fmt(ram(a, off))),
        h('td', {class: 'num'}, fmt(ram(a, err))), h('td', {class: 'num'}, fmt(ram(a, std))),
        h('td', {class: r.calibration_verified ? 'better' : 'worse'}, cal || '–',
          (r.reasons || []).length ? h('div', {class: 'dim small'}, r.reasons.join('; ')) : ''),
        h('td', {class: r.homing_blocked ? 'worse' : ''}, r.homing_blocked ? 'blocked'
          : r.calibration_accepted ? 'allowed by hand' : 'allowed'));
    })),
    h('div', {class: 'row'},
      button('Read parameters', () => gcode('MOTOR_PARAM_DUMP AXIS=XY'), 'idle api'),
      button('MOTOR_STATUS', () => { showTab('console'); gcode('MOTOR_STATUS REFRESH=1'); }, 'idle'),
      button('Clear motor errors', () => gcode('MOTOR_CLEAR_ERROR'), 'idle'),
      button('Fault history', () => { showTab('console'); gcode('MOTOR_EVENTS COUNT=10'); }),
      blocked.length > 0 && button('Allow homing anyway…', async () => {
        if (await confirmDialog('MOTOR_ACCEPT_CALIBRATION', h('p', {}, 'Lets motor ' +
            blocked.join(' and ') + ' home with the flagged calibration until Klipper ' +
            'restarts. Calibrating is the real fix.'), 'Allow')) {
          gcode('MOTOR_ACCEPT_CALIBRATION AXIS=' + blocked.join('').toUpperCase());
        }
      }, 'idle'))),
    h('div', {class: 'card'}, h('h2', {}, 'Run MOTOR_CALIBRATE'),
      h('ol', {},
        h('li', {}, 'Lower the bed to the bottom.'),
        h('li', {}, 'Step 1: Kalico switches all motors off and asks for the position.'),
        h('li', {}, 'Push the printhead to the middle by hand.'),
        h('li', {}, 'Step 2: the calibration. The motors turn by themselves for a few seconds.'),
        h('li', {}, 'Home all axes before printing.')),
      h('div', {class: 'row'}, step ? 'motors ' + step : ['motors', axis],
        !step && button('Step 1: motors off…', async () => {
          const g = flashGuard(axis.value);
          if (!g.known) { await confirmDialog('MOTOR_CALIBRATE', g.note, 'Close'); return; }
          if (await confirmDialog('MOTOR_CALIBRATE, step 1', [g.note, h('p', {}, 'Switches all motors ' +
              'off. The axes lose their homing.'), h('p', {class: 'worse'}, 'If step 1 was ' +
              'already sent for the same motors since Klipper started (from another page or ' +
              'the console), Kalico runs the calibration at once.')], 'Motors off',
              g.changed ? 'The bed is at the bottom, and I accept that the values listed ' +
                'above become permanent in the motor' : 'The bed is at the bottom')) {
            gcode('MOTOR_CALIBRATE AXIS=' + axis.value);
            setCalibrateStep(axis.value);
          }
        }, 'idle'),
        step && button('Step 2: calibrate…', async () => {
          const g = flashGuard(step);
          if (!g.known) { await confirmDialog('MOTOR_CALIBRATE', g.note, 'Close'); return; }
          if (await confirmDialog('MOTOR_CALIBRATE, step 2', [g.note, h('p', {}, 'The motors turn by ' +
              'themselves to find their electrical offset.')], 'Calibrate',
              g.changed ? 'The printhead is in the middle, nothing blocks it, and I accept ' +
                'that the values listed above become permanent in the motor'
                : 'The printhead is in the middle and nothing blocks it')) {
            gcode('MOTOR_CALIBRATE AXIS=' + step);
            setCalibrateStep(null);
          }
        }, 'idle', 'primary'),
        step && h('span', {class: 'dim small'}, 'Kalico keeps step 1 armed until it restarts.')),
      h('p', {class: 'dim small'}, 'The extruder motor (AXIS=E, in stages, one of which ' +
        'rewrites the encoder chip and needs a power cycle) stays a console command.')));
  updateUi();
}

// -- charts -------------------------------------------------------------------
const C_STOCK = '#ff7a2f', C_NOW = '#2f8cff', C_ALL = '#18b38a', C_NOISE = '#a46cf0';
function niceTicks(lo, hi, n = 4) {
  const raw = (hi - lo) / n || 1;
  const p = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 2.5, 5, 10].map(m => m * p).find(v => v >= raw);
  const out = [];
  for (let v = Math.ceil(lo / step - 1e-9) * step; v <= hi + 1e-9 * step; v += step) out.push(+v.toPrecision(6));
  return out;
}
function niceMax(v) {
  if (!(v > 0)) return 1;
  const t = niceTicks(0, v);
  const last = t[t.length - 1];
  return last >= v ? last : last + (t[1] - t[0]);
}
function legend(items) {
  return h('div', {class: 'legend'}, items.filter(([name]) => name).map(([name, color, dash]) =>
    h('span', {}, h('i', {style: 'border-color:' + color + (dash ? ';border-top-style:dashed' : '')}), name)));
}
// lines against speed on a log axis. o: {series: [{name, color, dash, points}],
// fill: [i, j] shades between two series, mark: {x, y, text}, log: log y axis,
// linearX: a linear x axis and no dots, for spectra, yLabel, xLabel}
function plot(o) {
  const W = 480, H = 250, L = 50, R = 14, T = 14, B = 42;
  const ok = p => p.y != null && p.x > 0 && (!o.log || p.y > 0);
  for (const q of o.series) q.points = q.points.filter(ok);
  const pts = o.series.flatMap(q => q.points);
  if (!pts.length) return h('p', {class: 'dim'}, 'no data');
  const xs = [...new Set(pts.map(p => p.x))].sort((a, b) => a - b);
  const fx = o.linearX ? v => v : Math.log;
  const x0 = fx(xs[0]), x1 = fx(xs[xs.length - 1]);
  const top = Math.max(...pts.map(p => p.y));
  const yMax = o.log ? [1, 2, 5, 10].map(m => m * 10 ** Math.floor(Math.log10(top))).find(v => v >= top * 0.999)
    : niceMax(Math.max(...pts.map(p => p.y)));
  const yMin = o.log ? Math.min(yMax / 10, 10 ** Math.floor(Math.log10(Math.min(...pts.map(p => p.y))))) : 0;
  const decades = Math.round(Math.log10(yMax / yMin || 10));
  const yTicks = o.log ? [...Array(decades + 1).keys()].flatMap(i => (decades > 3 ? [1] : [1, 2, 5])
    .map(m => +(m * yMin * 10 ** i).toPrecision(3))).filter(v => v <= yMax) : niceTicks(0, yMax);
  const X = v => L + (x1 === x0 ? 0.5 : (fx(v) - x0) / (x1 - x0)) * (W - L - R);
  const Y = o.log ? v => T + (1 - Math.log(v / yMin) / Math.log(yMax / yMin)) * (H - T - B)
    : v => T + (1 - v / yMax) * (H - T - B);
  const line = q => q.points.map(p => X(p.x).toFixed(1) + ',' + Y(p.y).toFixed(1));
  let area = null;
  if (o.fill) {
    const [a, b] = o.fill.map(i => o.series[i].points);
    const both = a.filter(p => p.y != null && b.some(q => q.x === p.x && q.y != null));
    const top = both.map(p => X(p.x).toFixed(1) + ',' + Y(p.y).toFixed(1));
    const bottom = both.slice().reverse().map(p => X(p.x).toFixed(1) + ',' +
      Y(b.find(q => q.x === p.x).y).toFixed(1));
    if (both.length > 1) area = s('polygon', {points: top.concat(bottom).join(' '), class: 'area'});
  }
  return h('div', {class: 'plot'}, legend(o.series.map(q => [q.name, q.color, q.dash])),
    s('svg', {viewBox: `0 0 ${W} ${H}`, width: '100%'},
      yTicks.map(v => s('g', {}, s('line', {x1: L, x2: W - R, y1: Y(v), y2: Y(v), class: 'grid'}),
        s('text', {x: L - 6, y: Y(v) + 4, 'text-anchor': 'end'}, fmt(v, 3)))),
      (o.linearX ? niceTicks(xs[0], xs[xs.length - 1], 8) : xs).map(v =>
        s('text', {x: X(v), y: H - B + 15, 'text-anchor': 'middle'}, fmt(v))),
      s('line', {x1: L, x2: W - R, y1: H - B, y2: H - B, class: 'axis'}),
      s('text', {x: (L + W - R) / 2, y: H - 6, 'text-anchor': 'middle'}, o.xLabel),
      s('text', {x: 12, y: (T + H - B) / 2, 'text-anchor': 'middle',
        transform: `rotate(-90 12 ${(T + H - B) / 2})`}, o.yLabel),
      area,
      o.series.map(q => s('g', {}, s('polyline', Object.assign({fill: 'none', stroke: q.color,
        'stroke-width': 2, points: line(q).join(' ')}, q.dash ? {'stroke-dasharray': '5 4'} : {})),
      q.dash || o.linearX ? null : q.points.map(p =>
        s('circle', {cx: X(p.x), cy: Y(p.y), r: 3, fill: q.color})))),
      o.mark ? s('text', {x: X(o.mark.x) + 6, y: Y(o.mark.y) - 8, class: 'mark',
        'text-anchor': X(o.mark.x) > W - 120 ? 'end' : 'start'}, o.mark.text) : null));
}
// the change per speed with its 95 % interval, as bars: lower is better
function changeBars(rows, keys) {
  const W = 480, H = 250, L = 54, R = 16, T = 14, B = 42, lo = -100, hi = 50;
  const Y = v => T + (hi - Math.max(lo, Math.min(hi, v))) / (hi - lo) * (H - T - B);
  const slot = (W - L - R) / rows.length, bw = Math.min(16, slot / (keys.length + 1));
  return h('div', {class: 'plot'}, legend(keys.map(k => [k.name, k.color])),
    s('svg', {viewBox: `0 0 ${W} ${H}`, width: '100%'},
      [-100, -50, 0, 50].map(v => s('g', {}, s('line', {x1: L, x2: W - R, y1: Y(v), y2: Y(v),
        class: v ? 'grid' : 'axis'}), s('text', {x: L - 6, y: Y(v) + 4, 'text-anchor': 'end'},
        (v > 0 ? '+' : v < 0 ? '−' : '') + Math.abs(v)))),
      rows.map((r, i) => {
        const cx = L + slot * (i + 0.5);
        return s('g', {}, s('text', {x: cx, y: H - B + 15, 'text-anchor': 'middle'}, fmt(r.speed)),
          keys.map((k, j) => {
            const c = r[k.key] || {};
            if (c.change == null) return null;
            const x = cx + (j - (keys.length - 1) / 2) * (bw + 2);
            const y0 = Y(0), y1 = Y(100 * c.change);
            return s('g', {}, s('rect', {x: x - bw / 2, y: Math.min(y0, y1), width: bw,
              height: Math.max(1, Math.abs(y1 - y0)), fill: k.color, opacity: c.verdict === 'better' ||
                c.verdict === 'worse' ? 1 : 0.45}),
            c.lo != null ? s('line', {x1: x, x2: x, y1: Y(100 * c.lo), y2: Y(100 * c.hi), class: 'whisker'}) : null);
          }));
      }),
      s('text', {x: (L + W - R) / 2, y: H - 6, 'text-anchor': 'middle'}, 'speed on the motor\'s diagonal [mm/s]'),
      s('text', {x: 12, y: (T + H - B) / 2, 'text-anchor': 'middle',
        transform: `rotate(-90 12 ${(T + H - B) / 2})`}, 'change [%]')));
}
function harmonicsPlot(m) {
  const rows = m.summary.speeds.filter(r => r.motor_um.a != null);
  const ps = m.summary.overall.per_speed;
  const weak = ps && rows.find(r => r.speed === ps.weakest_speed);
  return plot({
    series: [{name: 'stock', color: C_STOCK, points: rows.map(r => ({x: r.speed, y: r.motor_um.a}))},
      {name: 'in use', color: C_NOW, points: rows.map(r => ({x: r.speed, y: r.motor_um.b}))}],
    fill: [0, 1], log: true, yLabel: 'vibration [µm, log]', xLabel: 'speed on the motor\'s diagonal [mm/s]',
    mark: weak && rows.length > 2 ? {x: weak.speed, y: Math.max(weak.motor_um.a, weak.motor_um.b),
      text: 'weakest ' + pc(ps.weakest)} : null});
}

// -- reports ------------------------------------------------------------------
const KINDS = {auto: 'Automatic tuning', verify: 'Verification', resonance: 'Resonance test', sweep: 'Speed sweep', homing: 'Homing check',
  limits: 'Limit search', measure: 'Measurement', compare: 'Comparison', calibrate: 'Calibration'};
const reportView_ = {kind: ''};
function renderReports() {
  const all = S.reports.filter(f => f.filename.endsWith('.json')).map(f => {
    const [kind, ...rest] = f.filename.replace(/\.json$/, '').split('-');
    return {f, kind, stamp: rest.join('-')};
  });
  const kinds = [...new Set(all.map(r => r.kind))];
  const pick = h('select', {onchange: e => { reportView_.kind = e.target.value; renderReports(); }},
    h('option', {value: ''}, 'all reports'), kinds.map(k => h('option', {value: k,
      selected: reportView_.kind === k}, KINDS[k] || k)));
  const list = all.filter(r => !reportView_.kind || r.kind === reportView_.kind).map(r =>
    h('button', {class: r.f.filename === S.reportName ? 'on' : '', onclick: () => openReport(r.f.filename)},
      h('span', {class: 'kind ' + r.kind}, KINDS[r.kind] || r.kind), h('span', {class: 'dim small'}, when(r.stamp))));
  $('tab-reports').replaceChildren(h('div', {class: 'cols'},
    h('div', {class: 'card list'}, h('div', {class: 'row'}, pick),
      list.length ? list : h('p', {class: 'dim'}, 'No reports yet.')),
    h('div', {id: 'report'}, S.report ? reportView(S.report, S.reportName)
      : h('p', {class: 'dim'}, 'Choose a report.'))));
}

async function openReport(name) {
  try {
    const r = await fetch(fileUrl(DATA + '/reports/' + name), {cache: 'no-store'});
    if (!r.ok) throw new Error(r.status + ' ' + r.statusText);
    S.report = await r.json();
    S.reportName = name;
  } catch (e) {
    alertError(name + ': ' + e.message);
  }
  renderReports();
}

function reportView(r, name) {
  const base = DATA + '/reports/' + name.replace(/\.json$/, '');
  const head = h('div', {class: 'card'},
    h('h2', {}, KINDS[r.kind] || r.kind, ' · ', when(r.created)),
    h('div', {class: 'row noprint small'},
      h('a', {href: fileUrl(base + '.json'), download: name}, 'JSON'),
      h('a', {href: fileUrl(base + '.txt'), download: name.replace(/json$/, 'txt')}, 'text'),
      button('Print / save as PDF', () => window.print(), null, 'small')));
  const body = {measure: measureView, sweep: sweepView, homing: homingView, limits: limitsView,
    compare: compareView, verify: r.motors ? verifyView : compareView, calibrate: calibrateView,
    auto: autoView, resonance: q => resonanceView(q.resonance)}[r.kind];
  return [head, body ? body(r) : h('pre', {}, JSON.stringify(r, null, 1))];
}

function autoView(r) {
  const st = r.settings;
  const vals = o => Object.keys(o).map(n => label(n) + ' ' + fmt(o[n])).join(', ');
  const cell = c => h('td', {class: 'num ' + tone(c),
    title: c.lo != null ? '95 % ' + pc(c.lo) + ' … ' + pc(c.hi) + ' · ' + c.verdict : c.verdict}, pc(c.change));
  return [h('div', {class: 'card'},
    !r.complete && h('p', {class: 'worse'}, 'Did not finish: ', r.error || 'still running', '. ',
      Object.keys(r.saved || {}).length ? 'The values saved stay in use.'
        : 'The values from before the run were written back.'),
    h('h3', {}, 'Tuning'),
    h('p', {class: 'dim small'}, 'Each step against the best values so far: ', st.pairs,
      ' pairs of speed sweeps at ', st.speeds.join(', '), ' mm/s', st.from_stock ? ', starting from the stock values' : '',
      '. Change over every pair and speed; green = better, red = worse, grey = no clear change ' +
      '(hover for the 95 % interval).'),
    r.steps.length ? h('table', {class: 'compact'},
      h('tr', {}, ['motor', 'step', 'motor vibration', 'all 20–200 Hz', 'noise', ''].map((t, i) =>
        h('th', {class: i > 1 && i < 5 ? 'num' : ''}, t))),
      r.steps.map(s => h('tr', {}, h('td', {}, s.motor.toUpperCase()),
        h('td', {}, s.group, ': ', Object.keys(s.to).map(n => n + ' ' + fmt(s.from[n]) + ' → ' + fmt(s.to[n])).join(', ')),
        cell(s.summary.pooled.motor_um), cell(s.summary.pooled.vib_um), cell(s.summary.pooled.noise),
        h('td', {class: s.kept ? 'better' : 'dim'}, s.kept ? 'kept' : 'not kept'))))
      : h('p', {}, 'No step to try: the values in use were already at the values this run tries.'),
    h('h3', {}, 'Homing check'),
    r.homing.length ? r.homing.map(c => h('p', {class: c.error ? 'worse' : 'better'}, c.ok, ' of ', c.count,
      ' homings passed', c.error ? ': ' + c.error : '',
      h('span', {class: 'dim small'}, ' · ', Object.entries(c.values).map(([m, v]) =>
        'motor ' + m + ' speed loop gain ' + fmt(v.spd_kp)).join(', '))))
      : h('p', {class: 'dim'}, 'not reached'),
    h('h3', {}, 'Saved'),
    Object.keys(r.saved || {}).length ? Object.entries(r.saved).map(([m, s]) => h('p', {class: 'small'},
      'motor ' + m.toUpperCase() + ': ', vals(s.values), h('span', {class: 'dim'}, ' · previous file ', s.config_backup)))
      : h('p', {class: 'dim small'}, r.complete ? 'nothing changed' : 'nothing')),
  r.motors ? verifyView(verifyPart(r)) : '', r.resonance ? resonanceView(r.resonance) : ''];
}

// -- resonance and input shaping ------------------------------------------------
const ratio = (a, b) => a && b ? b / a - 1 : null;
// a change without an interval: clear only beyond the 4 % two tests differ by
const rtone = (c, good) => c == null || Math.abs(c) < 0.04 ? 'flat' : c * good > 0 ? 'better' : 'worse';
const pct1 = v => v == null ? '–' : (100 * v).toFixed(1) + ' %';
const shaperName = q => q.type + ' ' + fmt(q.freq) + ' Hz';
function shaperAdvice(axis, e) {
  const c = e.b.configured, p = e.proposal;
  if (!c) return 'none of the known shaper types is set: run SHAPER_CALIBRATE';
  if (!p) return 'keep ' + shaperName(c) + ' (leaves ' + pct1(c.left) + ')';
  return 'set shaper_freq_' + axis + ': ' + fmt(p.freq) + ' (' + p.type + ' leaves ' + pct1(p.left) +
    ' instead of ' + pct1(c.left) + ')';
}
function resonanceView(r) {
  if (r.skipped) {
    return h('div', {class: 'card'}, h('h2', {}, 'Resonance and input shaping'),
      h('p', {class: 'dim'}, 'Not measured: ', r.skipped, '. Home all axes with the bed clear and run ' +
        'the resonance test from the Overview.'));
  }
  const tile = (title, big, cls, small) => h('div', {class: 'tile'}, h('div', {class: 'dim small'}, title),
    h('div', {class: 'big ' + cls}, big), h('div', {class: 'dim small'}, small));
  const vals = m => Object.keys(r.stock[m]).map(n => h('span', {class: 'chg'}, label(n), ' ',
    h('b', {}, fmt(r.stock[m][n]), ' → ', fmt(r.now[m][n]))));
  return [h('div', {class: 'card small'}, h('h2', {}, 'Resonance and input shaping'),
    h('p', {}, 'Klipper\'s resonance test on X and Y, ', r.same ? r.pairs + ' tests per axis: the motors ' +
      'run their stock values, so there is nothing to compare.' : r.pairs + ' tests per axis with the ' +
      'stock values and ' + r.pairs + ' with the values in use, in turns (' + r.order.split('').map(c =>
      c === 'a' ? 'stock' : 'in use').join(', ') + '), both motors together: on a CoreXY each axis ' +
      'moves both.'),
    r.same ? '' : ['x', 'y'].map(m => h('p', {}, 'motor ' + m.toUpperCase() + ': ',
      vals(m).length ? vals(m) : h('span', {class: 'dim'}, 'stock values'))),
    h('p', {class: 'dim'}, 'Vibration left: the share of the resonances that a shaper does not remove, ' +
      'as SHAPER_CALIBRATE works it out. Max acceleration: the highest that Klipper suggests for a ' +
      'shaper leaving that share, whatever its type; it compares the two sets of motor values and is ' +
      'not a limit of the printer. Changes under 4 % are within what two tests differ by.')),
  Object.entries(r.axes).map(([axis, e]) => {
    const a = e.a, b = e.b, c = b.configured;
    const acc = (m, i) => m && m.accel[i].max_accel;
    const top = Math.max(...(a || b).spectrum.psd) / 100;
    const line = (m, name, color) => m && {name, color, points: m.spectrum.freq.map((f, i) =>
      ({x: f, y: m.spectrum.psd[i] / top}))};
    const row = (name, get, f, good) => h('tr', {}, h('td', {}, name),
      h('td', {class: 'num'}, a ? f(get(a)) : '–'), h('td', {class: 'num'}, f(get(b))),
      h('td', {class: 'num ' + (good ? rtone(ratio(a && get(a), get(b)), good) : '')},
        good && a ? pc(ratio(get(a), get(b))) : ''));
    const int = v => v == null ? '–' : fmt(Math.round(v));
    const p = e.proposal;
    return h('div', {class: 'card'}, h('h2', {}, axis.toUpperCase() + ' axis'),
      h('div', {class: 'tiles'},
        tile('Resonance peak', fmt(b.peak_hz, 3) + ' Hz', 'flat', a ? 'stock ' + fmt(a.peak_hz, 3) +
          ' Hz · height ' + pc(ratio(a.peak, b.peak)) : 'stock values'),
        a && tile('Vibration, whole band', pc(ratio(a.band, b.band)), rtone(ratio(a.band, b.band), -1),
          'area under the spectrum, in use against stock'),
        a && tile('Max acceleration, 1 % left', pc(ratio(acc(a, 0), acc(b, 0))),
          rtone(ratio(acc(a, 0), acc(b, 0)), 1), int(acc(a, 0)) + ' → ' + int(acc(b, 0)) + ' mm/s²'),
        !a && tile('Max acceleration, 1 % left', int(acc(b, 0)), 'flat', 'mm/s²'),
        c && tile('Left by ' + shaperName(c), pct1(c.left), c.left > 0.01 ? 'worse' : 'better',
          a ? 'with the stock values ' + pct1(a.configured.left) : 'the configured shaper')),
      h('p', {class: p ? 'worse' : 'better'}, h('b', {}, 'Input shaper: '), shaperAdvice(axis, e),
        p ? [h('span', {class: 'dim small'}, ' · until the next restart: '),
          button('Try ' + fmt(p.freq) + ' Hz now', () => gcode('SET_INPUT_SHAPER SHAPER_FREQ_' +
            axis.toUpperCase() + '=' + p.freq), 'idle', 'small')] : ''),
      p ? h('p', {class: 'dim small'}, 'To keep it, set shaper_freq_' + axis + ': ' + fmt(p.freq) +
        ' in [input_shaper] of the printer\'s configuration and restart Klipper. The type stays ' +
        c.type + '.') : '',
      h('h3', {}, 'Spectrum'),
      plot({series: [line(a, 'stock', C_STOCK), line(b, 'in use', C_NOW)].filter(Boolean),
        linearX: true, yLabel: 'vibration [% of the ' + (a ? 'stock' : 'highest') + ' peak]', xLabel: 'frequency [Hz]'}),
      h('details', {}, h('summary', {}, 'Table'),
        h('table', {class: 'compact'}, h('tr', {}, ['', 'stock', 'in use', 'change'].map((t, i) =>
          h('th', {class: i ? 'num' : ''}, t))),
        row('resonance peak [Hz]', m => m.peak_hz, v => fmt(v, 3)),
        row('peak height', m => m.peak, int, -1),
        row('vibration, whole band', m => m.band, int, -1),
        c && row('left by ' + shaperName(c), m => m.configured.left, pct1),
        c && row('best frequency for ' + c.type + ' [Hz]', m => m.fit.freq, v => fmt(v)),
        c && row('left at that frequency', m => m.fit.left, pct1),
        b.accel.map((q, i) => row('max accel, ' + 100 * q.level + ' % left [mm/s²]', m => acc(m, i), int, 1)),
        b.accel.map((q, i) => row('… with the shaper', m => m.accel[i].type ? shaperName(m.accel[i]) : null,
          v => v || '–'))),
        h('p', {class: 'dim small'}, 'Peak of each test: ', e.runs.map(q => (q.side === 'a' ? 'stock ' :
          'in use ') + fmt(q.peak_hz, 3) + ' Hz').join(' · '))));
  })];
}

function verifyView(r) {
  const st = r.settings;
  const tile = (title, c, unit) => h('div', {class: 'tile'}, h('div', {class: 'dim small'}, title),
    h('div', {class: 'big ' + tone(c)}, pc(c.change)),
    h('div', {class: 'dim small'}, fmt(c.a, 3), ' → ', fmt(c.b, 3), ' ', unit,
      c.lo != null ? ' · 95 % ' + pc(c.lo) + ' … ' + pc(c.hi) : '', c.verdict === 'better' ? '' : ' · ' + c.verdict));
  return [h('div', {class: 'card small'},
    h('p', {}, 'Stock values against the values in use: ', st.pairs, ' pairs of speed sweeps per motor in ',
      'random order, ', st.speeds.length, ' speeds from ', fmt(Math.min(...st.speeds)), ' to ',
      fmt(Math.max(...st.speeds)), ' mm/s on each motor\'s own diagonal, accelerometer ', st.chip, '.'),
    h('p', {class: 'dim'}, 'Motor vibration: the motor\'s electrical orders (0.8, 0.4 and 0.2 mm of belt) ' +
      'taken together, the part the motor parameters act on. All vibration: everything from 20 to ' +
      '200 Hz, frame resonances included. Noise: 200 to 600 Hz. Every change is paired sweep by ' +
      'sweep, with its 95 % interval: "no clear change" when the interval includes zero.')),
  Object.entries(r.motors).map(([axis, m]) => {
    const name = 'Motor ' + axis.toUpperCase() + ' · diagonal ' + MOTOR_DIAGONAL[axis];
    if (m.same) return h('div', {class: 'card'}, h('h2', {}, name), h('p', {}, 'Runs its stock values: nothing to compare.'));
    const o = m.summary.overall, rows = m.summary.speeds;
    const orders = ['o1_um', 'o2_um', 'o4_um'].map((k, i) => [k, ['order 1 (0.8 mm)', 'order 2 (0.4 mm)',
      'order 4 (0.2 mm)'][i], ['#2f8cff', '#ff9f1a', '#18b38a'][i]]);
    return h('div', {class: 'card'}, h('h2', {}, name),
      h('p', {class: 'small'}, Object.keys(m.stock).map(n => h('span', {class: 'chg'}, label(n), ' ',
        h('b', {}, fmt(m.stock[n]), ' → ', fmt(m.now[n]))))),
      h('div', {class: 'tiles'}, tile('Motor vibration removed', o.motor_um, 'µm'),
        tile('All vibration 20–200 Hz', o.vib_um, 'µm'), tile('Noise 200–600 Hz', o.noise, 'mm/s²'),
        tile('Hum at standstill', o.hum, 'mm/s²')),
      h('div', {class: 'grid'},
        h('div', {}, h('h3', {}, 'Motor vibration, stock against in use'),
          h('div', {class: 'dim small'}, 'shaded = vibration removed'), harmonicsPlot(m)),
        h('div', {}, h('h3', {}, 'Change, in use against stock'),
          h('div', {class: 'dim small'}, 'lower is better · whiskers = 95 % interval · faint = no clear change'),
          changeBars(rows, [{key: 'motor_um', name: 'motor vibration', color: C_NOW},
            {key: 'vib_um', name: 'all vibration 20–200 Hz', color: C_ALL}])),
        h('div', {}, h('h3', {}, 'By electrical order'),
          h('div', {class: 'dim small'}, 'dashed = stock, solid = in use'),
          plot({series: orders.flatMap(([k, n, c]) => [
            {name: n, color: c, points: rows.map(q => ({x: q.speed, y: q[k].b}))},
            {name: '', color: c, dash: true, points: rows.map(q => ({x: q.speed, y: q[k].a}))}]),
          log: true, yLabel: 'vibration [µm, log]', xLabel: 'speed on the motor\'s diagonal [mm/s]'})),
        h('div', {}, h('h3', {}, 'Noise 200–600 Hz'), h('div', {class: 'dim small'}, '\u00a0'),
          plot({series: [{name: 'stock', color: C_STOCK, points: rows.map(q => ({x: q.speed, y: q.noise.a}))},
            {name: 'in use', color: C_NOW, points: rows.map(q => ({x: q.speed, y: q.noise.b}))}],
          yLabel: 'noise [mm/s²]', xLabel: 'speed on the motor\'s diagonal [mm/s]'}))),
      h('details', {}, h('summary', {}, 'Table per speed'),
        h('table', {class: 'compact'}, h('tr', {}, ['mm/s', 'stock µm', 'in use µm', 'change', '95 %',
          'order 1', 'order 2', 'order 4', 'all 20–200 Hz', 'noise'].map((t, i) => h('th', {class: i ? 'num' : ''}, t))),
        rows.map(q => h('tr', {}, h('td', {}, fmt(q.speed)), h('td', {class: 'num'}, fmt(q.motor_um.a, 3)),
          h('td', {class: 'num'}, fmt(q.motor_um.b, 3)),
          h('td', {class: 'num ' + tone(q.motor_um)}, pc(q.motor_um.change)),
          h('td', {class: 'num dim'}, q.motor_um.lo == null ? '–' : pc(q.motor_um.lo) + ' … ' + pc(q.motor_um.hi)),
          ['o1_um', 'o2_um', 'o4_um', 'vib_um', 'noise'].map(k => h('td', {class: 'num ' + tone(q[k])},
            pc(q[k].change))))))),
      h('p', {class: 'dim small'}, 'Pair order: ', (m.order || []).join(' '), ' (a = stock, b = in use).'));
  })];
}

function measureView(r) {
  const st = r.settings;
  return [h('div', {class: 'card'}, h('p', {}, 'speeds ', st.speeds.join(', '), ' mm/s, ',
    fmt(st.accel), ' mm/s², ', st.repeats, ' repeats, accelerometer ', st.chip)),
    Object.entries(r.summary).map(([d, metrics]) => h('div', {class: 'card'},
      h('h3', {}, 'direction ' + d),
      h('table', {class: 'compact'}, h('tr', {}, ['metric', 'mean', 'spread (cv)', ''].map(t => h('th', {}, t))),
        METRICS.map(k => {
          const m = metrics[k] || {};
          return h('tr', {}, h('td', {}, k), h('td', {class: 'num'}, fmt(m.mean, 3), ' ', UNITS[k]),
            h('td', {class: 'num'}, m.cv == null ? '–' : (100 * m.cv).toFixed(1) + ' %'),
            h('td', {class: 'dim'}, m.at_floor ? 'at noise floor' : ''));
        }))))];
}

// speed sweep: electrical orders against speed, optionally over an earlier sweep
const ORDER_SERIES = [['o1_um', 'order 1 (0.8 mm)', '#2f8cff'], ['o2_um', 'order 2 (0.4 mm)', '#ff9f1a'],
  ['o4_um', 'order 4 (0.2 mm)', '#18b38a']];
async function setSweepRef(name) {
  S.sweepRef = null;
  if (name) {
    const r = await fetchJson(DATA + '/reports/' + name);
    if (r) S.sweepRef = Object.assign(r, {name}); else alertError(name + ': not readable');
  }
  renderReports();
}
function sweepView(r) {
  const ref = S.sweepRef && S.sweepRef.name !== S.reportName ? S.sweepRef : null;
  const others = S.reports.map(f => f.filename).filter(n => /^sweep-.*\.json$/.test(n) &&
    n !== S.reportName).sort().reverse();
  const pick = h('select', {onchange: e => setSweepRef(e.target.value)},
    h('option', {value: ''}, 'nothing'),
    others.map(n => h('option', {value: n, selected: ref && ref.name === n},
      when(n.replace(/^sweep-|\.json$/g, '')))));
  const delta = (now, was) => now == null || was == null || !was ? ''
    : h('span', {class: 'small ' + (now < 0.95 * was ? 'better' : now > 1.05 * was ? 'worse' : 'dim')},
      ' ' + pc(now / was - 1));
  const cols = ['o1_um', 'o2_um', 'o4_um', 'vib_um', 'noise'];
  return [h('div', {class: 'card small'},
    h('p', {}, 'Constant-speed passes on each motor\'s own diagonal at ', fmt(r.settings.accel),
      ' mm/s², accelerometer ', r.settings.chip, '. Amplitudes are the peak of the line at each electrical order.'),
    h('p', {class: 'noprint'}, 'Lay over an earlier sweep (dashed): ', pick),
    ref ? h('p', {class: 'dim'}, 'Two sweeps taken hours apart differ by up to 30 % on one line with ' +
      'nothing changed: to compare two sets of values, use Verify.') : ''),
  Object.entries(r.motors).map(([motor, m]) => {
    const was = ref && ref.motors[motor];
    const old = v => was && (was.rows.find(q => q.speed === v) || {});
    const pts = (rows, k) => rows.filter(q => !q.skipped).map(q => ({x: q.speed, y: q[k]}));
    const values = Object.entries(m.values || {}).map(([k, v]) => {
      const b = was && (was.values || {})[k];
      return h('span', {class: 'chg'}, k, ' ', h('b', {}, (b != null && !same(b, v) ? fmt(b) + ' → ' : '') + fmt(v)));
    });
    return h('div', {class: 'card'}, h('h2', {}, 'Motor ' + motor.toUpperCase() + ' · diagonal ' +
      (MOTOR_DIAGONAL[motor] || m.direction)),
      h('p', {class: 'small'}, values),
      h('p', {class: 'small'}, 'hum at standstill ', fmt(m.hum, 3), ' mm/s²', was ? delta(m.hum, was.hum) : ''),
      h('div', {class: 'grid'},
        plot({series: ORDER_SERIES.flatMap(([k, name, color]) => [
          {name, color, points: pts(m.rows, k)}, was ? {name: '', color, dash: true, points: pts(was.rows, k)} : null])
          .filter(Boolean), log: true, yLabel: 'vibration [µm, log]', xLabel: 'speed on the motor\'s diagonal [mm/s]'}),
        plot({series: [{name: 'noise 200–600 Hz', color: C_NOISE, points: pts(m.rows, 'noise')},
          was ? {name: '', color: C_NOISE, dash: true, points: pts(was.rows, 'noise')} : null].filter(Boolean),
        yLabel: 'noise [mm/s²]', xLabel: 'speed on the motor\'s diagonal [mm/s]'})),
      h('details', {}, h('summary', {}, 'Table per speed'),
        h('table', {class: 'compact'}, h('tr', {}, ['mm/s', 'belt mm/s', 'order 1 µm', 'order 2 µm', 'order 4 µm',
          'all 20–200 Hz µm', 'noise mm/s²'].map((t, i) => h('th', {class: i ? 'num' : ''}, t))),
        m.rows.map(q => q.skipped
          ? h('tr', {}, h('td', {}, fmt(q.speed)), h('td', {colspan: 6, class: 'dim'}, 'skipped: ' + q.skipped))
          : h('tr', {}, h('td', {}, fmt(q.speed)), h('td', {class: 'num'}, fmt(q.belt, 3)),
            cols.map(k => h('td', {class: 'num'}, fmt(q[k], 3), was ? delta(q[k], (old(q.speed) || {})[k]) : '')),
            q.problems && q.problems.length ? h('td', {class: 'worse small'}, q.problems.join('; ')) : '')))));
  })];
}
function homingView(r) {
  return h('div', {class: 'card'},
    h('p', {class: r.error ? 'worse' : 'better'}, r.ok + ' of ' + r.count + ' homings of X and Y passed'),
    r.error ? h('p', {}, 'Stopped at the first failure: ', r.error, '. Do not keep these motor values.') : '',
    Object.entries(r.values || {}).map(([m, v]) => h('p', {class: 'small'}, 'motor ' + m + ': ' +
      Object.entries(v).map(([k, x]) => k + ' ' + fmt(x)).join(', '))));
}

function forest(metrics) {
  // change per metric with its 95 % interval, -50 % .. +50 %
  const W = 460, L = 110, R = 20, row = 24, span = 0.5;
  const x = v => L + (Math.max(-span, Math.min(span, v)) + span) / (2 * span) * (W - L - R);
  const rows = METRICS.filter(k => metrics[k]);
  const H = rows.length * row + 26;
  return s('svg', {viewBox: `0 0 ${W} ${H}`, width: '100%', style: 'max-width:520px'},
    s('line', {x1: x(0), x2: x(0), y1: 0, y2: H - 20, class: 'axis'}),
    [-0.5, -0.25, 0.25, 0.5].map(v => s('text', {x: x(v), y: H - 6, 'text-anchor': 'middle'},
      (v > 0 ? '+' : '') + v * 100 + '%')),
    rows.map((k, i) => {
      const m = metrics[k];
      const y = i * row + 14;
      const color = {better: '#4caf50', worse: '#f44336'}[m.verdict] || '#9a9a9a';
      return s('g', {}, s('text', {x: 4, y: y + 4}, k),
        m.lo != null && s('line', {x1: x(m.lo), x2: x(m.hi), y1: y, y2: y, stroke: color, 'stroke-width': 2}),
        m.change != null && s('circle', {cx: x(m.change), cy: y, r: 4, fill: color}));
    }));
}

function compareView(r) {
  const intro = r.kind === 'compare'
    ? h('p', {}, 'motor ', r.motor, ', ', r.param, ': A ', fmt(r.from), ', B ', fmt(r.to), ', ',
      r.pairs, ' pairs, order ', (r.order || []).join(' '), '. ',
      h('b', {class: r.kept ? 'better' : ''}, r.kept ? 'B kept' : 'B not kept, A written back'))
    : h('p', {}, 'motor ', r.motor, ': stock (A) against the profile (B), ', r.pairs, ' pairs');
  return [h('div', {class: 'card'}, intro),
    Object.entries(r.summary || {}).map(([d, metrics]) => h('div', {class: 'card'},
      h('h3', {}, 'direction ' + d), forest(metrics),
      h('table', {}, h('tr', {}, ['metric', 'A', 'B', 'change', '95 % interval', 'verdict']
        .map(t => h('th', {}, t))),
      METRICS.map(k => {
        const m = metrics[k] || {};
        return h('tr', {}, h('td', {}, k), h('td', {class: 'num'}, fmt(m.a, 3)),
          h('td', {class: 'num'}, fmt(m.b, 3)), h('td', {class: 'num'}, pct(m.change)),
          h('td', {class: 'num'}, pct(m.lo), ' … ', pct(m.hi)),
          h('td', {class: m.verdict}, m.verdict));
      }))))];
}

function calibrateView(r) {
  const changed = Object.keys(r.best || {}).filter(k => r.best[k] !== r.start[k]);
  return [h('div', {class: 'card'}, h('p', {}, 'motor ', r.motor, ', ', r.pairs, ' pairs per step',
    r.complete ? '' : ' (stopped before the end)'),
    h('p', {}, changed.length ? 'changed: ' + changed.map(k => k + ' ' + fmt(r.start[k]) + ' → ' +
      fmt(r.best[k])).join(', ') + '. Calibrate input shaping again.' : 'nothing changed')),
    h('div', {class: 'card'}, h('table', {}, h('tr', {}, ['parameter', 'from', 'to', 'target change',
      'kept'].map(t => h('th', {}, t))),
    r.steps.map(st => {
      const target = st.param === 'controller_cur_filter_param_fc' ? 'hf' : 'settle_um';
      const m = (Object.values(st.summary || {})[0] || {})[target] || {};
      return h('tr', {}, h('td', {}, st.param), h('td', {class: 'num'}, fmt(st.from)),
        h('td', {class: 'num'}, fmt(st.to)),
        h('td', {class: 'num ' + (m.verdict || '')}, target + ' ' + pct(m.change)),
        h('td', {class: st.kept ? 'better' : ''}, st.kept ? 'kept' : 'no'));
    })))];
}

function lineChart(points, label) {
  // points: [{x, y, bad}] in step order
  const W = 460, H = 160, L = 50, B = 22, T = 8, R = 10;
  const xs = points.map(p => p.x), ys = points.map(p => p.y).filter(v => v != null);
  if (!ys.length) return null;
  const x0 = Math.min(...xs), x1 = Math.max(...xs) || 1, y1 = Math.max(...ys) * 1.1 || 1;
  const X = v => L + (x1 === x0 ? 0.5 : (v - x0) / (x1 - x0)) * (W - L - R);
  const Y = v => T + (1 - v / y1) * (H - T - B);
  const good = points.filter(p => p.y != null);
  return s('svg', {viewBox: `0 0 ${W} ${H}`, width: '100%', style: 'max-width:520px'},
    s('line', {x1: L, x2: W - R, y1: H - B, y2: H - B, class: 'axis'}),
    s('line', {x1: L, x2: L, y1: T, y2: H - B, class: 'axis'}),
    s('text', {x: 4, y: T + 10}, fmt(y1, 3)), s('text', {x: 4, y: H - B}, '0'),
    s('text', {x: L, y: H - 6}, fmt(x0)), s('text', {x: W - R, y: H - 6, 'text-anchor': 'end'}, fmt(x1)),
    s('text', {x: W / 2, y: H - 6, 'text-anchor': 'middle'}, label),
    s('polyline', {fill: 'none', stroke: '#2196f3', 'stroke-width': 2,
      points: good.map(p => X(p.x) + ',' + Y(p.y)).join(' ')}),
    good.map(p => s('circle', {cx: X(p.x), cy: Y(p.y), r: 3.5, fill: p.bad ? '#f44336' : '#2196f3'})));
}

function limitsView(r) {
  const sm = r.summary || {};
  const dirs = [...new Set(r.steps.flatMap(st => Object.keys(st.step || {})))];
  return [h('div', {class: 'card'},
    h('p', {}, 'last pass ', h('b', {}, fmt(sm.last_pass), ' ', sm.unit || ''), ', first failure ',
      fmt(sm.first_fail), ', recommended ', h('b', {class: 'better'}, fmt(sm.recommended), ' ',
        sm.unit || ''), sm.flat ? ' (the corner ringing is the same at every value: the accelerometer cannot choose it, print a corner test)'
          : sm.reached_cap ? ' (no limit found up to the cap)' : '',
      r.complete ? '' : ' (stopped before the end)'),
    h('table', {}, h('tr', {}, h('th', {}, 'value'), h('th', {}, 'result')),
      r.steps.map(st => h('tr', {}, h('td', {class: 'num'}, fmt(st.value)),
        h('td', {class: st.reasons.length ? 'worse' : 'better'}, st.reasons.join('; ') || 'pass'))))),
  dirs.map(d => h('div', {class: 'card'}, h('h3', {}, 'direction ' + d),
    ['settle_um', 'accel_ratio'].map(k => lineChart(r.steps.map(st => ({x: st.value,
      y: (((st.step || {})[d] || {}).metrics || {})[k], bad: st.reasons.length > 0})),
    k + ' ' + UNITS[k] + ' against ' + (sm.unit || 'value')))))];
}

// console
function log(text, kind) {
  S.console.push({text: String(text), kind: kind || (String(text).startsWith('!!') ? 'err' : '')});
  if (S.console.length > 400) S.console.splice(0, S.console.length - 400);
  if (kind !== 'cmd' && String(text).startsWith('!!')) alertError(String(text).replace(/^!!\s*/, ''));
  renderConsole();
}
function renderConsole() {
  const box = h('div', {class: 'console'}, S.console.map(l => h('div', {class: l.kind}, l.kind === 'cmd' ? '> ' + l.text : l.text)));
  $('tab-console').replaceChildren(h('div', {class: 'card'}, h('h2', {}, 'Console'),
    h('p', {class: 'dim small'}, 'Every G-code answer since this page opened.'), box));
  box.scrollTop = box.scrollHeight;
}

// -- start ------------------------------------------------------------------
$('tabs').replaceChildren(...TABS.map(([t, label]) =>
  h('button', {'data-tab': t, onclick: () => showTab(t)}, label)));
buildTests();
renderAll();
renderConsole();
showTab(TABS.some(t => t[0] === qs.get('tab')) ? qs.get('tab') : 'overview');
connect();
