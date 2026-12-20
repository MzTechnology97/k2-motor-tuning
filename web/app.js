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
  ['tuning', 'Tuning'], ['limits', 'Limits'], ['calibration', 'Motor calibration'],
  ['reports', 'Reports'], ['console', 'Console']];

const S = {connected: false, klippy: null, status: {}, api: null, files: [],
  reports: [], report: null, reportName: null, console: [], readAt: null,
  calibrateStep: sessionStorage.getItem('k2mt-calibrate'), errors: []};
const gated = [];
let showCurrent = () => {};  // the compare form's "now" hint, set by buildTuning()          // [button, need] pairs, enabled by updateUi()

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

// overview: motors, tuned values, files, quick actions
function renderOverview() {
  const mc = S.status.motor_control || {};
  const motorCard = axis => {
    const f = (mc.faults || {})[axis] || {};
    const t = (mc.temperatures || {})[axis] || {};
    const a = axes()[axis] || {};
    return h('div', {class: 'card'},
      h('h2', {}, 'Motor ' + axis + (axis === 'x' ? ' (diagonal +X−Y)' : ' (diagonal +X+Y)')),
      h('div', {}, 'fault: ', f.error_code || f.warning_code ? h('span', {class: 'worse'},
        [...(f.error_labels || []), ...(f.warning_labels || [])].join(', ') ||
        'error ' + f.error_code + ', warning ' + f.warning_code) : 'none'),
      h('div', {}, 'controller temperature: ', t.valid ? fmt(t.temperature, 3) + ' °C' : '–'),
      h('div', {}, 'parameter version: ', fmt(a.param_version), a.firmware ? ' (' + a.firmware + ')' : ''),
      h('table', {}, h('tr', {}, h('th', {}, 'tuned parameter'), h('th', {class: 'num'}, 'now'),
        h('th', {class: 'num'}, 'at start-up')),
      TUNED.map(([short, key, label]) => {
        const n = nameOf(key);
        const now = ram(axis, n);
        const boot = (a.boot || {})[n];
        return h('tr', {class: now != null && boot != null && Math.abs(now - boot) > 1e-6 * Math.abs(boot || 1) ? 'changed' : ''},
          h('td', {}, label), h('td', {class: 'num'}, fmt(now)), h('td', {class: 'num'}, fmt(boot)));
      })),
      a.read_at == null && h('div', {class: 'dim small'}, 'Values appear after "Read parameters".'));
  };
  const has = name => S.files.some(f => f.filename === name);
  const inUse = axis => {
    const d = ramNotFlash(axis), v = axes()[axis] || {};
    if (!d) return h('span', {class: 'dim'}, 'press "Read parameters" to see the values in use');
    if (!d.length) return 'factory values in use';
    return 'in use, different from the motor\'s factory values: ' +
      d.map(n => n + ' ' + fmt(v.values[n]) + ' (' + fmt(v.flash[n]) + ')').join(', ');
  };
  const files = h('div', {class: 'card'}, h('h2', {}, 'Saved files'),
    h('table', {}, ['x', 'y'].map(a => h('tr', {},
      h('td', {}, 'motor ' + a),
      h('td', {}, has('stock-' + a + '.json') ? h('a', {href: fileUrl(DATA + '/stock-' + a + '.json'), target: '_blank'}, 'stock values') : h('span', {class: 'dim'}, 'no stock backup yet')),
      h('td', {}, has('profile-' + a + '.json') ? h('a', {href: fileUrl(DATA + '/profile-' + a + '.json'), target: '_blank'}, 'profile of the automatic calibration') : h('span', {class: 'dim'}, 'no automatic calibration kept')),
      h('td', {class: 'small'}, inUse(a))))),
    h('div', {class: 'dim small'}, 'A profile is written only when "Calibrate" keeps a change. Values set by hand and saved ' +
      'are in the [motor_control] file and show in the last column. Backups: config/' + DATA + '/backups, copies of the ' +
      '[motor_control] file: config/' + DATA + '/config-backups.'));
  const actions = h('div', {class: 'card'}, h('h2', {}, 'Actions'),
    h('div', {class: 'row'},
      button('Read parameters', () => gcode('MOTOR_PARAM_DUMP AXIS=XY'), 'idle api'),
      button('Save a backup', () => gcode('MOTOR_TUNING_BACKUP'), 'idle write'),
      button('Plugin status', () => { showTab('console'); gcode('MOTOR_TUNING_STATUS'); }),
      button('Home X and Y', async () => {
        if (await confirmDialog('Home X and Y', h('p', {}, 'Runs G28 X Y; Z is not homed ' +
            'and does not move.'), 'Home', BED)) gcode('G28 X Y');
      }, 'idle')),
    h('p', {class: 'dim small'}, 'Reading the parameters holds the G-code queue for a ' +
      'few seconds and is refused during a print.'),
    apiProblem() && h('p', {class: 'small'}, 'Parameter writes: ' + apiProblem() + '. ' +
      'Measurements and limit searches still work.'));
  const old = $('tab-overview');
  old.replaceChildren(h('div', {class: 'grid'}, motorCard('x'), motorCard('y')),
    h('div', {class: 'grid'}, actions, files));
  updateUi();
}

// parameters: every parameter the API knows, edit the writable ones
const paramView = {filter: '', writableOnly: false};
function renderParams() {
  const tab = $('tab-parameters');
  const tbl = table();
  const x = axes().x || {}, y = axes().y || {};
  const names = Object.keys(tbl).length ? Object.keys(tbl) : Object.keys(x.values || {});
  const f = paramView.filter.toLowerCase();
  const rows = names.filter(n => {
    const p = tbl[n] || {};
    return (!f || n.toLowerCase().includes(f) || String(p.id) === f ||
      (p.key || '').toLowerCase().includes(f)) && (!paramView.writableOnly || p.writable);
  }).map(n => {
    const p = tbl[n] || {};
    const vx = ram('x', n), vy = ram('y', n);
    const boot = (x.boot || {})[n], bootY = (y.boot || {})[n];
    const moved = (v, b) => b != null && v != null && v !== b;
    return h('tr', {class: moved(vx, boot) || moved(vy, bootY) ? 'changed' : ''},
      h('td', {class: 'num'}, fmt(p.id)), h('td', {}, n, h('div', {class: 'dim small'}, p.unit || '')),
      h('td', {class: 'num'}, fmt(vx)), h('td', {class: 'num'}, fmt(vy)),
      h('td', {class: 'num'}, fmt((x.flash || {})[n])), h('td', {class: 'num'}, fmt((y.flash || {})[n])),
      h('td', {class: 'num'}, fmt(boot)), h('td', {class: 'num'}, fmt(bootY)),
      h('td', {}, p.writable ? fmt(p.min) + ' … ' + fmt(p.max) : h('span', {class: 'dim'}, 'read-only')),
      h('td', {}, p.level || ''),
      h('td', {}, p.writable && button('Edit', () => editParam(n, p), 'idle write')));
  });
  const search = h('input', {type: 'search', placeholder: 'filter by name, id or key',
    value: paramView.filter, oninput: e => { paramView.filter = e.target.value; renderParamsSoon(); }});
  tab.replaceChildren(
    h('div', {class: 'card'},
      h('div', {class: 'row'}, search,
        h('label', {}, h('input', {type: 'checkbox', checked: paramView.writableOnly,
          onchange: e => { paramView.writableOnly = e.target.checked; renderParams(); }}), 'writable only'),
        button('Read parameters', () => gcode('MOTOR_PARAM_DUMP AXIS=XY'), 'idle api'),
        button('Restore stock values…', () => restore('stock'), 'idle write'),
        button('Restore start-up values…', () => restore('boot'), 'idle write')),
      h('p', {class: 'dim small'}, 'RAM is what the motor runs now; flash is what it loads ' +
        'at power-on; start-up is what it runs after Kalico starts (the [motor_control] ' +
        'value, else flash). Orange rows differ from start-up. Bounds and levels come from ' +
        'Kalico\'s parameter API, which checks every write again.'),
      names.length ? h('table', {}, h('tr', {}, ['id', 'name', 'X', 'Y', 'X flash', 'Y flash',
        'X start-up', 'Y start-up', 'bounds', 'level', ''].map((t, i) => h('th', {class: i > 1 && i < 8 ? 'num' : ''}, t))), rows)
        : h('p', {}, 'No values yet: press "Read parameters".')));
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

// tuning: measure, compare, calibrate, verify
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

function buildTuning() {
  const mDirs = dirChecks(['x', 'y', 'mx', 'my']);
  const mSpeeds = h('input', {value: '50,150,300'});
  const mAccel = num('accel', 10000);
  const mRep = num('repeats', 3, {min: 2, max: 10});
  const measure = h('div', {class: 'card'}, h('h2', {}, 'Measure'),
    h('p', {class: 'dim small'}, 'Strokes at three speeds on each direction, repeated; ' +
      'the report gives each metric and how much it varies between repeats. Writes nothing.'),
    form([['directions', mDirs], ['speeds (mm/s)', mSpeeds], ['acceleration', mAccel],
      ['repeats', mRep]]),
    button('Measure…', async () => {
      if (await confirmDialog('Measure', MOVES, 'Start', BED)) {
        gcode('MOTOR_TUNING_MEASURE DIRECTION=' + checked(mDirs) + ' SPEEDS=' +
          mSpeeds.value.replace(/\s/g, '') + ' ACCEL=' + mAccel.value + ' REPEATS=' + mRep.value);
      }
    }, 'move', 'primary'));

  const sMotor = h('select', {}, h('option', {value: 'XY'}, 'X and Y'),
    h('option', {value: 'X'}, 'X'), h('option', {value: 'Y'}, 'Y'));
  const sSpeeds = h('input', {value: '8,10,12,15,20,25,30,40,60,80,100,150,200', size: 36});
  const sweep = h('div', {class: 'card'}, h('h2', {}, 'Speed sweep'),
    h('p', {class: 'dim small'}, 'Passes at constant speed on each motor\'s own diagonal. The ' +
      'report shows the vibration at the motor\'s electrical orders against speed, the noise ' +
      'above 200 Hz and the hum at standstill, and can be laid over an earlier sweep: run one ' +
      'before and one after a change. About three minutes per motor. Writes nothing.'),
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
      'loop gain that is too high makes that fail. Homes X and Y repeatedly with the values ' +
      'the motors hold now: each time after fast moves, every second time also after a rest. ' +
      'Stops at the first failure. Run it before keeping new gains, and once on a cold printer.'),
    form([['homings', hCount]]),
    button('Check homing…', async () => {
      if (await confirmDialog('Homing check', h('p', {}, 'Homes X and Y ' + hCount.value +
          ' times and moves fast across the bed in between. Z does not move.'), 'Start', BED)) {
        gcode('MOTOR_TUNING_HOMING COUNT=' + hCount.value);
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
      'order, on the motor\'s own diagonal. B is kept, in RAM and in [motor_control], only if ' +
      'its target metric is better and nothing is worse; otherwise A is written back. At most ' +
      'three steps from the current value.'),
    form([['motor', cMotor], ['parameter', cParam], ['new value', h('span', {}, cValue, ' ', cNow)],
      ['pairs', cPairs]]),
    button('Compare…', async () => {
      const exp = cParam.value === 'leso_z3k';
      if (await confirmDialog('Compare ' + cParam.value, [MOVES, h('p', {}, 'Every switch ' +
          'between A and B writes the motor\'s RAM and homes X and Y (G28 X Y).')], 'Start', BED)) {
        gcode('MOTOR_TUNING_COMPARE MOTOR=' + cMotor.value + ' PARAM=' + cParam.value +
          ' VALUE=' + cValue.value + ' PAIRS=' + cPairs.value + (exp ? ' EXPERIMENTAL=1' : ''));
      }
    }, 'move write', 'primary'));

  const kMotor = motorSelect();
  const kParam = paramSelect(true);
  const kPairs = num('pairs', 5, {min: 3, max: 10});
  const kExp = h('input', {type: 'checkbox'});
  const calibrate = h('div', {class: 'card'}, h('h2', {}, 'Calibrate'),
    h('p', {class: 'dim small'}, 'The comparison above, one step at a time: up while it helps, ' +
      'else down. Each parameter in turn, so a full run takes many comparisons. Kept values go into [motor_control] and a profile; calibrate input ' +
      'shaping again afterwards.'),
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
    }, 'move write', 'primary'));

  const vMotor = motorSelect();
  const vPairs = num('pairs', 5, {min: 3, max: 10});
  const verify = h('div', {class: 'card'}, h('h2', {}, 'Verify a profile'),
    h('p', {class: 'dim small'}, 'Stock values (A) against the saved profile (B) on all four ' +
      'directions. Changes nothing; the motor gets back the values it had before.'),
    form([['motor', vMotor], ['pairs', vPairs]]),
    button('Verify…', async () => {
      if (await confirmDialog('Verify motor ' + vMotor.value, MOVES, 'Start', BED)) {
        gcode('MOTOR_TUNING_VERIFY MOTOR=' + vMotor.value + ' PAIRS=' + vPairs.value);
      }
    }, 'move write', 'primary'));
  $('tab-tuning').replaceChildren(h('div', {class: 'grid'}, sweep, homing, measure, compare, calibrate, verify));
  showNow();
}

function buildLimits() {
  const test = h('select', {}, h('option', {value: 'velocity'}, 'velocity (from 300, steps of 50 mm/s)'),
    h('option', {value: 'accel'}, 'acceleration at 600 mm/s (from 5000, steps of 2500)'),
    h('option', {value: 'scv'}, 'square corner velocity (from 5, steps of 2.5)'));
  const start = num('start', '');
  const end = num('end', '');
  const rounds = num('rounds', 3, {min: 1, max: 5});
  const dirs = dirChecks(['x', 'y', 'mx', 'my']);
  $('tab-limits').replaceChildren(h('div', {class: 'card'}, h('h2', {}, 'Limit search'),
    h('p', {class: 'dim small'}, 'Steps the value up until a check fails: a motor fault or ' +
      'warning, measured acceleration below 90 % of the commanded one, vibration three times ' +
      'the first step, lost samples, a controller above 90 °C. Recommends 85 % of the last ' +
      'passing velocity or acceleration. Caps: 1000 mm/s path, 1200 mm/s at a motor, ' +
      '40000 mm/s², 25 mm/s corner. Start with a small range: the motors\' tracking error is ' +
      'not readable, so a step can still end in a motor fault, which shuts Klipper down.'),
    form([['test', test], ['start (empty: default)', start], ['end (empty: cap)', end],
      ['rounds per step', rounds], ['directions', dirs]]),
    button('Search…', async () => {
      if (await confirmDialog('Limit search: ' + test.value, MOVES, 'Start', BED)) {
        gcode('MOTOR_TUNING_LIMITS TEST=' + test.value + (start.value ? ' START=' + start.value : '') +
          (end.value ? ' END=' + end.value : '') + ' ROUNDS=' + rounds.value +
          (test.value === 'scv' ? '' : ' DIRECTION=' + checked(dirs)));
      }
    }, 'move', 'primary')));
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

// reports
function renderReports() {
  const list = S.reports.filter(f => f.filename.endsWith('.json')).map(f => {
    const [kind, ...rest] = f.filename.replace(/\.json$/, '').split('-');
    return h('button', {class: f.filename === S.reportName ? 'on' : '',
      onclick: () => openReport(f.filename)},
      h('b', {}, kind), ' ', h('span', {class: 'dim'}, rest.join('-')));
  });
  $('tab-reports').replaceChildren(h('div', {class: 'cols'},
    h('div', {class: 'card list'}, h('h2', {}, 'Reports'),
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
    h('h2', {}, {measure: 'Measurement', sweep: 'Speed sweep', homing: 'Homing check', limits: 'Limit search', compare: 'Comparison',
      calibrate: 'Calibration', verify: 'Verification'}[r.kind] || r.kind, ' ', r.created),
    h('div', {class: 'row noprint'},
      h('a', {href: fileUrl(base + '.json'), download: name}, 'JSON'),
      h('a', {href: fileUrl(base + '.txt'), download: name.replace(/json$/, 'txt')}, 'text'),
      button('Print / save as PDF', () => window.print())));
  const body = {measure: measureView, sweep: sweepView, homing: homingView, limits: limitsView, compare: compareView,
    verify: compareView, calibrate: calibrateView}[r.kind];
  return [head, body ? body(r) : h('pre', {}, JSON.stringify(r, null, 1))];
}

function measureView(r) {
  const st = r.settings;
  return [h('div', {class: 'card'}, h('p', {}, 'speeds ', st.speeds.join(', '), ' mm/s, ',
    fmt(st.accel), ' mm/s², ', st.repeats, ' repeats, accelerometer ', st.chip)),
    Object.entries(r.summary).map(([d, metrics]) => h('div', {class: 'card'},
      h('h3', {}, 'direction ' + d),
      h('table', {}, h('tr', {}, ['metric', 'mean', 'spread (cv)', ''].map(t => h('th', {}, t))),
        METRICS.map(k => {
          const m = metrics[k] || {};
          return h('tr', {}, h('td', {}, k), h('td', {class: 'num'}, fmt(m.mean, 3), ' ', UNITS[k]),
            h('td', {class: 'num'}, m.cv == null ? '–' : (100 * m.cv).toFixed(1) + ' %'),
            h('td', {class: 'dim'}, m.at_floor ? 'at noise floor' : ''));
        }))))];
}

// speed sweep: electrical orders against speed, laid over an earlier sweep
const ORDER_SERIES = [['o1_um', 'order 1 (0.8 mm)', '#2196f3'], ['o2_um', 'order 2 (0.4 mm)', '#ff9800'],
  ['o4_um', 'order 4 (full step)', '#4caf50']];
function seriesChart(series, label) {
  // series: [{color, dash, points: [{x, y}]}], x on a log scale
  const W = 460, H = 190, L = 50, B = 34, T = 8, R = 10;
  const all = series.flatMap(q => q.points).filter(p => p.y != null);
  if (!all.length) return null;
  const x0 = Math.log(Math.min(...all.map(p => p.x))), x1 = Math.log(Math.max(...all.map(p => p.x)));
  const y1 = Math.max(...all.map(p => p.y)) * 1.1 || 1;
  const X = v => L + (x1 === x0 ? 0.5 : (Math.log(v) - x0) / (x1 - x0)) * (W - L - R);
  const Y = v => T + (1 - v / y1) * (H - T - B);
  const ticks = [...new Set(all.map(p => p.x))].sort((a, b) => a - b);
  return s('svg', {viewBox: `0 0 ${W} ${H}`, width: '100%', style: 'max-width:520px'},
    s('line', {x1: L, x2: W - R, y1: H - B, y2: H - B, class: 'axis'}),
    s('line', {x1: L, x2: L, y1: T, y2: H - B, class: 'axis'}),
    s('text', {x: 4, y: T + 10}, fmt(y1, 3)), s('text', {x: 4, y: H - B}, '0'),
    ticks.filter((v, i) => i % 2 === 0).map(v => s('text', {x: X(v), y: H - B + 13,
      'text-anchor': 'middle'}, fmt(v))),
    s('text', {x: W / 2, y: H - 4, 'text-anchor': 'middle'}, label),
    series.map(q => {
      const good = q.points.filter(p => p.y != null);
      return s('g', {}, s('polyline', Object.assign({fill: 'none', stroke: q.color, 'stroke-width': 2,
        points: good.map(p => X(p.x) + ',' + Y(p.y)).join(' ')},
      q.dash ? {'stroke-dasharray': '5 4', opacity: 0.7} : {})),
      q.dash ? null : good.map(p => s('circle', {cx: X(p.x), cy: Y(p.y), r: 3, fill: q.color})));
    }));
}
async function setSweepRef(name) {
  S.sweepRef = null;
  if (name) {
    try {
      const r = await fetch(fileUrl(DATA + '/reports/' + name), {cache: 'no-store'});
      if (!r.ok) throw new Error(r.status + ' ' + r.statusText);
      S.sweepRef = Object.assign(await r.json(), {name});
    } catch (e) {
      alertError(name + ': ' + e.message);
    }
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
      n.replace(/^sweep-|\.json$/g, ''))));
  const delta = (now, was) => now == null || was == null || !was ? ''
    : h('span', {class: 'small ' + (now < 0.95 * was ? 'better' : now > 1.05 * was ? 'worse' : 'dim')},
      ' ' + pct(now / was - 1));
  const cols = ['o1_um', 'o2_um', 'o4_um', 'vib_um', 'noise'];
  return [h('div', {class: 'card'},
    h('p', {}, 'Constant-speed passes at ', fmt(r.settings.accel), ' mm/s², accelerometer ',
      r.settings.chip, '. Amplitudes are peak values of the line at each electrical order.'),
    h('p', {class: 'noprint'}, 'Lay over an earlier sweep (dashed, "before"): ', pick),
    ref ? h('p', {}, 'Changes are this sweep against ', ref.created, '.') : ''),
  Object.entries(r.motors).map(([motor, m]) => {
    const was = ref && ref.motors[motor];
    const old = v => was && (was.rows.find(q => q.speed === v) || {});
    const pts = (rows, k) => rows.filter(q => !q.skipped).map(q => ({x: q.speed, y: q[k]}));
    const values = Object.entries(m.values || {}).map(([k, v]) => {
      const b = was && (was.values || {})[k];
      return k + ' ' + (b != null && b !== v ? fmt(b) + ' → ' : '') + fmt(v);
    });
    return h('div', {class: 'card'}, h('h3', {}, 'motor ' + motor + ', direction ' + m.direction),
      values.length ? h('p', {class: 'small'}, values.join(', ')) : '',
      h('p', {}, 'hum at standstill ', fmt(m.hum, 3), ' mm/s²', was ? delta(m.hum, was.hum) : ''),
      h('p', {class: 'small'}, ORDER_SERIES.map(([, name, color]) =>
        h('span', {style: 'color:' + color + ';margin-right:1em'}, '● ' + name))),
      seriesChart(ORDER_SERIES.flatMap(([k, , color]) => [
        {color, points: pts(m.rows, k)}, was ? {color, dash: true, points: pts(was.rows, k)} : null])
        .filter(Boolean), 'vibration (µm) against path speed (mm/s)'),
      seriesChart([{color: '#9c27b0', points: pts(m.rows, 'noise')},
        was ? {color: '#9c27b0', dash: true, points: pts(was.rows, 'noise')} : null].filter(Boolean),
      'noise 200–600 Hz (mm/s²) against path speed (mm/s)'),
      h('table', {}, h('tr', {}, ['mm/s', 'belt mm/s', 'order 1 µm', 'order 2 µm', 'order 4 µm',
        'all 20–200 Hz µm', 'noise mm/s²'].map(t => h('th', {}, t))),
      m.rows.map(q => q.skipped
        ? h('tr', {}, h('td', {class: 'num'}, fmt(q.speed)), h('td', {colspan: 6, class: 'dim'},
          'skipped: ' + q.skipped))
        : h('tr', {}, h('td', {class: 'num'}, fmt(q.speed)), h('td', {class: 'num'}, fmt(q.belt, 3)),
          cols.map(k => h('td', {class: 'num'}, fmt(q[k], 3), was ? delta(q[k], (old(q.speed) || {})[k]) : '')),
          q.problems && q.problems.length ? h('td', {class: 'worse small'}, q.problems.join('; ')) : ''))));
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
buildTuning();
buildLimits();
renderAll();
renderConsole();
showTab(TABS.some(t => t[0] === qs.get('tab')) ? qs.get('tab') : 'overview');
connect();
