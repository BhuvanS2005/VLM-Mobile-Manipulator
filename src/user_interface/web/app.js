// Mobile manipulator website: talks to the real backend (REST + WebSocket). No simulated data.
'use strict';

const INDICATORS = [
  'Waiting for command', 'Interpreting', 'Verifying object', 'Verifying destination', 'Task verified',
  'Navigating', 'Avoiding obstacle', 'Approaching object', 'Manipulating', 'Placing', 'Task completed',
  'Object not found', 'Destination not found', 'Navigation failed', 'Manipulation failed',
];
const STATE_INDICATOR = {
  IDLE: 'Waiting for command', RECEIVED: 'Interpreting', INTERPRETING: 'Interpreting',
  VERIFYING_OBJECT: 'Verifying object', VERIFYING_DESTINATION: 'Verifying destination',
  TASK_VALID: 'Task verified', NAVIGATING: 'Navigating', APPROACHING: 'Approaching object',
  MANIPULATING: 'Manipulating', PLACING: 'Placing', COMPLETED: 'Task completed',
};
const CODE_INDICATOR = {
  OBJECT_NOT_FOUND: 'Object not found', DESTINATION_NOT_FOUND: 'Destination not found',
  NAVIGATION_FAILED: 'Navigation failed', MANIPULATION_FAILED: 'Manipulation failed',
  VERIFICATION_FAILED: 'Manipulation failed',
};
const ACTIVE_STATES = new Set(['RECEIVED', 'INTERPRETING', 'VERIFYING_OBJECT', 'VERIFYING_DESTINATION',
  'TASK_VALID', 'NAVIGATING', 'APPROACHING', 'MANIPULATING', 'PLACING']);
const COLORS = { red: '#dc2626', blue: '#2563eb', green: '#16a34a', yellow: '#eab308' };

const $ = (id) => document.getElementById(id);
const ui = {
  state: null, failCode: null, avoiding: false,
  spoken: [],            // every utterance handed to speechSynthesis (also read by the tests)
};
window.__ui = ui;

// ------------------------------------------------------------------ indicators
function buildIndicators() {
  $('indicators').innerHTML = INDICATORS.map((n) => `<li data-name="${n}">${n}</li>`).join('');
}
function renderIndicators() {
  const s = ui.state ? ui.state.state : 'IDLE';
  let active = STATE_INDICATOR[s] || null;
  let cls = 'active';
  if (s === 'COMPLETED') cls += ' ok';
  if (ui.failCode && CODE_INDICATOR[ui.failCode] && !ACTIVE_STATES.has(s) && s !== 'COMPLETED') {
    active = CODE_INDICATOR[ui.failCode]; cls += ' bad';
  } else if (['TASK_INVALID', 'FAILED', 'CANCELLED', 'WAITING_FOR_USER'].includes(s)) {
    active = 'Waiting for command';
    if (s === 'WAITING_FOR_USER') cls += ' warn';
  }
  for (const li of $('indicators').children) {
    const name = li.dataset.name;
    li.className = '';
    if (name === active) li.className = cls;
    if (name === 'Avoiding obstacle' && ui.avoiding && ACTIVE_STATES.has(s)) li.className = 'active warn';
  }
}

// ------------------------------------------------------------------ speech
function speak(text) {
  if (!$('speech-toggle').checked) {     // muted: a pending question is still answerable by voice
    try { setTimeout(() => Voice.speechEnded(), 0); } catch (e) { /* ignore */ }
    return;
  }
  ui.spoken.push(text);
  if (!('speechSynthesis' in window)) { log('warning', 'Speech synthesis is not available in this browser.'); return; }
  const u = new SpeechSynthesisUtterance(text);
  u.rate = 1.0;
  // hands-free replies: listen only after the speech has ENDED (never while speaking)
  u.onend = () => { try { Voice.speechEnded(); } catch (e) { /* voice must never break the page */ } };
  window.speechSynthesis.speak(u);
}

// ------------------------------------------------------------------ log + toasts
function log(level, text) {
  const li = document.createElement('li');
  const t = new Date().toLocaleTimeString([], { hour12: false });
  li.innerHTML = `<time>${t}</time><span class="${level}"></span>`;
  li.querySelector('span').textContent = text;
  $('log').prepend(li);
  while ($('log').children.length > 200) $('log').lastChild.remove();
}
function toast(level, text) {
  const d = document.createElement('div');
  d.className = `toast ${level}`;
  d.textContent = text;
  $('toasts').append(d);
  setTimeout(() => d.remove(), level === 'error' ? 12000 : 7000);
}
function banner(level, text) {
  $('banner').className = `banner banner-${level}`;
  $('banner').textContent = text;
}

// ------------------------------------------------------------------ task timer
// Wall-clock time from the moment the page first sees a task until it ends (display only;
// the same measure as the test scripts: command -> COMPLETED / FAILED / TASK_INVALID / CANCELLED).
const END_STATES = new Set(['COMPLETED', 'FAILED', 'TASK_INVALID', 'CANCELLED']);
const timer = { task: null, t0: 0, t1: null };
function fmtTime(ms) {
  const s = Math.round(ms / 1000);
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
}
function showTaskTimer() {
  if (!timer.task) { $('task-id').textContent = 'Task time --:--'; return; }
  const ms = (timer.t1 ?? Date.now()) - timer.t0;
  $('task-id').textContent = `Task time ${fmtTime(ms)}  (task ${timer.task})`;
}
function updateTaskTimer(st) {
  if (!st.task_id) { timer.task = null; showTaskTimer(); return; }
  if (st.task_id !== timer.task) {
    timer.task = st.task_id; timer.t0 = Date.now(); timer.t1 = null;
    timer.late = END_STATES.has(st.state);   // page opened after the task had already ended
  }
  if (END_STATES.has(st.state) && timer.t1 === null) {
    timer.t1 = Date.now();
    if (!timer.late) log('info', `Task time: ${fmtTime(timer.t1 - timer.t0)} (${st.state})`);
  }
  showTaskTimer();
}
setInterval(() => { if (timer.task && timer.t1 === null) showTaskTimer(); }, 1000);

// ------------------------------------------------------------------ handlers
function onState(st) {
  const prev = ui.state;
  if (!prev || prev.task_id !== st.task_id) ui.failCode = null;
  ui.state = st;
  $('state-label').textContent = st.state;
  updateTaskTimer(st);
  $('progress-bar').style.width = `${Math.round((st.progress || 0) * 100)}%`;
  $('progress-bar').className = 'progress-bar' + (st.state === 'COMPLETED' ? ' done' :
    ['FAILED', 'TASK_INVALID'].includes(st.state) ? ' failed' :
    ['CANCELLED', 'WAITING_FOR_USER'].includes(st.state) ? ' stopped' : '');
  $('cancel-btn').disabled = !ACTIVE_STATES.has(st.state);
  if (!prev || prev.state !== st.state || prev.task_id !== st.task_id) {
    if (st.state !== 'IDLE') log('info', `${st.state}: ${st.message || ''}`);
    const lvl = st.state === 'COMPLETED' ? 'success' :
      ['FAILED', 'TASK_INVALID'].includes(st.state) ? 'error' :
      ['WAITING_FOR_USER', 'CANCELLED'].includes(st.state) ? 'warning' : 'info';
    banner(lvl, st.message || st.state);
  }
  renderVerification(st);
  try { Voice.onState(st); } catch (e) { /* voice must never break the page */ }
  renderChoices(st);
  renderIndicators();
}
// clarification: when the robot asks which destination, show one button per candidate
function renderChoices(st) {
  const box = $('choices');
  const v = st.verification || {};
  const ch = (st.state === 'WAITING_FOR_USER' && (((v.object || {}).choices || []).length
    ? v.object.choices : (v.destination || {}).choices)) || [];
  box.hidden = ch.length === 0;
  if (box.dataset.task === st.task_id && box.children.length === ch.length && ch.length) return;
  box.dataset.task = st.task_id || '';
  box.innerHTML = '';
  for (const c of ch) {
    const b = document.createElement('button');
    b.type = 'button';
    b.className = 'btn choice';
    b.dataset.choice = c.id;
    b.textContent = c.id.startsWith('search:') ? c.label : `${c.label} (${c.x.toFixed(1)}, ${c.y.toFixed(1)})`;
    b.addEventListener('click', async () => {
      for (const x of box.querySelectorAll('button')) x.disabled = true;
      try {
        const r = await post('/api/choose', { task_id: st.task_id, choice_id: c.id, source: 'button' });
        log(r.accepted ? 'info' : 'warning', r.message);
        if (!r.accepted) { toast('warning', r.message); for (const x of box.querySelectorAll('button')) x.disabled = false; }
      } catch (err) { log('error', `Choice failed: ${err.message}`); }
    });
    box.append(b);
  }
}
function onNotification(n) {
  if (ui.state && n.task_id && n.task_id !== ui.state.task_id) return;
  if (CODE_INDICATOR[n.code]) ui.failCode = n.code;
  if (n.code && n.code.startsWith('NAVIGATION') && n.level === 'error') ui.failCode = 'NAVIGATION_FAILED';
  log(n.level, n.text);
  toast(n.level, n.text);
  if (n.speak) speak(n.text);
  renderIndicators();
}
function renderVerification(st) {
  const v = st.verification || {};
  const set = (dot, el, cls, text) => { $(dot).className = `dot ${cls}`; $(el).textContent = text; };
  const o = v.object;
  const d = v.destination;
  if (st.state === 'VERIFYING_OBJECT') set('obj-dot', 'obj-text', 'pending', 'Checking...');
  else if (o) set('obj-dot', 'obj-text', o.status === 'FOUND' ? 'ok' : o.state === 'WAITING_FOR_USER' ? 'warn' : 'bad',
    o.status === 'FOUND' ? `Available (${o.id})` : `${o.status}: ${o.message}`);
  else set('obj-dot', 'obj-text', '', 'Not checked');
  if (st.state === 'VERIFYING_DESTINATION') set('dest-dot', 'dest-text', 'pending', 'Checking...');
  else if (d) set('dest-dot', 'dest-text', d.status === 'FOUND' ? 'ok' : d.state === 'WAITING_FOR_USER' ? 'warn' : 'bad',
    d.status === 'FOUND' ? `Available (${d.id})` : `${d.status}: ${d.message}`);
  else set('dest-dot', 'dest-text', '', 'Not checked');
  if (v.final) set('final-dot', 'final-text', 'ok',
    `Verified ${v.final.color} ${v.final.type} at (${v.final.x.toFixed(2)}, ${v.final.y.toFixed(2)})`);
  else if (st.state === 'PLACING') set('final-dot', 'final-text', 'pending', 'Placing...');
  else if (st.state === 'FAILED' && ui.failCode === 'VERIFICATION_FAILED') set('final-dot', 'final-text', 'bad', 'Not verified');
  else set('final-dot', 'final-text', '', 'Not checked');
}
function onSafety(s) {
  $('cm-state').textContent = s.collision_monitor || '-';
  $('loc-state').textContent = `${s.localization}${s.match != null && s.match >= 0 ? ` (map match ${s.match})` : ''}`;
  ui.avoiding = /stop|slowdown/.test(s.collision_monitor || '');
  renderIndicators();
}
function onNavigation(n) {
  $('nav-phase').textContent = n.phase;
  $('nav-dist').textContent = Number.isFinite(n.distance_remaining) ? `${n.distance_remaining} m` : '-';
  $('nav-rec').textContent = n.recoveries;
  if (n.recoveries > 0 || n.phase === 'RECOVERING') ui.avoiding = true;
  renderIndicators();
}
function onManipulation(m) {
  $('manip-phase').textContent = `${m.action}: ${m.phase}${m.attempt ? ` (attempt ${m.attempt})` : ''}`;
}
function onPerception(p) {
  const rows = [];
  for (const o of p.objects || []) {
    rows.push(`<tr><td><span class="swatch" style="background:${COLORS[o.color] || '#888'}"></span>${o.color} ${o.type}</td>` +
      `<td>(${o.position[0].toFixed(2)}, ${o.position[1].toFixed(2)})</td><td>${o.n_observations}</td></tr>`);
  }
  for (const s of p.surfaces || []) {
    rows.push(`<tr><td><span class="swatch" style="background:${s.type === 'placement_area' ? COLORS.yellow : '#a16207'}"></span>` +
      `${s.type.replace('_', ' ')}</td><td>(${s.center[0].toFixed(2)}, ${s.center[1].toFixed(2)})</td><td>${s.n_observations}</td></tr>`);
  }
  $('perc-body').innerHTML = rows.length ? rows.join('') : '<tr><td colspan="3" class="muted">Nothing yet</td></tr>';
}
function onSurvey(s) {
  $('survey-msg').textContent = s.message || '';
  $('survey-btn').disabled = !!s.running;
  if (s.message && !s.running) log(s.success ? 'success' : 'warning', `Survey: ${s.message}`);
}

// ------------------------------------------------------------------ connection
function connect() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onopen = () => { $('conn').className = 'conn conn-on'; $('conn').textContent = 'Connected'; };
  ws.onclose = () => {
    $('conn').className = 'conn conn-off'; $('conn').textContent = 'Disconnected';
    setTimeout(connect, 2000);
  };
  ws.onmessage = (ev) => {
    const { type, data } = JSON.parse(ev.data);
    ({ state: onState, notification: onNotification, safety: onSafety, navigation: onNavigation,
      manipulation: onManipulation, perception: onPerception, survey: onSurvey }[type] || (() => {}))(data);
  };
}

async function post(url, body) {
  const r = await fetch(url, { method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: body ? JSON.stringify(body) : undefined });
  const j = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(j.detail || `HTTP ${r.status}`);
  return j;
}

$('cmd-form').addEventListener('submit', async (e) => {
  e.preventDefault();
  const text = $('cmd-input').value.trim();
  if (!text) return;
  // a user gesture: unlock speech synthesis for later notifications
  if ('speechSynthesis' in window) window.speechSynthesis.resume();
  $('send-btn').disabled = true;
  try {
    const r = await post('/api/command', { text });
    log(r.accepted ? 'info' : 'warning', r.accepted ? `Command sent: "${text}"` : r.message);
    if (!r.accepted) toast('warning', r.message);
  } catch (err) {
    log('error', `Command failed: ${err.message}`); toast('error', `Command failed: ${err.message}`);
  } finally { $('send-btn').disabled = false; }
});
$('cancel-btn').addEventListener('click', async () => {
  try { const r = await post('/api/cancel', { source: 'page cancel button' }); log('warning', r.message); } catch (err) { log('error', err.message); }
});
$('survey-btn').addEventListener('click', async () => {
  try { const r = await post('/api/survey'); log('info', r.message); } catch (err) { log('error', err.message); }
});

// ------------------------------------------------------------------ voice input (input only)
// Recognised text only fills the command box; sending always goes through the same form submit
// (-> POST /api/command) as typed commands, so language understanding, verification and safety
// checks are identical. Auto-send (off by default) just clicks Send for the user.
const VOICE_ERRORS = {
  'not-allowed': 'Microphone access was denied. Allow the microphone for this page, or type your command.',
  'service-not-allowed': 'Speech recognition is blocked in this browser. Type your command instead.',
  'no-speech': 'No speech was heard. Press Mic and try again, or type your command.',
  'audio-capture': 'No microphone was found. Type your command instead.',
  'network': 'The speech recognition service could not be reached (Chrome/Edge use an online service). Type your command instead.',
  'language-not-supported': 'The speech language is not supported by this browser. Type your command instead.',
};
const voice = { rec: null, listening: false, gotFinal: false, errored: false };
const SRClass = () => window.SpeechRecognition || window.webkitSpeechRecognition;
function voiceMsg(text, isError) {
  $('voice-msg').textContent = text || '';
  $('voice-msg').className = 'voice-msg' + (isError ? ' error' : '');
}
function setListening(on) {
  voice.listening = on;
  $('listening').hidden = !on;
  $('mic-btn').classList.toggle('active', on);
  $('mic-btn').setAttribute('aria-pressed', String(on));
  $('mic-btn').textContent = on ? 'Stop' : 'Mic';
}
function setupVoice() {
  if (!SRClass()) {
    $('mic-btn').disabled = true;
    voiceMsg('Voice input is not supported in this browser. Type your command instead.', false);
  }
}
$('mic-btn').addEventListener('click', () => {
  if (!SRClass()) { setupVoice(); return; }
  try { Voice.micClick(); } catch (err) { voiceMsg(`Voice error: ${err.message}. Use the buttons.`, true); }
});
Voice.init({
  post, log, toast,
  speak: (text) => speak(text),
  state: () => ui.state,
  setInput: (text) => { $('cmd-input').value = text; },
  submit: (text) => { $('cmd-input').value = text; $('cmd-form').requestSubmit(); },
});

// ------------------------------------------------------------------ camera panel (display only)
const cam = { on: false, poll: null };
function camStatus(text) { $('cam-status').textContent = text; }
function startStream() { $('cam-img').src = `/api/camera.mjpg?t=${Date.now()}`; }
function stopStream() { $('cam-img').removeAttribute('src'); }
function setCamera(on) {
  cam.on = on;
  $('cam-btn').textContent = on ? 'Hide camera' : 'Show camera';
  $('cam-btn').setAttribute('aria-pressed', String(on));
  $('cam-img').hidden = !on;
  $('cam-placeholder').hidden = on;
  if (on) {
    startStream();
    camStatus('Waiting for camera images...');
    cam.poll = setInterval(async () => {
      try {
        const st = await (await fetch('/api/camera/status')).json();
        camStatus(st.last_frame_age_s == null ? 'Waiting for camera images...'
          : `${st.size[0]}x${st.size[1]}, up to ${st.max_fps} fps, last frame ${st.last_frame_age_s}s ago`);
      } catch (err) { camStatus('Camera status unavailable'); }
    }, 2000);
  } else {
    stopStream(); clearInterval(cam.poll); camStatus('');
  }
}
$('cam-btn').addEventListener('click', () => setCamera(!cam.on));
$('cam-img').addEventListener('error', () => { if (cam.on) camStatus('Camera stream unavailable (the robot keeps working).'); });
document.addEventListener('visibilitychange', () => {   // stream only while the page is visible
  if (!cam.on) return;
  if (document.hidden) stopStream(); else startStream();
});

// ------------------------------------------------------------------ 3D view (display only)
$('gz-btn').addEventListener('click', async () => {
  $('gz-btn').disabled = true;
  try {
    const r = await post('/api/gazebo/open');
    const lvl = r.status === 'error' ? 'error' : 'info';
    log(lvl, r.message); toast(lvl, r.message);
  } catch (err) { log('error', `3D view: ${err.message}`); toast('error', `3D view: ${err.message}`); }
  finally { $('gz-btn').disabled = false; }
});

buildIndicators();
renderIndicators();
showTaskTimer();
setupVoice();
connect();
