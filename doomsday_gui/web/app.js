// Main frontend controller for MCT443s AMR — Avengers: Doomsday 3D Command Center.
import { DoomsdayScene } from './scene.js';
import { ROSTER } from './characters.js';

const KEY = window.__DOOMSDAY_KEY__ || '';
const $ = id => document.getElementById(id);

// ================= WEB AUDIO API: DOCTOR DOOM LASER + THRONE FANFARE =================
class DoomAudio {
  constructor() {
    this.enabled = true;
    this.ctx = null;
    // Unlock Web Audio reliably on first user interaction across all runs
    const unlock = () => {
      const c = this._ensure();
      if (c && c.state === 'suspended') c.resume().catch(() => {});
    };
    window.addEventListener('pointerdown', unlock, { passive: true });
    window.addEventListener('keydown', unlock, { passive: true });
  }
  _ensure() {
    if (!this.ctx) {
      const AC = window.AudioContext || window.webkitAudioContext;
      if (AC) this.ctx = new AC();
    }
    return this.ctx;
  }
  async _readyCtx() {
    if (!this.enabled) return null;
    const ctx = this._ensure();
    if (!ctx) return null;
    if (ctx.state === 'suspended') {
      try { await ctx.resume(); } catch { return null; }
    }
    return ctx;
  }
  async playLaserKill() {
    const ctx = await this._readyCtx();
    if (!ctx) return;
    const t0 = ctx.currentTime + 0.01;

    // 1. Arcane plasma beam zap (sawtooth frequency sweep)
    const osc = ctx.createOscillator();
    const gain = ctx.createGain();
    osc.type = 'sawtooth';
    osc.frequency.setValueAtTime(1180, t0);
    osc.frequency.exponentialRampToValueAtTime(145, t0 + 0.42);
    gain.gain.setValueAtTime(0.001, t0);
    gain.gain.linearRampToValueAtTime(0.24, t0 + 0.025);
    gain.gain.exponentialRampToValueAtTime(0.001, t0 + 0.48);

    const filter = ctx.createBiquadFilter();
    filter.type = 'bandpass';
    filter.frequency.setValueAtTime(1600, t0);
    filter.frequency.exponentialRampToValueAtTime(280, t0 + 0.45);
    filter.Q.value = 2.4;

    osc.connect(filter);
    filter.connect(gain);
    gain.connect(ctx.destination);
    osc.start(t0);
    osc.stop(t0 + 0.50);

    // 2. Sub-bass impact shockwave thump
    const sub = ctx.createOscillator();
    const sGain = ctx.createGain();
    sub.type = 'sine';
    sub.frequency.setValueAtTime(135, t0 + 0.05);
    sub.frequency.exponentialRampToValueAtTime(34, t0 + 0.42);
    sGain.gain.setValueAtTime(0.001, t0 + 0.05);
    sGain.gain.linearRampToValueAtTime(0.34, t0 + 0.07);
    sGain.gain.exponentialRampToValueAtTime(0.001, t0 + 0.45);
    sub.connect(sGain);
    sGain.connect(ctx.destination);
    sub.start(t0 + 0.05);
    sub.stop(t0 + 0.48);

    // 3. Disintegration crackle noise burst
    const len = Math.floor(ctx.sampleRate * 0.35);
    const buf = ctx.createBuffer(1, len, ctx.sampleRate);
    const data = buf.getChannelData(0);
    for (let i = 0; i < len; i++) data[i] = (Math.random() * 2 - 1) * Math.exp(-i / (len * 0.35));
    const noise = ctx.createBufferSource();
    noise.buffer = buf;
    const nFilt = ctx.createBiquadFilter();
    nFilt.type = 'highpass';
    nFilt.frequency.value = 900;
    const nGain = ctx.createGain();
    nGain.gain.setValueAtTime(0.15, t0 + 0.04);
    nGain.gain.exponentialRampToValueAtTime(0.001, t0 + 0.38);
    noise.connect(nFilt);
    nFilt.connect(nGain);
    nGain.connect(ctx.destination);
    noise.start(t0 + 0.04);
  }
  async playThroneFanfare() {
    // Deep ominous Latverian brass/organ chord (D minor / power fifths) when Doom takes his throne!
    const ctx = await this._readyCtx();
    if (!ctx) return;
    const t0 = ctx.currentTime + 0.02;
    const notes = [73.42, 110.0, 146.83, 174.61, 220.0]; // D2, A2, D3, F3, A3
    const filt = ctx.createBiquadFilter();
    filt.type = 'lowpass';
    filt.frequency.setValueAtTime(220, t0);
    filt.frequency.exponentialRampToValueAtTime(1150, t0 + 0.7);
    filt.frequency.exponentialRampToValueAtTime(380, t0 + 2.4);
    filt.connect(ctx.destination);

    notes.forEach((freq, idx) => {
      const osc = ctx.createOscillator();
      const g = ctx.createGain();
      osc.type = idx < 2 ? 'sawtooth' : 'triangle';
      osc.frequency.setValueAtTime(freq, t0);
      g.gain.setValueAtTime(0.001, t0);
      g.gain.linearRampToValueAtTime(idx < 2 ? 0.09 : 0.06, t0 + 0.35);
      g.gain.exponentialRampToValueAtTime(0.001, t0 + 2.5);
      osc.connect(g);
      g.connect(filt);
      osc.start(t0);
      osc.stop(t0 + 2.55);
    });
  }
}

const sfx = new DoomAudio();
let connState = { demo: false, connected: false };
let lastTwin = null;
let allLogs = [];
let killBannerTimer = null;
let rosterIndex = 0;

// ================= API HELPER =================
async function post(url, body = {}) {
  const res = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json', 'X-Key': KEY },
    body: JSON.stringify(body),
  });
  return res.json().catch(() => ({ ok: false, error: 'Invalid server response' }));
}

// ================= POPULATE AVENGERS ROSTER PICKERS =================
function initRosterPickers() {
  for (const selId of ['sel-hero1', 'sel-hero2']) {
    const sel = $(selId);
    sel.innerHTML = '';
    for (const h of ROSTER) {
      const opt = document.createElement('option');
      opt.value = h.id;
      opt.textContent = `${h.name} (${h.subtitle})`;
      sel.appendChild(opt);
    }
  }
  $('sel-hero1').value = 'thor';
  $('sel-hero2').value = 'cap';
}
initRosterPickers();

// ================= 3D SCENE, KILL CALLOUT & THRONE VICTORY =================
function showKillCallout({ hero }) {
  sfx.playLaserKill();
  $('kb-hero').textContent = `${hero.name} ELIMINATED!`;
  $('kb-quip').textContent = hero.quip;
  $('kill-banner').hidden = false;
  clearTimeout(killBannerTimer);
  killBannerTimer = setTimeout(() => { $('kill-banner').hidden = true; }, 2600);
}

function showThroneVictory() {
  sfx.playThroneFanfare();
  $('kb-hero').textContent = 'ALL HAIL DOCTOR DOOM!';
  $('kb-quip').textContent = 'DESTINATION CONQUERED · THRONE CLAIMED';
  $('kill-banner').hidden = false;
  clearTimeout(killBannerTimer);
  killBannerTimer = setTimeout(() => { $('kill-banner').hidden = true; }, 4500);
}

const scene = new DoomsdayScene($('view'), showKillCallout, showThroneVictory);
scene.setHeroRoster($('sel-hero1').value, $('sel-hero2').value);

let prevFrame = performance.now();
function animLoop(now) {
  const dt = Math.min(0.08, (now - prevFrame) / 1000);
  prevFrame = now;
  scene.frame(dt, now / 1000);
  requestAnimationFrame(animLoop);
}
requestAnimationFrame(animLoop);
window.addEventListener('resize', () => { scene.resize(); drawRuler(); });

// ================= DISTANCE MEASURING RULER =================
const rulerCanvas = $('ruler');
const rCtx = rulerCanvas.getContext('2d');

function drawRuler() {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = rulerCanvas.clientWidth || 800;
  const h = rulerCanvas.clientHeight || 62;
  if (rulerCanvas.width !== Math.round(w * dpr) || rulerCanvas.height !== Math.round(h * dpr)) {
    rulerCanvas.width = Math.round(w * dpr);
    rulerCanvas.height = Math.round(h * dpr);
  }
  rCtx.save();
  rCtx.scale(dpr, dpr);

  const doom = document.body.classList.contains('doomsday');
  rCtx.fillStyle = doom ? '#0a120e' : '#f7f9f9';
  rCtx.fillRect(0, 0, w, h);

  const padL = 24, padR = 24;
  const usable = Math.max(60, w - padL - padR);
  const goal = lastTwin?.goal || 10.02;
  const xPos = Math.max(0, Math.min(goal, lastTwin?.x || 0));
  const toPx = m => padL + (m / goal) * usable;

  // Base progress track
  rCtx.fillStyle = doom ? '#13241c' : '#dde3e7';
  rCtx.fillRect(padL, 28, usable, 12);

  // Filled progress
  const pxCur = toPx(xPos);
  const grad = rCtx.createLinearGradient(padL, 0, pxCur, 0);
  if (doom) {
    grad.addColorStop(0, '#137a45');
    grad.addColorStop(1, '#38ff9c');
  } else {
    grad.addColorStop(0, '#1c5fb0');
    grad.addColorStop(1, '#4d94e8');
  }
  rCtx.fillStyle = grad;
  rCtx.fillRect(padL, 28, Math.max(0, pxCur - padL), 12);

  // Meter ticks
  rCtx.font = '600 11px "JetBrains Mono", monospace';
  rCtx.textAlign = 'center';
  for (let m = 0; m <= Math.ceil(goal); m++) {
    if (m > goal + 0.1) continue;
    const px = toPx(Math.min(m, goal));
    rCtx.strokeStyle = doom ? '#2c5440' : '#96a2aa';
    rCtx.lineWidth = m % 2 === 0 ? 1.5 : 1;
    rCtx.beginPath();
    rCtx.moveTo(px, 24);
    rCtx.lineTo(px, 44);
    rCtx.stroke();
    if (m % 2 === 0 || m === Math.floor(goal)) {
      rCtx.fillStyle = doom ? '#84a895' : '#56616a';
      rCtx.fillText(`${m}m`, px, 56);
    }
  }

  // Obstacle markers along ruler
  const obs = lastTwin?.obstacles || [];
  obs.forEach((o, i) => {
    const px = toPx(Math.min(goal, o.x));
    const dead = o.status === 'vaporized';
    rCtx.fillStyle = dead ? '#38ff9c' : '#ff4754';
    rCtx.beginPath();
    rCtx.arc(px, 16, 5.5, 0, Math.PI * 2);
    rCtx.fill();
    rCtx.fillStyle = doom ? '#d8f5e5' : '#1b1f23';
    rCtx.font = '700 10px Barlow, sans-serif';
    rCtx.fillText(dead ? '⚡' : `H${i + 1}`, px, 10);
  });

  // Robot cursor marker
  rCtx.fillStyle = doom ? '#e8bd4a' : '#1b1f23';
  rCtx.beginPath();
  rCtx.moveTo(pxCur, 24);
  rCtx.lineTo(pxCur - 6, 14);
  rCtx.lineTo(pxCur + 6, 14);
  rCtx.closePath();
  rCtx.fill();

  rCtx.restore();
}

// ================= FORM CONFIG HELPER =================
function readRaceConfig() {
  const task = Number(document.querySelector('input[name="task"]:checked')?.value || 2);
  return {
    task,
    mode: $('sel-mode').value,
    active_lane: Number($('sel-lane').value),
    v_cruise: Number($('inp-vcruise').value),
    v_switch: Number($('inp-vswitch').value),
    target_distance_m: Number($('inp-dist').value),
    obstacle_detect_dist_m: Number($('inp-det').value),
    obstacle_clear_dist_m: Number($('inp-clr').value),
    record_csv: $('chk-csv').checked,
    live_video: $('chk-video').checked,
  };
}

function applyPreset(name) {
  document.querySelectorAll('.preset-btn').forEach(b => b.classList.toggle('active', b.dataset.preset === name));
  const isT2 = name.startsWith('t2');
  const isFast = name.endsWith('fast');
  document.querySelector(`input[name="task"][value="${isT2 ? 2 : 1}"]`).checked = true;
  $('sel-mode').value = isFast ? 'fast' : 'safe';
  $('inp-vcruise').value = isFast ? '0.80' : '0.55';
  $('inp-vswitch').value = isFast ? '0.65' : '0.36';
  $('sel-lane').value = isT2 ? '0' : '1';
  $('inp-dist').value = '10.02';
  $('inp-det').value = isT2 ? '1.20' : '0.60';
  $('inp-clr').value = isT2 ? '1.40' : '0.80';
  post('/api/config', readRaceConfig());
}

// ================= RENDER UI STATE =================
function updateConnection(c) {
  connState = c;
  const dot = $('conn-dot');
  dot.className = 'dot ' + (c.demo ? 'demo' : c.connected ? 'online' : 'offline');
  $('conn-label').textContent = c.label || (c.connected ? 'Connected' : 'Offline');
  if (c.pi_host && document.activeElement !== $('inp-host')) $('inp-host').value = c.pi_host;
  if (c.pi_ws && document.activeElement !== $('inp-ws')) $('inp-ws').value = c.pi_ws;
  $('conn-fields').hidden = !!c.demo;
  $('btn-connect').textContent = c.demo ? 'Demo Active' : (c.connected ? 'Disconnect' : 'Connect Pi');
  $('btn-connect').disabled = !!c.demo;
}

function updateTwin(t) {
  lastTwin = t;
  scene.update(t);
  drawRuler();

  // Status banner
  const says = $('says');
  const bad = t.estop || t.state === 'EMERGENCY_STOP';
  says.classList.toggle('bad', bad);

  const stateTitle = {
    IDLE: 'READY · LATVERIAN CITADEL',
    SAFE_STOP: 'ALIGNING / AUTO-DETECTING LANE',
    CAMERA_CHECK: 'PRE-RUN CAMERA CHECK (MOTORS OFF)',
    LANE_FOLLOW: t.task === 2 ? 'CRUISING · HUNTING AVENGERS' : 'CRUISING · SINGLE LANE TRACKING',
    SWITCH_INITIATE: '⚡ TARGET LOCKED · FIRING DOOM LASER!',
    SWITCH_TRANSITION: '⚡ EVADING & VAPORIZING OBSTACLE!',
    LANE_SETTLE: 'SETTLING IN TARGET LANE',
    FINISH_COAST: 'APPROACHING DOOMSDAY FINISH',
    FINISHED: 'MISSION COMPLETE · DOOM PREVAILS!',
    EMERGENCY_STOP: '🛑 EMERGENCY STOP LATCHED',
    MANUAL_IDLE: 'MANUAL BRIDGE ONLINE (DISARMED)',
    MANUAL_ARMED: 'MANUAL DRIVE ARMED (W/A/S/D)',
  }[t.state] || t.state;
  $('now').textContent = stateTitle;

  const laneTxt = t.active_lane === 1 ? 'RIGHT (+1)' : t.active_lane === -1 ? 'LEFT (-1)' : 'AUTO (0)';
  $('why').textContent = t.proc_kind === 'manual'
    ? `Pose (${t.x.toFixed(2)}, ${t.y.toFixed(2)}) m · θ ${(t.th * 180 / Math.PI).toFixed(0)}° · Go-To: ${t.goto_status}`
    : `Task ${t.task} · ${t.mode.toUpperCase()} · Lane ${laneTxt} · Conf ${Math.round((t.conf || 0) * 100)}%`;

  // Telemetry HUD
  $('m-time').textContent = `${(t.elapsed_s || 0).toFixed(2)} s`;
  $('m-dist').textContent = `${(t.x || 0).toFixed(2)} / ${(t.goal || 10.02).toFixed(2)} m`;
  $('m-vel').textContent = `${(t.v || 0).toFixed(2)} m/s · ${(t.w || 0) >= 0 ? '+' : ''}${(t.w || 0).toFixed(2)}`;
  $('m-lane').textContent = laneTxt;
  $('m-ey').textContent = `${(t.e_y * 100) >= 0 ? '+' : ''}${(t.e_y * 100).toFixed(1)} / ${(t.ey_rmse_cm || 0).toFixed(1)} cm`;
  $('m-tof').textContent = t.tof_m !== null && t.tof_m !== undefined ? `${t.tof_m.toFixed(2)} m` : 'Clear';
  $('m-kills').textContent = String(t.switches || 0);

  // Controls sync
  const isRace = t.running && t.proc_kind === 'race';
  const isCam = t.running && t.proc_kind === 'camera';
  const isManual = t.running && t.proc_kind === 'manual';

  $('btn-launch').hidden = isRace;
  $('btn-stop').hidden = !isRace;
  $('btn-camera').textContent = isCam ? '■ Stop Camera Preview' : '📷 Pre-Run Camera Check (Motors OFF)';
  $('btn-bridge').textContent = isManual ? '■ Stop Manual Bridge' : 'Start Manual Bridge';
  $('btn-release-estop').hidden = !t.estop;
  $('goto-status').textContent = t.goto_status || 'Idle';

  if ($('chk-arm').checked !== !!t.manual_armed) {
    $('chk-arm').checked = !!t.manual_armed;
  }
  if (isCam || (isRace && $('chk-video').checked)) {
    $('bev-pip').hidden = false;
  }
}

function appendLogs(entries) {
  const box = $('lines');
  const nearBottom = box.scrollHeight - box.scrollTop - box.clientHeight < 48;
  for (const e of entries) {
    allLogs.push(e);
    const d = document.createElement('div');
    d.className = e.lvl || 'info';
    d.innerHTML = `<i>${e.ts}</i>${escapeHtml(e.text)}`;
    box.appendChild(d);
  }
  while (box.childElementCount > 450) box.removeChild(box.firstChild);
  if (nearBottom) box.scrollTop = box.scrollHeight;
}

function escapeHtml(s) {
  return String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
}

function renderScorecard(rows) {
  $('score-count').textContent = String(rows.length);
  const tb = $('score-tbody');
  tb.innerHTML = '';
  for (const r of rows) {
    const tr = document.createElement('tr');
    const pass = r.outcome === 'FINISHED';
    tr.innerHTML = `
      <td>${r.run_no}</td>
      <td>${r.at}</td>
      <td>Task ${r.task}</td>
      <td>${String(r.mode).toUpperCase()}</td>
      <td class="${pass ? 'pass' : 'fail'}">${r.outcome}</td>
      <td>${r.time_s.toFixed(2)} s</td>
      <td>${r.dist_m.toFixed(2)} m</td>
      <td>${r.ey_rmse_cm.toFixed(2)} cm</td>
      <td>${r.max_ey_cm.toFixed(2)} cm</td>
      <td>${r.switches}</td>
      <td>${r.min_tof_m != null ? r.min_tof_m.toFixed(3) + ' m' : '—'}</td>
    `;
    tb.appendChild(tr);
  }
}

// ================= SSE STREAM =================
const es = new EventSource(`/events?key=${encodeURIComponent(KEY)}`);
es.addEventListener('init', e => {
  const d = JSON.parse(e.data);
  updateConnection(d.connection);
  updateTwin(d.twin);
  $('lines').innerHTML = '';
  allLogs = [];
  appendLogs(d.logs || []);
  renderScorecard(d.scorecard || []);
});
es.addEventListener('connection', e => updateConnection(JSON.parse(e.data)));
es.addEventListener('twin', e => updateTwin(JSON.parse(e.data)));
es.addEventListener('log', e => appendLogs(JSON.parse(e.data)));
es.addEventListener('scorecard', e => renderScorecard(JSON.parse(e.data)));
es.addEventListener('frame', e => {
  const d = JSON.parse(e.data);
  if (d.jpg) {
    $('bev-pip').hidden = false;
    $('bev-img').src = 'data:image/jpeg;base64,' + d.jpg;
  }
});

// ================= EVENT WIRING =================
// Themes
document.querySelectorAll('#themes button').forEach(btn => {
  btn.addEventListener('click', () => {
    const name = btn.dataset.theme;
    document.body.className = name;
    document.documentElement.className = name;
    document.querySelectorAll('#themes button').forEach(b => b.setAttribute('aria-pressed', String(b === btn)));
    scene.setTheme(name);
    drawRuler();
  });
});

// SFX Toggle
$('btn-sfx').addEventListener('click', () => {
  sfx.enabled = !sfx.enabled;
  $('btn-sfx').setAttribute('aria-pressed', String(sfx.enabled));
  $('btn-sfx').textContent = sfx.enabled ? '🔊 SFX' : '🔇 Mute';
});

// Camera Views
document.querySelectorAll('#views button').forEach(btn => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('#views button').forEach(b => b.setAttribute('aria-pressed', String(b === btn)));
    scene.setView(btn.dataset.view);
  });
});

// Rail Tabs
document.querySelectorAll('.tab-btn').forEach(btn => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.tab-btn').forEach(b => b.classList.toggle('active', b === btn));
    document.querySelectorAll('.tab-panel').forEach(p => p.classList.toggle('active', p.id === `panel-${btn.dataset.tab}`));
  });
});

// Bottom Dock Tabs
document.querySelectorAll('.dock-tab').forEach(btn => {
  btn.addEventListener('click', () => {
    const t = btn.dataset.dock;
    document.querySelectorAll('.dock-tab').forEach(b => b.classList.toggle('active', b === btn));
    $('dock-term').classList.toggle('active', t === 'term');
    $('dock-score').classList.toggle('active', t === 'score');
    $('term-tools').hidden = t !== 'term';
    $('score-tools').hidden = t !== 'score';
  });
});

// Presets & Config live sync (matches run_gui.py auto-updating ToF Det/Clr & lane on Task change)
document.querySelectorAll('.preset-btn').forEach(btn => btn.addEventListener('click', () => applyPreset(btn.dataset.preset)));
document.querySelectorAll('input[name="task"], #sel-mode, #sel-lane, #inp-dist').forEach(el => {
  el.addEventListener('change', () => {
    if (el.name === 'task') {
      const isT2 = Number(el.value) === 2;
      $('inp-det').value = isT2 ? '1.20' : '0.60';
      $('inp-clr').value = isT2 ? '1.40' : '0.80';
      $('sel-lane').value = isT2 ? '0' : '1';
    }
    if (el.id === 'sel-mode') {
      const fast = el.value === 'fast';
      $('inp-vcruise').value = fast ? '0.80' : '0.55';
      $('inp-vswitch').value = fast ? '0.65' : '0.36';
    }
    post('/api/config', readRaceConfig());
  });
});

// Avengers Hero Roster
function syncHeroes() {
  scene.setHeroRoster($('sel-hero1').value, $('sel-hero2').value);
}
$('sel-hero1').addEventListener('change', syncHeroes);
$('sel-hero2').addEventListener('change', syncHeroes);
$('btn-shuffle').addEventListener('click', () => {
  rosterIndex = (rosterIndex + 1) % ROSTER.length;
  $('sel-hero1').value = ROSTER[rosterIndex].id;
  $('sel-hero2').value = ROSTER[(rosterIndex + 1) % ROSTER.length].id;
  syncHeroes();
});
$('btn-test-laser').addEventListener('click', () => {
  const alive = (lastTwin?.obstacles || []).find(o => o.status === 'alive');
  post('/api/fire_laser', alive ? { target_id: alive.id } : {});
});
$('btn-test-throne').addEventListener('click', () => {
  scene.startThroneCutscene(true);
});

// Connection actions
$('btn-connect').addEventListener('click', async () => {
  if (connState.connected) {
    await post('/api/disconnect');
  } else {
    $('btn-connect').disabled = true;
    $('btn-connect').textContent = 'Connecting...';
    await post('/api/connect', { pi_host: $('inp-host').value, pi_ws: $('inp-ws').value });
    $('btn-connect').disabled = false;
  }
});
$('btn-test-ssh').addEventListener('click', () => post('/api/test_ssh', { pi_host: $('inp-host').value }));
$('btn-cleanup').addEventListener('click', () => post('/api/cleanup'));

// Mission actions
function logGuiWarn(msg) {
  const ts = new Date().toTimeString().slice(0, 8);
  appendLogs([{ ts, lvl: 'warn', text: `[GUI] ${msg}` }]);
}

$('btn-launch').addEventListener('click', async () => {
  sfx._readyCtx();
  scene.remountDoom();
  scene.setView(scene.view);
  const r = await post('/api/start_race', readRaceConfig());
  if (r && r.ok === false && r.error) logGuiWarn(r.error);
});
$('btn-stop').addEventListener('click', () => post('/api/stop'));
$('btn-camera').addEventListener('click', async () => {
  if (lastTwin?.running && lastTwin?.proc_kind === 'camera') {
    $('bev-pip').hidden = true;
    post('/api/stop');
  } else {
    const r = await post('/api/start_camera', readRaceConfig());
    if (r && r.ok === false && r.error) logGuiWarn(r.error);
  }
});
$('chk-video').addEventListener('change', () => {
  const on = $('chk-video').checked;
  if (!on) $('bev-pip').hidden = true;
  post('/api/video', { enabled: on });
});
$('btn-close-pip').addEventListener('click', () => {
  $('bev-pip').hidden = true;
  $('chk-video').checked = false;
  post('/api/video', { enabled: false });
});

// Global E-STOP
$('btn-estop').addEventListener('click', () => post('/api/estop', { active: true }));
$('btn-release-estop').addEventListener('click', () => post('/api/estop', { active: false }));

// Manual Drive & Go-To Pose
$('btn-bridge').addEventListener('click', async () => {
  if (lastTwin?.running && lastTwin?.proc_kind === 'manual') {
    post('/api/stop');
  } else {
    const r = await post('/api/start_manual', { tof_guard_m: Number($('gt-tof').value) });
    if (r && r.ok === false && r.error) logGuiWarn(r.error);
  }
});
$('btn-zero').addEventListener('click', () => post('/api/zero_origin'));
$('chk-arm').addEventListener('change', async () => {
  const armed = $('chk-arm').checked;
  $('chk-arm').blur(); // release focus so W/A/S/D and Arrow keys work immediately!
  if (!armed) {
    activeDpadDir = null;
    heldKeys.clear();
  }
  const r = await post('/api/arm', { armed });
  if (r && r.ok === false) {
    $('chk-arm').checked = false;
    if (r.error) logGuiWarn(r.error);
  }
});
$('chk-latch').addEventListener('change', () => { $('chk-latch').blur(); });

let activeDpadDir = null;
let activeGoalId = null;
const heldKeys = new Set();

function pushActiveTeleop() {
  if (!lastTwin?.manual_armed) return;
  const vMag = Number($('rng-speed').value);
  const wMag = Number($('rng-turn').value);

  // Support simultaneous W/S + A/D keyboard driving OR D-pad button
  if (heldKeys.size > 0) {
    let v = 0, w = 0;
    if (heldKeys.has('KeyW') || heldKeys.has('ArrowUp')) v += vMag;
    if (heldKeys.has('KeyS') || heldKeys.has('ArrowDown')) v -= vMag;
    if (heldKeys.has('KeyA') || heldKeys.has('ArrowLeft')) w += wMag;
    if (heldKeys.has('KeyD') || heldKeys.has('ArrowRight')) w -= wMag;
    post('/api/teleop', { v, w });
    return;
  }
  if (activeDpadDir && activeDpadDir !== 'stop') {
    const map = { fwd: [vMag, 0], back: [-vMag, 0], left: [0, wMag], right: [0, -wMag] };
    const [cv, cw] = map[activeDpadDir] || [0, 0];
    post('/api/teleop', { v: cv, w: cw });
  }
}

$('rng-speed').addEventListener('input', () => {
  $('lbl-speed').textContent = `${Number($('rng-speed').value).toFixed(2)} m/s`;
  pushActiveTeleop();
});
$('rng-speed').addEventListener('change', () => { $('rng-speed').blur(); });

$('rng-turn').addEventListener('input', () => {
  const rate = Number($('rng-turn').value);
  $('lbl-turn').textContent = `${rate.toFixed(2)} rad/s`;
  // Live-update active manual turn OR active on-Pi Go-To turn limit!
  pushActiveTeleop();
  if (lastTwin?.goto_active && activeGoalId) {
    post('/api/goto', { cmd: 'set_turn_limit', goal_id: activeGoalId, w_max: rate });
  }
});
$('rng-turn').addEventListener('change', () => { $('rng-turn').blur(); });

function sendDir(dir) {
  if (dir !== 'stop' && !(lastTwin?.manual_armed || $('chk-arm').checked)) {
    logGuiWarn('Check "Arm Manual Drive (W/A/S/D)" first before driving.');
    return;
  }
  activeDpadDir = dir === 'stop' ? null : dir;
  const v = Number($('rng-speed').value);
  const w = Number($('rng-turn').value);
  const map = { fwd: [v, 0], back: [-v, 0], left: [0, w], right: [0, -w], stop: [0, 0] };
  const [cv, cw] = map[dir] || [0, 0];
  post('/api/teleop', { v: cv, w: cw });
}

document.querySelectorAll('#dpad button').forEach(btn => {
  const dir = btn.dataset.dir;
  btn.addEventListener('pointerdown', e => {
    e.preventDefault();
    btn.classList.add('pressed');
    sendDir(dir);
  });
  const release = () => {
    if (!btn.classList.contains('pressed')) return;
    btn.classList.remove('pressed');
    if (dir !== 'stop' && !$('chk-latch').checked) sendDir('stop');
  };
  btn.addEventListener('pointerup', release);
  btn.addEventListener('pointerleave', release);
  btn.addEventListener('pointercancel', release);
});

$('btn-goto').addEventListener('click', () => {
  activeGoalId = `g_${Date.now()}`;
  post('/api/goto', {
    cmd: 'go',
    goal_id: activeGoalId,
    x: Number($('gt-x').value),
    y: Number($('gt-y').value),
    theta_deg: Number($('gt-th').value),
    match_theta: $('gt-match').checked,
    relative: $('gt-rel').checked,
    v_max: Number($('rng-speed').value),
    w_max: Number($('rng-turn').value),
    tof_guard: true,
    tof_dist_m: Number($('gt-tof').value),
  });
});
$('btn-goto-origin').addEventListener('click', () => {
  activeGoalId = `g_${Date.now()}`;
  post('/api/goto', {
    cmd: 'go', goal_id: activeGoalId, x: 0, y: 0, theta_deg: 0, match_theta: true, relative: false,
    v_max: Number($('rng-speed').value), w_max: Number($('rng-turn').value),
    tof_guard: true, tof_dist_m: Number($('gt-tof').value),
  });
});
$('btn-goto-cancel').addEventListener('click', () => post('/api/goto', { cmd: 'cancel', reason: 'Cancelled' }));
$('gt-tof').addEventListener('change', () => {
  post('/api/goto', { cmd: 'set_tof_guard', enabled: true, dist_m: Number($('gt-tof').value) });
});

// Keyboard shortcuts: Space/Escape = Global E-STOP, W/A/S/D + Arrows = Manual Teleop when armed
function isTypingElement(el) {
  if (!el) return false;
  if (el.tagName === 'TEXTAREA' || el.tagName === 'SELECT') return true;
  if (el.tagName === 'INPUT') {
    const t = (el.type || 'text').toLowerCase();
    return !['checkbox', 'range', 'radio', 'button', 'submit'].includes(t);
  }
  return false;
}

const DRIVE_CODES = new Set(['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight']);
window.addEventListener('keydown', e => {
  if (isTypingElement(e.target)) return;
  if (e.code === 'Space' || e.code === 'Escape') {
    e.preventDefault();
    activeDpadDir = null;
    heldKeys.clear();
    post('/api/estop', { active: true });
    return;
  }
  if (!DRIVE_CODES.has(e.code)) return;
  if (!(lastTwin?.manual_armed || $('chk-arm').checked)) return;
  e.preventDefault();
  if (!heldKeys.has(e.code)) {
    heldKeys.add(e.code);
    activeDpadDir = null;
    pushActiveTeleop();
  }
});
window.addEventListener('keyup', e => {
  if (heldKeys.has(e.code)) {
    heldKeys.delete(e.code);
    if (heldKeys.size === 0) {
      if (!$('chk-latch').checked) sendDir('stop');
    } else {
      pushActiveTeleop();
    }
  }
});
window.addEventListener('blur', () => {
  if (heldKeys.size > 0) {
    heldKeys.clear();
    sendDir('stop');
  }
});

// Terminal & Scorecard utilities
$('chk-key-only').addEventListener('change', () => $('lines').classList.toggle('only', $('chk-key-only').checked));
$('btn-clear-log').addEventListener('click', () => { $('lines').innerHTML = ''; allLogs = []; });
$('btn-save-log').addEventListener('click', () => {
  const txt = allLogs.map(e => `[${e.ts}] ${e.text}`).join('\n');
  const blob = new Blob([txt], { type: 'text/plain' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `doomsday_amr_log_${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.txt`;
  a.click();
});
$('btn-clear-score').addEventListener('click', () => post('/api/clear_scorecard'));

// Drag-resize bottom dock
const dragBar = $('dock-resize');
dragBar.addEventListener('pointerdown', e => {
  if (e.target.closest('button, label, input')) return;
  const startY = e.clientY;
  const startH = $('dock').getBoundingClientRect().height;
  const onMove = ev => {
    const h = Math.max(96, Math.min(480, startH + (startY - ev.clientY)));
    document.querySelector('.stage-col').style.setProperty('--dock-h', `${h}px`);
    scene.resize();
    drawRuler();
  };
  const onUp = () => {
    window.removeEventListener('pointermove', onMove);
    window.removeEventListener('pointerup', onUp);
  };
  window.addEventListener('pointermove', onMove);
  window.addEventListener('pointerup', onUp);
});

drawRuler();
