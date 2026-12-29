import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { parseURDF, buildRobot, JOINT_ORDER } from './robot.js';
import { compileMotion, Trajectory, moveTo, Recording, LookAtIK } from './motion.js';
import { Character, PRESETS } from './character.js';
import { CharacterLights, toHex } from './charleds.js';
import { CharacterAudio } from './charaudio.js';
import { HeadTracker } from './headtrack.js';
import { Director } from './cinematic.js';
import { HeadLife } from './headlife.js';

// ------------------------------------------------------------------ helpers
const $ = (s) => document.querySelector(s);
const deg = (r) => (r * 180) / Math.PI;
const clamp = (v, a, b) => Math.min(b, Math.max(a, v));
const LABEL = {
  base_yaw_joint: 'Base yaw', shoulder_pitch_joint: 'Shoulder', elbow_pitch_joint: 'Elbow',
  head_pitch_joint: 'Head pitch', head_roll_joint: 'Head roll',
};
const SERVO_ID = { base_yaw_joint: 1, shoulder_pitch_joint: 2, elbow_pitch_joint: 3, head_pitch_joint: 4, head_roll_joint: 5 };
const store = {
  get: (k, d) => { try { return JSON.parse(localStorage.getItem('orion.' + k)) ?? d; } catch { return d; } },
  set: (k, v) => { try { localStorage.setItem('orion.' + k, JSON.stringify(v)); } catch (e) { log('storage full: ' + e.message, 'err'); } },
};
function log(msg, cls = '') {
  const el = document.createElement('div');
  el.className = cls;
  el.textContent = `${new Date().toLocaleTimeString()}  ${msg}`;
  const box = $('#log');
  box.prepend(el);
  while (box.childElementCount > 200) box.lastChild.remove();
}

// ------------------------------------------------------------------ state
const S = {
  limits: {},                 // joint -> [min,max]
  target: {},                 // commanded pose (what you drive)
  measured: {},               // from servos
  info: {},                   // joint -> {online, torque, temp, load, volt, current, id}
  selected: 'base_yaw_joint',
  live: false,
  ws: null, connected: false, bridge: null, syncPending: false, latency: null, hz: 0,
  player: null,               // {queue:[traj], t, loop, name, el}
  aim: { on: false, follow: false, active: false, point: null },
  ball: { on: false, mode: 'look', follow: false, drive: false },
  rec: null,                  // {t0, samples}
  ghost: true, pov: true, light: true,
  lastSend: 0, lastSent: '',
  poses: {}, motions: {},
};

// ------------------------------------------------------------------ three.js
const canvas = $('#view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(2, devicePixelRatio));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.1;
renderer.outputColorSpace = THREE.SRGBColorSpace;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xfaf5ef); // TNKR Silverbird paper
scene.fog = new THREE.Fog(0xfaf5ef, 1.6, 4.2);
const camera = new THREE.PerspectiveCamera(38, 1, 0.01, 20);
const controls = new OrbitControls(camera, canvas);
controls.target.set(0, 0.17, 0.02);
controls.enableDamping = true;
controls.minDistance = 0.25;
controls.maxDistance = 3;
controls.maxPolarAngle = Math.PI * 0.495;

const hemi = new THREE.HemisphereLight(0xfffaf2, 0xc9b9a6, 0.6);
scene.add(hemi);
const key = new THREE.DirectionalLight(0xffffff, 1.2);
key.position.set(-0.8, 1.6, 1.0);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
Object.assign(key.shadow.camera, { left: -0.6, right: 0.6, top: 0.6, bottom: -0.6, near: 0.1, far: 4 });
key.shadow.bias = -0.0004;
scene.add(key);

// desk + props
const desk = new THREE.Mesh(
  new THREE.PlaneGeometry(12, 12),
  new THREE.MeshStandardMaterial({ color: 0xf3ebdf, roughness: 0.95, metalness: 0.0 }), // paper
);
desk.rotation.x = -Math.PI / 2;
desk.receiveShadow = true;
scene.add(desk);
{
  const sq = new THREE.LineSegments(
    new THREE.EdgesGeometry(new THREE.PlaneGeometry(1.2, 1.2)),
    new THREE.LineBasicMaterial({ color: 0xa94138, transparent: true, opacity: 0.55 }));
  sq.rotation.x = -Math.PI / 2; sq.position.y = 0.0009; scene.add(sq);
  // the red grid paper: 5 cm minor lines, 25 cm major lines (Rum Punch)
  const minor = new THREE.GridHelper(8, 160, 0xa94138, 0xa94138);
  minor.material.transparent = true; minor.material.opacity = 0.1; minor.position.y = 0.0004; scene.add(minor);
  const major = new THREE.GridHelper(8, 32, 0xa94138, 0xa94138);
  major.material.transparent = true; major.material.opacity = 0.26; major.position.y = 0.0006; scene.add(major);
}
const grid = new THREE.PolarGridHelper(0.6, 12, 6, 64, 0xa94138, 0xa94138);
grid.material.transparent = true; grid.material.opacity = 0.45;
grid.position.y = 0.0005;
scene.add(grid);
const props = new THREE.Group();
scene.add(props);
{
  const mat = (c, r = 0.6) => new THREE.MeshStandardMaterial({ color: c, roughness: r });
  const mug = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.036, 0.095, 40, 1, true), mat(0xd9dde3, 0.35));
  mug.material.side = THREE.DoubleSide;
  mug.position.set(0.24, 0.0475, 0.2);
  const mugBottom = new THREE.Mesh(new THREE.CircleGeometry(0.036, 32), mug.material);
  mugBottom.rotation.x = -Math.PI / 2; mugBottom.position.set(0.24, 0.003, 0.2);
  const handle = new THREE.Mesh(new THREE.TorusGeometry(0.026, 0.007, 12, 30), mug.material);
  handle.position.set(0.285, 0.05, 0.2);
  const book = new THREE.Mesh(new THREE.BoxGeometry(0.17, 0.028, 0.23), mat(0x024943, 0.7));
  book.position.set(-0.25, 0.014, 0.22); book.rotation.y = 0.35;
  const book2 = new THREE.Mesh(new THREE.BoxGeometry(0.15, 0.022, 0.2), mat(0xa94138, 0.7));
  book2.position.set(-0.25, 0.039, 0.22); book2.rotation.y = 0.15;
  const plant = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.035, 0.08, 24), mat(0xdb783d, 0.8));
  plant.position.set(0.05, 0.04, -0.33);
  const leaves = new THREE.Mesh(new THREE.IcosahedronGeometry(0.07, 1), mat(0x2e6b4f, 0.9));
  leaves.position.set(0.05, 0.12, -0.33); leaves.scale.y = 1.2;
  const paper = new THREE.Mesh(new THREE.PlaneGeometry(0.21, 0.297), mat(0xf2efe8, 0.9));
  paper.rotation.x = -Math.PI / 2; paper.rotation.z = -0.2; paper.position.set(0.02, 0.0012, 0.3);
  for (const m of [mug, mugBottom, handle, book, book2, plant, leaves, paper]) { m.castShadow = m.receiveShadow = true; props.add(m); }
}

// URDF is Z-up; three.js is Y-up.
const world = new THREE.Group();
world.rotation.x = -Math.PI / 2;
scene.add(world);
const ikWorld = new THREE.Group();
ikWorld.rotation.x = -Math.PI / 2;

function materialFor(file) {
  const f = file.toLowerCase();
  let color = 0xece7df, rough = 0.5, metal = 0.0, emissive = 0x000000, ei = 0;
  if (f.includes('sts3215') || f.includes('horn') || f.includes('caps')) { color = 0x23262c; rough = 0.45; metal = 0.25; }
  else if (f.includes('diffuser') || f.includes('led')) { color = 0xfff2d6; emissive = 0xffc27a; ei = 1.6; rough = 0.3; }
  else if (f.includes('arm') || f.includes('bridge') || f.includes('fork')) { color = 0xe0893a; rough = 0.42; }
  else if (f.includes('panel') || f.includes('cover') || f.includes('tray') || f.includes('carrier') || f.includes('frame') || f.includes('retainer') || f.includes('cassette')) { color = 0x34383f; rough = 0.6; }
  const m = new THREE.MeshStandardMaterial({ color, roughness: rough, metalness: metal, emissive, emissiveIntensity: ei });
  m.userData.baseEmissive = emissive; m.userData.baseEI = ei; m.userData.isLamp = ei > 0;
  return m;
}
const ghostMat = new THREE.MeshBasicMaterial({ color: 0x024943, transparent: true, opacity: 0.16, depthWrite: false });
const ghostEdge = new THREE.MeshBasicMaterial({ color: 0x024943, transparent: true, opacity: 0.08, depthWrite: false });

let robot, ghost, chain, ik, spot, spotTarget, povCam, lampMats = [];

async function init() {
  const desc = await parseURDF('robot/orion-v2.urdf');
  for (const j of desc.joints) if (j.type !== 'fixed') S.limits[j.name] = [j.lower, j.upper];

  let done = 0, total = 1;
  const prog = () => {
    done++;
    const p = Math.round((100 * done) / total);
    $('#loadPct').textContent = p + '%';
    $('#loadBar').style.width = p + '%';
  };
  robot = buildRobot(desc, 'robot/', materialFor, prog);
  total = robot.visualCount;
  ghost = buildRobot(desc, 'robot/', (f) => (f.includes('STS3215') ? ghostEdge : ghostMat));
  chain = buildRobot(desc, 'robot/', null);
  world.add(robot.root);
  world.add(ghost.root);
  ikWorld.add(chain.root);
  ikWorld.updateMatrixWorld(true);
  ik = new LookAtIK(chain, chain.links.light_frame, S.limits);

  // the head shell would block its own light; only the arm/base cast shadows for the spot
  robot.ready.then(() => {
    robot.root.traverse((o) => {
      if (!o.isMesh) return;
      if (o.material.userData.isLamp) { lampMats.push(o.material); o.castShadow = false; }
      if (isUnder(o, robot.links.v21_neck_swivel_link)) { o.userData.head = true; o.castShadow = false; }
    });
    ghost.root.traverse((o) => { if (o.isMesh) { o.castShadow = false; o.receiveShadow = false; o.renderOrder = 2; } });
    $('#loading').classList.add('done');
    log(`Loaded ${total} Orion meshes from orion-v2.urdf`, 'ok');
  });

  // lamp light lives in the light_frame: +Z is the beam direction
  spot = new THREE.SpotLight(0xffd7a0, 6, 3, THREE.MathUtils.degToRad(38), 0.45, 1.6);
  spot.position.set(0, 0, 0); // lights default to (0,1,0)
  spot.castShadow = true;
  spot.shadow.mapSize.set(1024, 1024);
  spot.shadow.camera.near = 0.03;
  spot.shadow.bias = -0.0006;
  spotTarget = new THREE.Object3D();
  spotTarget.position.set(0, 0, 1);
  robot.links.light_frame.add(spot, spotTarget);
  spot.target = spotTarget;

  // lamp camera: optical frame is +Z forward / +Y down; three cameras look down -Z with +Y up
  povCam = new THREE.PerspectiveCamera(66, 4 / 3, 0.005, 10);
  povCam.rotation.x = Math.PI;
  robot.links.camera_optical_frame.add(povCam);

  // library
  const lib = await (await fetch('robot/library.json')).json();
  S.poses = lib.poses;
  S.motions = lib.motions;
  const home = S.poses.home.positions;
  for (const j of JOINT_ORDER) S.target[j] = home[j];
  buildJointUI();
  buildPoses();
  buildMotions();
  buildTimeline();
  buildTakes();
  buildIdSetup();
  setView('iso');
  log(`Library: ${Object.keys(S.poses).length} poses, ${Object.keys(S.motions).length} motions`);
  requestAnimationFrame(frame);
}
// Background clock: a worker timer is not throttled like page timers, so animations, loops, character
// mode and the real robot keep going when you switch tabs.
{
  const src = "setInterval(() => postMessage(0), 33);";
  const w = new Worker(URL.createObjectURL(new Blob([src], { type: "text/javascript" })));
  w.onmessage = () => { if (document.hidden && robot && S.poses) frame(performance.now(), true); };
}

const isUnder = (o, anc) => { for (let p = o; p; p = p.parent) if (p === anc) return true; return false; };

// ------------------------------------------------------------------ views
const VIEWS = {
  iso: [0.62, 0.42, 0.72], front: [0, 0.22, 0.95], side: [0.95, 0.22, 0.0], top: [0.001, 1.15, 0.05],
};
function setView(v) {
  // the scene fills the whole window now, so stand back a little and frame the lamp below the top bar
  camera.position.set(...VIEWS[v].map((c, i) => (v === 'top' ? c : c * 1.18 + (i === 1 ? 0.05 : 0))));
  controls.target.set(0, v === 'top' ? 0 : 0.2, 0.02);
  controls.update();
  document.querySelectorAll('#toolbar [data-view]').forEach((b) => b.classList.toggle('on', b.dataset.view === v));
}
document.querySelectorAll('#toolbar [data-view]').forEach((b) => (b.onclick = () => setView(b.dataset.view)));
const toggle = (btn, key, cb) => { S[key] = !S[key]; btn.classList.toggle('on', S[key]); cb?.(); };
$('#ghostBtn').onclick = (e) => toggle(e.currentTarget, 'ghost');
$('#povBtn').onclick = (e) => toggle(e.currentTarget, 'pov', () => ($('#pipLabel').style.display = S.pov ? '' : 'none'));
$('#lightBtn').onclick = (e) => toggle(e.currentTarget, 'light');
$('#aimBtn').onclick = () => setAim(!S.aim.on);
$('#followBtn').onclick = () => { S.aim.follow = !S.aim.follow; $('#followBtn').classList.toggle('on', S.aim.follow); if (S.aim.follow) setAim(true); };

// ------------------------------------------------------------------ tabs
// visionOS-style: the tab bar opens a single floating window; tapping the open tab again closes it
const winEl = $('#win');
function openWin(name) {
  const b = document.querySelector(`#tabs button[data-tab="${name}"]`);
  if (!b) return;
  document.querySelectorAll('#tabs button').forEach((x) => x.classList.toggle('on', x === b));
  document.querySelectorAll('.tab').forEach((t) => t.classList.toggle('on', t.id === 'tab-' + name));
  $('#winTitle').textContent = b.title;
  winEl.classList.add('open');
  document.body.classList.add('win-open');
}
function closeWin() {
  winEl.classList.remove('open');
  document.body.classList.remove('win-open');
  document.querySelectorAll('#tabs button').forEach((x) => x.classList.remove('on'));
}
$('#winClose').onclick = closeWin;
// robot switcher: the duck runs the same TNKR interface from its own Pi
$('#robotDuck').href = store.get('duckUrl', location.protocol === 'https:' ? 'https://192.168.2.100:8444/' : 'http://192.168.2.100:8765/');
$('#robotBtn').onclick = (e) => { e.stopPropagation(); $('#robotMenu').hidden = !$('#robotMenu').hidden; };
addEventListener('pointerdown', (e) => { if (!$('#robotMenu').hidden && !e.target.closest('#robotMenu, #robotBtn')) $('#robotMenu').hidden = true; });

// ---- real LED strip, from the Lamp window (same HTTP API as leds.html)
const LED_SWATCHES = ['ffffff', 'ffd2a0', 'ff8a2a', 'ff2a2a', 'ff2ad4', '8a2aff', '2a6bff', '2ad4ff', '2aff8a'];
const LED_NAMES = { solid: 'Solid', breathe: 'Breathe', rainbow: 'Rainbow', rainbow_cycle: 'Rainbow wave', chase: 'Chase', comet: 'Comet', sparkle: 'Sparkle', fire: 'Fire', police: 'Police', ambulance: 'Ambulance', beacon: 'Hazard beacon', railroad: 'Rail crossing', traffic: 'Traffic light', runway: 'Runway', candle: 'Candle', lightning: 'Lightning', sunrise: 'Sunrise', aurora: 'Aurora', underwater: 'Underwater', tv: 'TV glow', neon: 'Neon sign', paparazzi: 'Paparazzi', welding: 'Welding', heartbeat: 'Heartbeat' };
const led = { state: null, pending: {}, timer: 0, editing: 0 };
function ledBase() {
  try { const u = new URL($('#wsUrl').value); return (u.protocol === 'wss:' ? 'https://' : 'http://') + u.host; } catch { return null; }
}
async function ledApi(q = '', method = 'GET') {
  const base = ledBase();
  if (!base) throw new Error('no bridge address');
  const r = await fetch(base + '/api/leds' + q, { method, cache: 'no-store' });
  const d = await r.json();
  if (d.error) throw new Error(d.error);
  return d;
}
function ledRender(d) {
  led.state = d;
  const busy = Date.now() - led.editing < 800; // don't yank a slider the user is dragging
  $('#ledOn').checked = !!d.on;
  if (!busy) { $('#ledBri').value = d.brightness; $('#ledSpeed').value = d.speed; }
  $('#ledBriVal').textContent = $('#ledBri').value + '%';
  const sel = $('#ledEffect');
  if (sel.options.length !== (d.effects || []).length) sel.innerHTML = (d.effects || []).map((e) => `<option value="${e}">${LED_NAMES[e] || e}</option>`).join('');
  if (!busy) sel.value = d.effect;
  document.querySelectorAll('#ledSwatches button').forEach((b) => b.classList.toggle('on', b.dataset.c === d.color));
  $('#ledPreview').style.background = d.on ? '#' + d.color : 'transparent';
  $('#ledStatus').textContent = !d.available ? (d.status || 'strip not available') : d.on ? `${d.count} LEDs · ${LED_NAMES[d.effect] || d.effect}` : 'strip switched off';
  $('#ledCard').classList.toggle('off', !d.on);
}
function ledSet(k, v) {
  led.pending[k] = v; led.editing = Date.now();
  if (!led.timer) led.timer = setTimeout(async () => {
    const q = new URLSearchParams(led.pending).toString(); led.pending = {}; led.timer = 0;
    try { ledRender(await ledApi('?' + q, 'POST')); } catch (e) { $('#ledStatus').textContent = 'LED change failed: ' + e.message; }
  }, 60);
}
$('#ledSwatches').innerHTML = LED_SWATCHES.map((c) => `<button data-c="${c}" style="--sw:#${c}" title="#${c}"></button>`).join('') +
  '<input type="color" id="ledColor" title="Any colour" />';
$('#ledSwatches').onclick = (e) => { const b = e.target.closest('button'); if (b) { ledSet('color', b.dataset.c); if (!$('#ledOn').checked) ledSet('on', 1); } };
$('#ledColor').oninput = (e) => ledSet('color', e.target.value.slice(1));
$('#ledOn').onchange = (e) => ledSet('on', e.target.checked ? 1 : 0);
$('#ledBri').oninput = (e) => { $('#ledBriVal').textContent = e.target.value + '%'; ledSet('brightness', e.target.value); };
$('#ledSpeed').oninput = (e) => ledSet('speed', e.target.value);
$('#ledEffect').onchange = (e) => ledSet('effect', e.target.value);
async function ledRefresh() {
  if (!$('#tab-light').classList.contains('on') || !$('#win').classList.contains('open') || document.hidden) return;
  if (led.timer || Date.now() - led.editing < 800) return;
  try { ledRender(await ledApi()); $('#ledPage').href = ledBase() + '/leds.html'; }
  catch { $('#ledStatus').textContent = S.connected ? 'LED API not reachable' : 'connect to change the real LEDs'; }
}
setInterval(ledRefresh, 2000);
// More menu under the bottom bar
$('#moreBtn').onclick = (e) => { e.stopPropagation(); $('#moreMenu').hidden = !$('#moreMenu').hidden; $('#moreBtn').classList.toggle('on', !$('#moreMenu').hidden); };
addEventListener('pointerdown', (e) => {
  if (!$('#moreMenu').hidden && !e.target.closest('#moreMenu, #moreBtn')) { $('#moreMenu').hidden = true; $('#moreBtn').classList.remove('on'); }
});
document.querySelectorAll('#tabs button').forEach((b) => (b.onclick = () => {
  if (b.classList.contains('on') && winEl.classList.contains('open')) return closeWin();
  openWin(b.dataset.tab);
  if (b.dataset.tab === 'light') ledRefresh();
}));
document.querySelectorAll('#tabs-old button').forEach((b) => (b.onclick = () => {
  document.querySelectorAll('#tabs button').forEach((x) => x.classList.toggle('on', x === b));
  document.querySelectorAll('.tab').forEach((t) => t.classList.toggle('on', t.id === 'tab-' + b.dataset.tab));
}));

// ------------------------------------------------------------------ motor ID setup
const ID = { pick: null, single: null, done: store.get('idDone', {}) };
function buildIdSetup() {
  const box = $('#idJoints');
  box.innerHTML = '';
  for (const j of JOINT_ORDER) {
    const b = document.createElement('button');
    b.dataset.joint = j;
    b.innerHTML = `<span>${LABEL[j]} <b>→ ID ${SERVO_ID[j]}</b></span><span class="done">${ID.done[j] ? '✓ set' : ''}</span>`;
    b.onclick = () => { ID.pick = j; renderIdSetup(); };
    box.append(b);
  }
  renderIdSetup();
}
function renderIdSetup() {
  document.querySelectorAll('#idJoints button').forEach((b) => {
    b.classList.toggle('on', b.dataset.joint === ID.pick);
    b.querySelector('.done').textContent = ID.done[b.dataset.joint] ? '✓ set' : '';
  });
  // the bridge re-scans before writing and refuses unless exactly one motor answers,
  // so Write works without a separate scan
  const w = $('#idWrite');
  w.disabled = !(ID.pick && S.ws);
  w.textContent = !S.ws ? 'Connect to the bridge first'
    : !ID.pick ? 'Pick a joint'
    : ID.single ? `Write: motor ID ${ID.single.id} → ${LABEL[ID.pick]} (ID ${SERVO_ID[ID.pick]})`
    : `Write ID ${SERVO_ID[ID.pick]} (${LABEL[ID.pick]}) to the one connected motor`;
}
function scanTable(motors) {
  return `<table><tr><th>ID</th><th>joint</th><th>angle</th><th>V</th><th>°C</th><th>model</th></tr>${motors.map((m) => `<tr>
    <td><b>${m.id}</b></td><td>${m.joint ? LABEL[m.joint] : '<span class="warn">not an Orion ID</span>'}</td>
    <td>${m.raw != null ? deg(((m.raw - 2047) * 2 * Math.PI) / 4096).toFixed(0) + '°' : '?'}</td>
    <td class="${m.volt < 6 ? 'warn' : ''}">${m.volt ?? '?'}</td><td>${m.temp ?? '?'}</td>
    <td class="${m.model === 777 ? '' : 'warn'}">${m.model === 777 ? 'STS3215' : m.model ?? '?'}</td></tr>`).join('')}</table>`;
}
let busScanMode = null;
function busScan(mode) {
  if (!send({ type: 'bus_scan' })) return log('Connect to the bridge first', 'warn');
  busScanMode = mode;
  const el = mode === 'single' ? $('#idScanResult') : $('#chainResult');
  el.className = 'scanbox muted';
  el.textContent = 'Scanning IDs 0-253… (about 3 s)';
}
$('#idScan').onclick = () => busScan('single');
$('#chainCheck').onclick = () => busScan('chain');
$('#idWrite').onclick = () => {
  if (!ID.pick) return;
  $('#idWrite').disabled = true;
  $('#idMsg').textContent = 'Writing…';
  send({ type: 'set_id', id: SERVO_ID[ID.pick] });
};
function onBusScan(m) {
  const mode = busScanMode;
  const el = mode === 'chain' ? $('#chainResult') : $('#idScanResult');
  el.className = 'scanbox';
  if (m.error) { el.innerHTML = `<span class="bad">${m.error}</span>`; return; }
  const motors = m.motors || [], garbled = m.garbled || [];
  let html = motors.length ? scanTable(motors) : '';
  if (mode === 'chain') {
    const rows = JOINT_ORDER.map((j) => {
      const id = SERVO_ID[j];
      const st = garbled.includes(id) ? '<span class="bad">✕ two motors share this ID</span>'
        : motors.some((x) => x.id === id) ? '<span class="ok">✓ found</span>' : '<span class="bad">✕ missing</span>';
      return `<tr><td><b>${id}</b></td><td>${LABEL[j]}</td><td>${st}</td></tr>`;
    }).join('');
    const extra = motors.filter((x) => !x.joint).map((x) => x.id);
    const allGood = JOINT_ORDER.every((j) => motors.some((x) => x.id === SERVO_ID[j])) && !garbled.length && !extra.length;
    html = `<table>${rows}</table>`
      + (extra.length ? `<div class="warn">Unexpected IDs on the bus: ${extra.join(', ')}. Set them one at a time above.</div>` : '')
      + (garbled.length ? `<div class="bad">Garbled replies on ID ${garbled.join(', ')}: unplug motors until each answers alone, then re-ID.</div>` : '')
      + (allGood ? '<div class="ok">All five motors answer on the right IDs. Orion is ready.</div>' : '')
      + (motors.length ? `<details><summary class="muted">raw scan</summary>${scanTable(motors)}</details>` : '');
    el.innerHTML = html;
    log(`Chain check: ${motors.length} motor(s) found${garbled.length ? ', ID clash on ' + garbled.join(',') : ''}`, allGood ? 'ok' : 'warn');
    return;
  }
  ID.single = null;
  if (garbled.length) html += `<div class="bad">Garbled replies on ID ${garbled.join(', ')}: more than one motor is connected with the same ID. Unplug all but one.</div>`;
  else if (!motors.length) html = '<span class="bad">No motor answered. Check the cable and that the motor supply is on.</span>';
  else if (motors.length > 1) html += `<div class="bad">${motors.length} motors found. Unplug all but the one you want to set.</div>`;
  else {
    ID.single = motors[0];
    html += `<div class="ok">One motor found at ID ${motors[0].id}. Pick its joint below.</div>`;
  }
  el.innerHTML = html;
  renderIdSetup();
}
function onSetId(m) {
  $('#idMsg').innerHTML = `<span class="${m.ok ? 'ok' : 'bad'}" style="color:var(--${m.ok ? 'green' : 'red'})">${m.msg}</span>`;
  log(m.msg, m.ok ? 'ok' : 'err');
  if (m.ok && ID.pick) {
    ID.done[ID.pick] = Date.now();
    store.set('idDone', ID.done);
    $('#idScanResult').innerHTML = `<span class="ok">Motor is now ID ${SERVO_ID[ID.pick]} (${LABEL[ID.pick]}). Unplug it and connect the next one, then scan.</span>`;
    ID.single = null;
  }
  renderIdSetup();
}

// ------------------------------------------------------------------ joint UI
const cards = {};
function buildJointUI() {
  const box = $('#joints');
  box.innerHTML = '';
  for (const j of JOINT_ORDER) {
    const [lo, hi] = S.limits[j];
    const el = document.createElement('div');
    el.className = 'joint';
    el.innerHTML = `
      <div class="top"><span class="name">${LABEL[j]}</span><span class="id">ID ${SERVO_ID[j]}</span>
        <span class="badge st">sim</span><button class="tq small" title="Toggle torque on this servo">TQ</button></div>
      <input type="range" min="${lo}" max="${hi}" step="0.001" />
      <div class="track"><div class="z"></div><div class="m"></div></div>
      <div class="vals"><span class="t"></span><span class="m"></span><span class="muted">${deg(lo).toFixed(0)}° … ${deg(hi).toFixed(0)}°</span></div>
      <div class="tele"></div>`;
    const range = el.querySelector('input');
    range.oninput = () => { stopAll(); S.target[j] = +range.value; };
    el.onclick = (e) => { if (e.target !== range) select(j); };
    el.querySelector('.tq').onclick = (e) => {
      e.stopPropagation();
      if (!S.info[j]?.online) return log(`${LABEL[j]} is not on the bus`, 'warn');
      send({ type: 'torque', on: !S.info[j].torque, joints: [j] });
    };
    el.querySelector('.z').style.left = `${(100 * (0 - lo)) / (hi - lo)}%`;
    cards[j] = { el, range, st: el.querySelector('.st'), t: el.querySelector('.vals .t'), m: el.querySelector('.vals .m'), mk: el.querySelector('.track .m'), tele: el.querySelector('.tele'), tq: el.querySelector('.tq') };
    box.append(el);
  }
  select(S.selected);
}
function select(j) {
  S.selected = j;
  for (const [n, c] of Object.entries(cards)) c.el.classList.toggle('sel', n === j);
  $('#chartTitle').textContent = `${LABEL[j]} (${j})`;
}
function updateJointUI() {
  for (const j of JOINT_ORDER) {
    const c = cards[j], [lo, hi] = S.limits[j], t = S.target[j], inf = S.info[j] || {}, m = S.measured[j];
    if (document.activeElement !== c.range) c.range.value = t;
    c.t.textContent = `cmd ${deg(t).toFixed(1)}°`;
    const online = S.connected && inf.online;
    c.m.textContent = online && m != null ? `act ${deg(m).toFixed(1)}°` : '';
    c.mk.style.display = online && m != null ? '' : 'none';
    if (m != null) c.mk.style.left = `${(100 * (m - lo)) / (hi - lo)}%`;
    c.st.textContent = !S.connected ? 'sim' : online ? (inf.torque ? 'torque' : 'free') : 'offline';
    c.st.className = 'badge st ' + (online ? (inf.torque ? 'torque' : 'online') : '');
    c.tq.style.display = online ? '' : 'none';
    c.tq.classList.toggle('on', !!inf.torque);
    c.el.classList.toggle('limit', t - lo < 0.04 || hi - t < 0.04);
    c.tele.innerHTML = online
      ? `<span class="${inf.temp >= 55 ? 'hot' : ''}">${inf.temp}°C</span><span>${inf.volt?.toFixed(1)} V</span><span class="${Math.abs(inf.load) > 70 ? 'hot' : ''}">load ${inf.load?.toFixed(0)}%</span><span>${Math.round(inf.current ?? 0)} mA</span>`
      : '';
  }
}

// ------------------------------------------------------------------ bridge connection
const servedByBridge = location.port === '8765' || location.port === '8443';
const defaultUrl = servedByBridge ? `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}` : 'ws://orion.local:8765';
// a page served by the bridge always talks to that bridge (an https page can't use a stored ws:// address)
$('#wsUrl').value = servedByBridge ? defaultUrl : store.get('ws', defaultUrl);
$('#connectBtn').onclick = () => (S.ws ? disconnect() : connect());
let reconnectTimer = null, wantConnected = false;

// Chrome often can't resolve .local names, so after a failed try alternate with the IP the bridge
// last reported (or Orion's known address), and remember whichever one works.
let tryAlt = false;
function candidateUrl() {
  const url = $('#wsUrl').value.trim();
  if (!tryAlt) return url;
  const ip = store.get('bridgeIp', '192.168.2.128');
  const alt = url.replace(/^(wss?:\/\/)[^/:]+/, '$1' + ip);
  return alt !== url ? alt : url;
}
function connect() {
  const url = candidateUrl();
  store.set('ws', $('#wsUrl').value.trim());
  wantConnected = true;
  setConn('warn', 'connecting…');
  let ws;
  try { ws = new WebSocket(url); } catch (e) { return setConn('bad', e.message); }
  S.ws = ws;
  $('#connectBtn').textContent = 'Disconnect';
  let opened = false;
  ws.onopen = () => { opened = true; log(`Connected to bridge ${url}`, 'ok'); S.syncPending = true; S.hasControl = null; };
  ws.onmessage = (ev) => onBridge(JSON.parse(ev.data));
  ws.onclose = () => {
    const was = S.connected;
    S.ws = null; S.connected = false;
    renderIdSetup();
    for (const j of JOINT_ORDER) S.measured[j] = null;
    if (was) log('Bridge connection closed', 'warn');
    setConn(wantConnected ? 'bad' : '', wantConnected ? 'reconnecting…' : 'simulation only');
    $('#connectBtn').textContent = wantConnected ? 'Cancel' : 'Connect';
    if (!opened) {
      tryAlt = !tryAlt;
      if (tryAlt && candidateUrl() !== url) log(`Couldn't reach ${url}; trying ${candidateUrl()} next`, 'warn');
    }
    if (wantConnected) { clearTimeout(reconnectTimer); reconnectTimer = setTimeout(connect, opened ? 2000 : 600); }
  };
}
function disconnect() {
  wantConnected = false;
  clearTimeout(reconnectTimer);
  S.ws?.close();
  $('#connectBtn').textContent = 'Connect';
  setConn('', 'simulation only');
}
function setConn(cls, text) { $('#connDot').className = 'dot ' + cls; $('#connStatus').textContent = text; updateControlBadge(); }
function updateControlBadge() {
  const b = $('#ctlBadge');
  b.hidden = !S.connected || S.hasControl == null;
  b.textContent = S.hasControl ? '● in control' : '○ view only (tap to control)';
  b.className = S.hasControl ? 'ctl yes' : 'ctl no';
}
// Whichever dashboard you're using takes control: any tap, click, key or controller input claims it.
let lastClaim = 0;
function claimControl() {
  if (!S.connected || S.hasControl || performance.now() - lastClaim < 800) return;
  lastClaim = performance.now();
  send({ type: 'claim' });
}
addEventListener('pointerdown', claimControl, true);
addEventListener('keydown', claimControl, true);
function send(msg) { if (S.ws?.readyState === 1) { S.ws.send(JSON.stringify(msg)); return true; } return false; }
setInterval(() => send({ type: 'ping', t: performance.now() }), 2000);

function onBridge(m) {
  if (m.type === 'leds') {
    S.leds = m;
    if (charLights && m.count) charLights.setCount(m.count);
    return;
  }
  if (m.type === 'hello') {
    S.bridge = m;
    if (!S.leds) send({ type: 'leds_info' });
    if (m.ips?.length) store.set('bridgeIp', m.ips[0]);
    renderIdSetup();
    S.connected = true;
    for (const [j, d] of Object.entries(m.joints)) S.info[j] = { ...(S.info[j] || {}), id: d.id, online: d.online };
    // the bridge's limits are the calibrated ranges when a range calibration exists (URDF otherwise)
    let limitsChanged = false;
    for (const [j, d] of Object.entries(m.joints)) {
      const L = S.limits[j];
      if (!L || d.min == null || (Math.abs(L[0] - d.min) < 1e-6 && Math.abs(L[1] - d.max) < 1e-6)) continue;
      L[0] = d.min; L[1] = d.max; limitsChanged = true;   // mutate in place: the IK holds this object
      if (S.target[j] != null) S.target[j] = clamp(S.target[j], L[0], L[1]);
    }
    if (limitsChanged) {
      buildJointUI();
      const cal = Object.entries(m.joints).filter(([, d]) => d.calibrated).map(([j]) => LABEL[j] || j);
      log(cal.length ? `Using calibrated ranges for ${cal.join(', ')}` : 'Using model (URDF) joint ranges', 'ok');
    }
    const on = Object.entries(m.joints).filter(([, d]) => d.online).map(([j]) => LABEL[j] || j);
    log(`Bridge ${m.sim ? '(SIMULATED servos)' : 'on ' + m.port}: ${on.length}/5 servos online${on.length ? ' — ' + on.join(', ') : ''}`, on.length ? 'ok' : 'warn');
    if (!S.live && on.length) { S.live = true; $('#liveToggle').checked = true; log('Live mode on. Torque is still off: press "Torque on" to drive the arm.'); }
    S.syncPending = true;
  } else if (m.type === 'state') {
    S.connected = true;
    S.hz = m.hz;
    for (const [j, d] of Object.entries(m.joints)) {
      const prev = S.info[j]?.online;
      const wasOver = (S.info[j]?.status ?? 0) & 32;
      S.info[j] = { ...(S.info[j] || {}), ...d };
      if (d.status & 32 && !wasOver && d.torque)
        log(`${LABEL[j]} (ID ${SERVO_ID[j]}) OVERLOADED: it pushed too hard for 2 s and dropped to 20% power, so it can’t hold its position. Support the arm, press Release, then Torque on to reset it.`, 'err');
      S.measured[j] = d.online ? d.pos : null;
      if (prev === false && d.online) { log(`${LABEL[j]} (ID ${SERVO_ID[j]}) came online`, 'ok'); S.syncPending = true; }
      if (prev && !d.online) log(`${LABEL[j]} (ID ${SERVO_ID[j]}) went offline`, 'warn');
    }
    if (S.syncPending && JOINT_ORDER.some((j) => S.measured[j] != null)) { syncFromRobot(true); S.syncPending = false; }
    const n = JOINT_ORDER.filter((j) => S.info[j]?.online).length;
    setConn(m.connected ? (n ? 'ok' : 'warn') : 'bad', m.connected ? `${n}/5 servos · ${m.hz} Hz${S.latency != null ? ` · ${S.latency.toFixed(0)} ms` : ''}` : m.status);
    $('#loopInfo').textContent = m.connected ? `bridge ${m.hz} Hz` : '';
  } else if (m.type === 'control') {
    const had = S.hasControl;
    S.hasControl = m.you;
    // an idle dashboard starts from where the real arm is, so taking control never jumps to an old pose
    if (m.you && !had && !(S.ball.on && S.ball.drive && S.ball.follow) && !S.player && !headTrack.on) syncFromRobot(true);
    if (m.you && had === false) log('This dashboard now controls the robot', 'ok');
    if (!m.you && had) log('Another dashboard took control of the robot. Tap or click here to take it back', 'warn');
    S.lastSent = ''; // resend our targets once we have control
    updateControlBadge();
  } else if (m.type === 'event') {
    if (m.msg.startsWith('another dashboard has control')) {
      if (S.hasControl !== false) { S.hasControl = false; updateControlBadge(); log('Another dashboard has control. Tap or click here to take it', 'warn'); }
      return;
    }
    log(m.msg, m.level === 'warn' ? 'warn' : '');
  } else if (m.type === 'bus_scan') {
    onBusScan(m);
  } else if (m.type === 'set_id') {
    onSetId(m);
  } else if (m.type === 'pong') {
    S.latency = performance.now() - m.t;
  }
}
function syncFromRobot(quiet) {
  for (const j of JOINT_ORDER) if (S.measured[j] != null) S.target[j] = S.measured[j];
  if (!quiet) log('Simulation synced to measured robot pose');
}
$('#syncBtn').onclick = () => syncFromRobot();
$('#rescanBtn').onclick = () => (send({ type: 'rescan' }) ? log('Rescanning servo bus…') : log('Not connected', 'warn'));
$('#liveToggle').onchange = (e) => { S.live = e.target.checked; log(S.live ? 'Live: commands go to the robot' : 'Live off: simulation only (robot holds)'); };
$('#torqueOn').onclick = () => {
  if (!S.connected) return log('Connect to the bridge first', 'warn');
  if (!S.live) { S.live = true; $('#liveToggle').checked = true; }
  syncFromRobot(true);
  send({ type: 'torque', on: true });
};
$('#torqueOff').onclick = () => { stopAll(); send({ type: 'torque', on: false }); };
$('#speed').oninput = (e) => { $('#speedVal').textContent = (+e.target.value).toFixed(1); send({ type: 'config', maxVel: +e.target.value }); };
function estop() {
  send({ type: 'estop' });
  stopAll();
  $('#estop').classList.remove('flash'); void $('#estop').offsetWidth; $('#estop').classList.add('flash');
  log('E-STOP', 'err');
}
$('#estop').onclick = estop;

// ------------------------------------------------------------------ playback
function play(queue, name, { loop = false, el = null, gen = null, overlay = null, onStop = null, kind = '' } = {}) {
  stopAll();
  if (headTrack?.on) setHeadTrack(false);
  S.player = { queue, i: 0, t: 0, loop, name, el, gen, overlay, clock: 0, fade: 0, onStop, kind };
  el?.classList.add('playing');
  $('#hud').classList.add('on');
  $('#playName').textContent = name;
}
function stopAll() {
  const stopHook = S.player?.onStop;
  if (stopHook) { S.player.onStop = null; stopHook(); }
  if (S.player) { S.player.el?.classList.remove('playing'); S.player = null; }
  $('#hud').classList.remove('on');
  $('#kfPlay').textContent = '▶ Play';
  S.aim.active = false;
  // manual control takes over; dragging the ball again resumes IK. If the ball pose was simulation-only,
  // start from where the real robot actually is, so it is never sent the sim-only pose by surprise.
  if (S.ball.drive && !S.ball.follow && S.connected) syncFromRobot(true);
  S.ball.drive = false;
}
function tickPlayer(dt) {
  const p = S.player;
  if (!p) return;
  let tr = p.queue[p.i];
  const t0 = p.t;
  p.t += dt;
  p.clock += dt;
  for (const mk of tr.markerAt(t0, p.t)) $('#playName').textContent = `${p.name} · ${mk}`;
  if (p.t >= tr.duration) {
    Object.assign(S.target, tr.sample(tr.duration));
    if (p.i < p.queue.length - 1) { p.i++; p.t = 0; tr = p.queue[p.i]; }
    else if (p.gen) { p.queue.push(...p.gen(tr.sample(tr.duration))); p.i++; p.t = 0; tr = p.queue[p.i]; }
    else if (p.loop) { p.i = p.queue.length > 1 ? 1 : 0; p.t = 0; tr = p.queue[p.i]; }
    else { stopAll(); return; }
  }
  const q = tr.sample(p.t);
  if (p.overlay) {
    p.fade = Math.min(1, p.fade + dt); // ease the alive layer in so starting never jumps
    const o = p.overlay(p.clock);
    for (const j of JOINT_ORDER) if (q[j] != null && o[j]) q[j] += o[j] * p.fade;
  }
  for (const j of JOINT_ORDER) if (q[j] != null) S.target[j] = clamp(q[j], ...S.limits[j]);
  if (p.gen) return; // endless: no progress bar
  const total = p.queue.reduce((a, x) => a + x.duration, 0);
  const done = p.queue.slice(0, p.i).reduce((a, x) => a + x.duration, 0) + p.t;
  $('#playBar').style.width = `${(100 * done) / Math.max(1e-3, total)}%`;
}
const speedLimit = () => +$('#speed').value;

// ------------------------------------------------------------------ poses
function buildPoses() {
  const grid = $('#poseGrid');
  grid.innerHTML = '';
  for (const [name, p] of Object.entries(S.poses)) {
    const b = document.createElement('button');
    b.innerHTML = `${name.replaceAll('_', ' ')}<small>${(p.tags || []).filter((t) => t !== 'powered').join(' · ') || '&nbsp;'}</small>`;
    b.title = p.description;
    b.onclick = () => goPose(p.positions, name);
    grid.append(b);
  }
  renderUserPoses();
}
function goPose(positions, name) {
  const to = {};
  for (const j of JOINT_ORDER) if (positions[j] != null) to[j] = clamp(positions[j], ...S.limits[j]);
  play([moveTo({ ...S.target }, to, speedLimit())], `→ ${name}`);
}
function renderUserPoses() {
  const grid = $('#userPoseGrid');
  grid.innerHTML = '';
  const ups = store.get('userPoses', {});
  for (const [name, q] of Object.entries(ups)) {
    const b = document.createElement('button');
    b.innerHTML = `${name}<small>right-click to delete</small>`;
    b.onclick = () => goPose(q, name);
    b.oncontextmenu = (e) => { e.preventDefault(); delete ups[name]; store.set('userPoses', ups); renderUserPoses(); };
    grid.append(b);
  }
}
$('#savePose').onclick = () => {
  const name = $('#poseName').value.trim() || `pose ${Object.keys(store.get('userPoses', {})).length + 1}`;
  const ups = store.get('userPoses', {});
  ups[name] = { ...S.target };
  store.set('userPoses', ups);
  $('#poseName').value = '';
  renderUserPoses();
  log(`Saved pose "${name}"`);
};

// ------------------------------------------------------------------ motions
function buildMotions() {
  const list = $('#motionList');
  const render = () => {
    const q = $('#motionSearch').value.toLowerCase();
    list.innerHTML = '';
    for (const [name, m] of Object.entries(S.motions)) {
      if (q && !name.includes(q) && !(m.description || '').toLowerCase().includes(q)) continue;
      const dur = m.keyframes.reduce((a, k) => a + (k.duration || 0) + (k.hold || 0), 0);
      const el = document.createElement('div');
      el.className = 'item';
      el.innerHTML = `<span class="meta">${dur.toFixed(1)} s · ${m.style}</span><div class="n">${name.replaceAll('_', ' ')}</div><div class="d">${m.description || ''}</div>`;
      el.onclick = () => playMotion(name, el);
      list.append(el);
    }
  };
  $('#motionSearch').oninput = render;
  $('#motionSpeed').oninput = (e) => ($('#motionSpeedVal').textContent = (+e.target.value).toFixed(2) + '×');
  render();
}
function playMotion(name, el) {
  const m = S.motions[name];
  const anchorSel = $('#motionAnchor').value;
  const anchor = anchorSel === 'current' ? { ...S.target } : { ...S.poses[anchorSel].positions };
  const queue = [];
  let start = { ...S.target };
  if (anchorSel !== 'current') { queue.push(moveTo(start, anchor, speedLimit())); start = anchor; }
  queue.push(new Trajectory(compileMotion(m, start, anchor, S.poses, +$('#motionSpeed').value), name));
  play(queue, name.replaceAll('_', ' '), { loop: $('#motionLoop').checked, el });
}

// ------------------------------------------------------------------ character mode
const CHAR_PARAMS = [
  ['energy', 'Energy', 'sleepy', 'hyper', 0, 1, 0.01],
  ['bubbly', 'Bubbliness', 'reserved', 'bouncy', 0, 1, 0.01],
  ['curiosity', 'Curiosity', 'focused', 'nosy', 0, 1, 0.01],
  ['dance', 'Dance', 'never', 'always', 0, 1, 0.01],
  ['wander', 'Wander', 'stays put', 'roams the desk', 0, 1, 0.01],
  ['tempo', 'Tempo', '70 bpm', '140 bpm', 70, 140, 1],
];
let character = null, charLights = null, ledSent = 0, charAudio = null;
for (const [id, key, def] of [['#charSound', 'charSound', true], ['#charMusic', 'charMusic', true]]) {
  $(id).checked = store.get(key, def);
  $(id).onchange = (e) => { store.set(key, e.target.checked); applyAudioPrefs(); };
}
$('#charVol').value = store.get('charVol', 0.6);
$('#charVol').oninput = (e) => { store.set('charVol', +e.target.value); applyAudioPrefs(); };
function applyAudioPrefs() {
  if (!charAudio) return;
  charAudio.music = $('#charMusic').checked;
  charAudio.setMuted(!$('#charSound').checked);
  charAudio.setVolume(+$('#charVol').value);
}
$('#charLeds').checked = store.get('charLeds', true);
$('#charLeds').onchange = (e) => store.set('charLeds', e.target.checked);
const stripCtx = $('#charStrip').getContext('2d');
function drawStrip(px) {
  const c = stripCtx.canvas, w = c.width, h = c.height, n = px.length;
  stripCtx.fillStyle = '#0b0b0d'; stripCtx.fillRect(0, 0, w, h);
  const step = w / n;
  for (let i = 0; i < n; i++) {
    const [r, g, b] = px[i], x = step * (i + 0.5);
    const grd = stripCtx.createRadialGradient(x, h / 2, 0, x, h / 2, step * 1.1);
    grd.addColorStop(0, `rgb(${r},${g},${b})`); grd.addColorStop(1, 'rgba(0,0,0,0)');
    stripCtx.fillStyle = grd; stripCtx.fillRect(x - step * 1.2, 0, step * 2.4, h);
    stripCtx.fillStyle = `rgb(${Math.min(255, r + 40)},${Math.min(255, g + 40)},${Math.min(255, b + 40)})`;
    if (r + g + b > 30) stripCtx.fillRect(x - 2, h / 2 - 2, 4, 4);
  }
}
drawStrip(Array.from({ length: 28 }, () => [0, 0, 0]));
/** Called every frame while character mode plays: render lights, preview them, stream to the strip. */
function tickCharLights(dt, now) {
  if (!charLights || S.player?.kind !== 'character') return;
  const px = charLights.render(now / 1000, dt, S.target);
  charAudio?.tick();
  drawStrip(px);
  const want = $('#charLeds').checked;
  let info = 'preview only (not connected)';
  if (S.connected && want) {
    if (now - ledSent > 33) { send({ type: 'leds_frame', px: toHex(px), hold: 0.6 }); ledSent = now; }
    info = S.leds && !S.leds.on ? 'strip is switched off on the LED page' : `streaming to ${S.leds?.count ?? '?'} LEDs`;
  } else if (S.connected) info = 'preview only (strip keeps its own effect)';
  $('#charLedInfo').textContent = info;
}
function charParams() { return { ...PRESETS.bubbly, ...store.get('character', {}) }; }
function renderCharSliders() {
  const box = $('#charSliders');
  const cp = charParams();
  box.innerHTML = '';
  for (const [k, label, lo, hi, min, max, step] of CHAR_PARAMS) {
    const d = document.createElement('div');
    d.className = 'cslider';
    const fmt = (v) => (k === 'tempo' ? `${v} bpm` : `${Math.round(v * 100)}%`);
    d.innerHTML = `<div class="lab"><span>${label}</span><b>${fmt(cp[k])}</b></div>
      <input type="range" min="${min}" max="${max}" step="${step}" value="${cp[k]}" />
      <div class="ends"><span>${lo}</span><span>${hi}</span></div>`;
    const inp = d.querySelector('input');
    inp.oninput = () => {
      const all = charParams(); all[k] = +inp.value; store.set('character', all);
      d.querySelector('b').textContent = fmt(+inp.value);
      if (character) character.p[k] = +inp.value;
      document.querySelectorAll('#charPresets button').forEach((b) => b.classList.remove('on'));
    };
    box.append(d);
  }
}
document.querySelectorAll('#charPresets button').forEach((b) => (b.onclick = () => {
  const pr = PRESETS[b.dataset.preset];
  store.set('character', { ...pr });
  if (character) Object.assign(character.p, pr);
  renderCharSliders();
  document.querySelectorAll('#charPresets button').forEach((x) => x.classList.toggle('on', x === b));
  log(`Personality: ${b.textContent.trim()}`);
}));
function charStopped() {
  charAudio?.stop();
  drawStrip(Array.from({ length: charLights?.n || 28 }, () => [0, 0, 0]));
  $('#charLedInfo').textContent = S.connected ? 'strip back to its own effect' : '';
  $('#charBtn').textContent = '▶ Bring to life';
  $('#charBtn').classList.remove('on');
  $('#charNow').textContent = 'Asleep.';
  $('#charNow').classList.remove('on');
}
function startCharacter() {
  if (!S.motions || !S.poses) return log('Motion library not loaded yet', 'warn');
  if (headTrack.on) setHeadTrack(false);
  if (S.ball?.on) setBall(false);
  setAim(false);
  character = new Character({ poses: S.poses, motions: S.motions }, () => S.limits);
  Object.assign(character.p, charParams());
  character.heading = clamp(S.target.base_yaw_joint ?? 0, -1.2, 1.2);
  charLights = new CharacterLights(character, S.leds?.count || 28);
  charAudio = new CharacterAudio(character);
  charAudio.start(); // we're inside the button click, so the browser allows audio
  applyAudioPrefs();
  charLights.onPop = (u) => charAudio.pop(u);
  const gen = (q) => {
    const { label, queue } = character.next(q);
    $('#charNow').textContent = '● ' + label;
    $('#playName').textContent = 'Character · ' + label;
    return queue;
  };
  const first = gen({ ...S.target });
  play(first, 'Character', { gen, overlay: (t) => character.overlay(t), onStop: charStopped, kind: 'character' });
  $('#playName').textContent = 'Character · ' + character.activity;
  $('#charBtn').textContent = '■ Stop';
  $('#charBtn').classList.add('on');
  $('#charNow').classList.add('on');
  log('Character mode on: Orion is improvising' + (S.live && S.connected ? ' (Live: the real robot performs too)' : ''));
}
$('#charBtn').onclick = () => (S.player?.kind === 'character' ? (stopAll(), log('Character mode off')) : startCharacter());
renderCharSliders();

// ------------------------------------------------------------------ timeline
let keyframes = store.get('timeline', []);
function buildTimeline() {
  const list = $('#kfList');
  list.innerHTML = '';
  if (!keyframes.length) list.innerHTML = '<div class="muted">No keyframes yet.</div>';
  keyframes.forEach((k, i) => {
    const el = document.createElement('div');
    el.className = 'item kf';
    el.innerHTML = `<b>${i + 1}</b>
      <span class="muted" title="${JOINT_ORDER.map((j) => `${LABEL[j]} ${deg(k.q[j]).toFixed(0)}°`).join('\n')}">${JOINT_ORDER.map((j) => deg(k.q[j]).toFixed(0)).join(' / ')}</span>
      <input type="number" min="0.1" step="0.1" value="${k.duration}" title="seconds to reach this keyframe" />
      <select><option value="settle">settle</option><option value="through">through</option></select>
      <span><button class="small x go" title="go to">↦</button><button class="small x up" title="overwrite with current pose">⟳</button><button class="small x del" title="delete">✕</button></span>`;
    const [dur, arr] = [el.querySelector('input'), el.querySelector('select')];
    arr.value = k.arrival;
    dur.onchange = () => { k.duration = Math.max(0.1, +dur.value); save(); };
    arr.onchange = () => { k.arrival = arr.value; save(); };
    el.querySelector('.go').onclick = () => goPose(k.q, `keyframe ${i + 1}`);
    el.querySelector('.up').onclick = () => { k.q = { ...S.target }; save(true); };
    el.querySelector('.del').onclick = () => { keyframes.splice(i, 1); save(true); };
    list.append(el);
  });
  function save(rerender) { store.set('timeline', keyframes); if (rerender) buildTimeline(); }
}
$('#kfAdd').onclick = () => { keyframes.push({ q: { ...S.target }, duration: 1.0, arrival: 'settle' }); store.set('timeline', keyframes); buildTimeline(); };
$('#kfClear').onclick = () => { if (confirm('Clear all keyframes?')) { keyframes = []; store.set('timeline', keyframes); buildTimeline(); } };
$('#kfPlay').onclick = () => {
  if (S.player) return stopAll();
  if (!keyframes.length) return log('Add some keyframes first', 'warn');
  const first = keyframes[0].q;
  const pts = keyframes.map((k, i) => ({ t: 0, q: k.q, settle: k.arrival !== 'through' || i === keyframes.length - 1, d: k.duration }));
  let t = 0;
  const body = [{ t: 0, q: { ...first }, settle: true }];
  for (let i = 1; i < pts.length; i++) { t += pts[i].d; body.push({ t, q: pts[i].q, settle: pts[i].settle }); }
  const queue = [moveTo({ ...S.target }, first, speedLimit())];
  if (body.length > 1) queue.push(new Trajectory(body, 'timeline'));
  play(queue, `timeline · ${keyframes.length} keyframes`, { loop: $('#kfLoop').checked });
  $('#kfPlay').textContent = '■ Stop';
};
$('#kfExport').onclick = () => download('orion-timeline.json', { format: 'orion-dashboard-timeline', joints: JOINT_ORDER, keyframes });
$('#kfImport').onchange = async (e) => {
  const f = e.target.files[0];
  if (!f) return;
  try {
    const d = JSON.parse(await f.text());
    keyframes = d.keyframes || d;
    store.set('timeline', keyframes);
    buildTimeline();
    log(`Imported ${keyframes.length} keyframes`);
  } catch (err) { log('Import failed: ' + err.message, 'err'); }
  e.target.value = '';
};
function download(name, obj) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([JSON.stringify(obj, null, 1)], { type: 'application/json' }));
  a.download = name;
  a.click();
}

// ------------------------------------------------------------------ recording
let takes = store.get('takes', []);
$('#recBtn').onclick = () => {
  if (S.rec) {
    const take = { name: `take ${takes.length + 1}`, date: Date.now(), samples: S.rec.samples, src: S.rec.src };
    S.rec = null;
    $('#recBtn').classList.remove('on');
    $('#recBtn').textContent = '● Record';
    if (take.samples.length < 5) return log('Take too short', 'warn');
    takes.unshift(take);
    store.set('takes', takes);
    buildTakes();
    log(`Saved ${take.name}: ${take.samples.at(-1).t.toFixed(1)} s from ${take.src}`, 'ok');
  } else {
    const src = S.connected && JOINT_ORDER.some((j) => S.info[j]?.online) ? 'robot' : 'simulation';
    S.rec = { t0: performance.now(), samples: [], src, last: 0 };
    $('#recBtn').classList.add('on');
    $('#recBtn').textContent = '■ Stop';
    log(`Recording from ${src}…`);
  }
};
function tickRecord(now, actual) {
  if (!S.rec || now - S.rec.last < 33) return;
  S.rec.last = now;
  const t = (now - S.rec.t0) / 1000;
  S.rec.samples.push({ t: +t.toFixed(3), q: Object.fromEntries(JOINT_ORDER.map((j) => [j, +actual[j].toFixed(4)])) });
  $('#recInfo').textContent = `${t.toFixed(1)} s · ${S.rec.samples.length} samples`;
}
function buildTakes() {
  const list = $('#takeList');
  list.innerHTML = takes.length ? '' : '<div class="muted">No takes yet.</div>';
  takes.forEach((tk, i) => {
    const el = document.createElement('div');
    el.className = 'item';
    el.innerHTML = `<span class="meta">${tk.samples.at(-1).t.toFixed(1)} s · ${tk.src}</span><div class="n"><span class="nm">${tk.name}</span></div>
      <div class="row"><button class="small p">▶ Play</button><button class="small l">⟲ Loop</button><button class="small r">Rename</button><button class="small e">Export</button><button class="small d">✕</button></div>`;
    const start = (loop) => {
      const rec = new Recording(tk.samples, tk.name);
      play([moveTo({ ...S.target }, tk.samples[0].q, speedLimit()), rec], tk.name, { loop, el });
    };
    el.querySelector('.p').onclick = (e) => { e.stopPropagation(); start(false); };
    el.querySelector('.l').onclick = (e) => { e.stopPropagation(); start(true); };
    el.querySelector('.r').onclick = (e) => { e.stopPropagation(); const n = prompt('Name', tk.name); if (n) { tk.name = n; store.set('takes', takes); buildTakes(); } };
    el.querySelector('.e').onclick = (e) => { e.stopPropagation(); download(`orion-${tk.name.replace(/\W+/g, '_')}.json`, tk); };
    el.querySelector('.d').onclick = (e) => { e.stopPropagation(); takes.splice(i, 1); store.set('takes', takes); buildTakes(); };
    list.append(el);
  });
}

// ------------------------------------------------------------------ lamp light
function kelvinToRGB(k) {
  const t = k / 100;
  const r = t <= 66 ? 255 : 329.698727446 * Math.pow(t - 60, -0.1332047592);
  const g = t <= 66 ? 99.4708025861 * Math.log(t) - 161.1195681661 : 288.1221695283 * Math.pow(t - 60, -0.0755148492);
  const b = t >= 66 ? 255 : t <= 19 ? 0 : 138.5177312231 * Math.log(t - 10) - 305.0447927307;
  return new THREE.Color(clamp(r, 0, 255) / 255, clamp(g, 0, 255) / 255, clamp(b, 0, 255) / 255);
}
function applyLight() {
  const k = +$('#lightTemp').value;
  $('#lightTempVal').textContent = `${k} K`;
  const c = kelvinToRGB(k);
  const on = (cine ? +$('#lightInt').value * cine.light : S.light ? +$('#lightInt').value : 0) * (S.lightGain ?? 1);
  if (spot) {
    spot.color.copy(c);
    spot.intensity = on * 9;
    spot.angle = THREE.MathUtils.degToRad(+$('#lightAngle').value);
  }
  for (const m of lampMats) { m.emissive.copy(c); m.emissiveIntensity = 0.15 + on * 2.2; }
  const room = +$('#roomLight').value;
  const roomK = cine ? cine.room : 1;
  hemi.intensity = (0.15 + room * 1.2) * roomK;
  key.intensity = room * 3.2 * roomK;
}
for (const id of ['#lightTemp', '#lightInt', '#lightAngle', '#roomLight']) $(id).addEventListener('input', applyLight);

// ------------------------------------------------------------------ aim (look-at IK)
const aimMarker = new THREE.Group();
{
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.012, 0.016, 40), new THREE.MeshBasicMaterial({ color: 0xa94138, side: THREE.DoubleSide }));
  ring.rotation.x = -Math.PI / 2;
  const dot = new THREE.Mesh(new THREE.SphereGeometry(0.004, 12, 8), new THREE.MeshBasicMaterial({ color: 0xa94138 }));
  aimMarker.add(ring, dot);
  aimMarker.visible = false;
  scene.add(aimMarker);
}
function setAim(on) {
  if (on && S.ball?.on) setBall(false);
  S.aim.on = on;
  $('#aimBtn').classList.toggle('on', on);
  canvas.style.cursor = on ? 'crosshair' : '';
  if (!on) { S.aim.follow = false; $('#followBtn').classList.remove('on'); S.aim.active = false; }
}
const ray = new THREE.Raycaster();
const ndc = new THREE.Vector2();
function pickDesk(ev) {
  const r = canvas.getBoundingClientRect();
  ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(ndc, camera);
  const hit = ray.intersectObjects([desk, ...props.children], false)[0];
  return hit ? hit.point.clone() : null;
}
let downAt = null;
canvas.addEventListener('pointerdown', (e) => (downAt = [e.clientX, e.clientY]));
canvas.addEventListener('pointerup', (e) => {
  if (!S.aim.on || !downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 5) return;
  const p = pickDesk(e);
  if (p) aimAt(p);
});
canvas.addEventListener('pointermove', (e) => {
  if (S.aim.on && S.aim.follow && !e.buttons) { const p = pickDesk(e); if (p) aimAt(p, true); }
});
function aimAt(p, quiet) {
  if (S.player) stopAll();
  S.aim.point = p;
  S.aim.active = true;
  aimMarker.position.copy(p).y += 0.001;
  aimMarker.visible = true;
  if (!quiet) log(`Aim at (${p.x.toFixed(2)}, ${p.z.toFixed(2)}) m`);
}
function tickAim() {
  if (!S.aim.active || !S.aim.point) return;
  // IK runs in URDF frame: world = ikWorld (same transform as the visual robot)
  const { q, error } = ik.solve({ ...S.target }, S.aim.point, S.poses.home.positions, JOINT_ORDER, 25);
  for (const j of JOINT_ORDER) S.target[j] += (q[j] - S.target[j]) * 0.18;
  $('#aimInfo').textContent = `pointing error ${deg(Math.acos(clamp(1 - error, -1, 1))).toFixed(1)}°`;
}

// ------------------------------------------------------------------ IK ball
// A ball you drag around the scene. In "look" mode the light points at it, in "reach" mode the
// lamp head moves to it. It always drives the simulation; the real robot only follows when
// "Real robot follows" is on (the bridge still enforces limits and the speed cap).
const ball = new THREE.Group();
const ballMat = new THREE.MeshStandardMaterial({ color: 0x024943, emissive: 0x01241f, roughness: 0.35 }); // Tropical Forrest; Rum Punch when the real robot follows // Silverbird; Holy Canoli when the real robot follows
const ballMesh = new THREE.Mesh(new THREE.SphereGeometry(0.018, 32, 20), ballMat);
ballMesh.castShadow = true;
const ballStem = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, -1, 0)]),
  new THREE.LineDashedMaterial({ color: 0x024943, dashSize: 0.006, gapSize: 0.005, transparent: true, opacity: 0.7 }));
const ballFoot = new THREE.Mesh(new THREE.RingGeometry(0.01, 0.014, 32), new THREE.MeshBasicMaterial({ color: 0x024943, side: THREE.DoubleSide, transparent: true, opacity: 0.7 }));
ballFoot.rotation.x = -Math.PI / 2;
ball.add(ballMesh);
scene.add(ball, ballStem, ballFoot);
ball.visible = ballStem.visible = ballFoot.visible = false;
const BALL_LIMITS = { r: 0.6, yMin: 0.02, yMax: 0.6 };
function placeBall(p) {
  const r = Math.hypot(p.x, p.z);
  if (r > BALL_LIMITS.r) { p.x *= BALL_LIMITS.r / r; p.z *= BALL_LIMITS.r / r; }
  p.y = clamp(p.y, BALL_LIMITS.yMin, BALL_LIMITS.yMax);
  ball.position.copy(p);
  ballFoot.position.set(p.x, 0.0015, p.z);
  ballStem.position.copy(p);
  ballStem.scale.set(1, p.y - 0.0015, 1);
  ballStem.computeLineDistances();
}
function updateBallButtons() {
  $('#ballBtn').classList.toggle('on', S.ball.on);
  $('#ballModeBtn').disabled = $('#ballFollowBtn').disabled = !S.ball.on;
  $('#ballModeBtn').textContent = S.ball.mode === 'reach' ? 'Reach' : 'Look';
  $('#ballFollowBtn').classList.toggle('on', S.ball.follow);
  $('#ballFollowBtn').textContent = S.ball.follow ? 'Following' : 'Follow';
  $('#ballGroup').hidden = !S.ball.on;
  updateRecButtons();
}
function setBall(on) {
  S.ball.on = on;
  ball.visible = ballStem.visible = ballFoot.visible = on;
  if (on) {
    setAim(false);
    if (S.player) stopAll();
    // start just in front of where the light is pointing
    const p = new THREE.Vector3(), d = new THREE.Vector3();
    if (robot) {
      robot.links.light_frame.getWorldPosition(p);
      d.set(0, 0, 1).transformDirection(robot.links.light_frame.matrixWorld);
      placeBall(p.addScaledVector(d, 0.22));
    } else placeBall(new THREE.Vector3(0, 0.15, 0.25));
    S.ball.drive = true;
    log(`IK ball on (${S.ball.mode} mode). Drag it; Shift+drag for height. ${S.ball.follow ? 'The real robot follows it.' : 'Simulation only until you turn on "Real robot follows".'}`);
  } else {
    if (ballRec.state !== 'idle') stopBallRec();
    if (S.ball.drive && !S.ball.follow && S.connected) syncFromRobot(true);
    S.ball.drive = false;
    if (S.ball.follow) { S.ball.follow = false; log('IK ball off; real robot holds its position'); }
  }
  updateBallButtons();
}
$('#ballBtn').onclick = () => setBall(!S.ball.on);
$('#ballModeBtn').onclick = () => { S.ball.mode = S.ball.mode === 'look' ? 'reach' : 'look'; S.ball.drive = true; updateBallButtons(); };
$('#ballFollowBtn').onclick = () => {
  S.ball.follow = !S.ball.follow;
  updateBallButtons();
  if (!S.ball.follow) return log('Real robot stopped following the ball; it holds where it is', 'warn');
  const powered = JOINT_ORDER.filter((j) => S.info[j]?.online && S.info[j].torque);
  if (!S.connected) log('Real robot follows the ball once you connect to the bridge', 'warn');
  else if (!powered.length) log('Following is on, but no motor has torque: press "Torque on" to let the real robot move', 'warn');
  else log(`Real robot now follows the ball (${powered.length}/5 powered joints, speed-limited by the bridge)`, 'ok');
  if (S.connected && !S.live) { S.live = true; $('#liveToggle').checked = true; }
  S.ball.drive = true;
};

// dragging: plain drag moves across the horizontal plane at the ball's height; Shift+drag moves vertically
const dragPlane = new THREE.Plane(), dragHit = new THREE.Vector3(), dragOffset = new THREE.Vector3();
let ballDrag = null;
function rayFrom(e) {
  const r = canvas.getBoundingClientRect();
  ndc.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(ndc, camera);
}
function setDragPlane(vertical) {
  if (vertical) {
    const n = new THREE.Vector3().subVectors(camera.position, ball.position).setY(0);
    if (n.lengthSq() < 1e-6) n.set(0, 0, 1);
    dragPlane.setFromNormalAndCoplanarPoint(n.normalize(), ball.position);
  } else dragPlane.setFromNormalAndCoplanarPoint(new THREE.Vector3(0, 1, 0), ball.position);
}
canvas.addEventListener('pointerdown', (e) => {
  if (!S.ball.on || e.button !== 0) return;
  rayFrom(e);
  if (!ray.intersectObject(ballMesh, false).length) return;
  e.stopImmediatePropagation(); // keep the orbit camera still while dragging the ball
  controls.enabled = false;
  canvas.setPointerCapture(e.pointerId);
  setDragPlane(e.shiftKey);
  ray.ray.intersectPlane(dragPlane, dragHit);
  dragOffset.subVectors(ball.position, dragHit);
  ballDrag = { id: e.pointerId, vertical: e.shiftKey };
  if (S.player) stopAll();
  if (ballRec.state === 'loop') { stopBallRec(); log('Loop stopped: you grabbed the ball'); }
  S.ball.drive = true;
  canvas.style.cursor = 'grabbing';
}, { capture: true });
canvas.addEventListener('pointermove', (e) => {
  if (!S.ball.on) return;
  rayFrom(e);
  if (!ballDrag) { canvas.style.cursor = ray.intersectObject(ballMesh, false).length ? 'grab' : (S.aim.on ? 'crosshair' : ''); return; }
  if (e.shiftKey !== ballDrag.vertical) { // switch plane mid-drag when Shift changes
    ballDrag.vertical = e.shiftKey; setDragPlane(e.shiftKey);
    ray.ray.intersectPlane(dragPlane, dragHit); dragOffset.subVectors(ball.position, dragHit);
  }
  if (ray.ray.intersectPlane(dragPlane, dragHit)) {
    const p = dragHit.clone().add(dragOffset);
    if (!ballDrag.vertical) p.y = ball.position.y; else { p.x = ball.position.x; p.z = ball.position.z; }
    placeBall(p);
  }
});
function endBallDrag(e) {
  if (!ballDrag || e.pointerId !== ballDrag.id) return;
  ballDrag = null;
  controls.enabled = true;
  canvas.style.cursor = 'grab';
}
canvas.addEventListener('pointerup', endBallDrag);
canvas.addEventListener('pointercancel', endBallDrag);
canvas.addEventListener('dblclick', (e) => {
  if (!S.ball.on) return;
  const p = pickDesk(e);
  if (!p) return;
  p.y = Math.max(ball.position.y, 0.08);
  placeBall(p);
  S.ball.drive = true;
});

function tickBall() {
  if (!S.ball.on || !S.ball.drive || !ik) return;
  const target = ball.position;
  const { q, error } = ik.solve({ ...S.target }, target, S.poses.home.positions, JOINT_ORDER, 25, S.ball.mode);
  const kFollow = 1 - Math.pow(0.8, ballSpeed()); // the simulated arm keeps up with a faster ball
  for (const j of JOINT_ORDER) S.target[j] += (q[j] - S.target[j]) * kFollow;
  const info = S.ball.mode === 'reach'
    ? `reach error ${(ik.reachError(S.target, target) * 100).toFixed(1)} cm`
    : `pointing error ${deg(Math.acos(clamp(1 - error, -1, 1))).toFixed(1)}°`;
  $('#aimInfo').textContent = info + (S.ball.follow ? ' · real robot following' : ' · simulation only');
  ballMat.emissive.setHex(S.ball.follow ? 0x4a1712 : 0x01241f);
  ballMat.color.setHex(S.ball.follow ? 0xa94138 : 0x024943);
}

// ------------------------------------------------------------------ IK ball recorder
// A take is the ball's path over time (+ Look/Reach mode). Replaying moves the ball itself, so the
// IK, the ghost and "Real robot follows" behave exactly as when you drag it by hand.
const TAKES_KEY = 'orion.ballTakes';
const ballRec = { state: 'idle', take: null, t: 0, armed: false, startPos: null };
const GLIDE = 0.8; // seconds to glide from the last point back to the first when looping
function loadTakes() { try { return JSON.parse(localStorage.getItem(TAKES_KEY)) || []; } catch { return []; } }
function saveTakes(list) { localStorage.setItem(TAKES_KEY, JSON.stringify(list)); }
function refreshTakes(selectName) {
  const list = loadTakes(), sel = $('#ballTakes');
  sel.innerHTML = list.length ? '' : '<option value="">no takes yet</option>';
  for (const tk of list) {
    const o = document.createElement('option');
    o.value = tk.name; o.textContent = `${tk.name} · ${tk.dur.toFixed(1)}s`;
    sel.append(o);
  }
  if (selectName) sel.value = selectName;
  updateRecButtons();
}
function selectedTake() { return loadTakes().find((t) => t.name === $('#ballTakes').value) || null; }
function updateRecButtons() {
  $('#ballRecBar').hidden = !S.ball.on;
  $('#ballSpeedBar').hidden = !S.ball.on;
  const rec = ballRec.state === 'rec', loop = ballRec.state === 'loop', has = !!selectedTake();
  $('#ballRecBtn').classList.toggle('on', rec);
  $('#ballRecBtn').textContent = rec ? (ballRec.armed ? 'Stop · ' + ballRec.t.toFixed(1) + 's' : 'Move the ball…') : 'Record';
  $('#ballLoopBtn').classList.toggle('on', loop);
  $('#ballLoopBtn').textContent = loop ? 'Stop loop' : 'Loop';
  $('#ballLoopBtn').disabled = rec || !has;
  $('#ballRecBtn').disabled = loop;
  $('#ballTakeDel').disabled = rec || loop || !has;
  $('#ballTakes').disabled = rec;
}
function startBallRec() {
  if (!S.ball.on) setBall(true);
  ballRec.state = 'rec'; ballRec.armed = false; ballRec.t = 0;
  ballRec.startPos = ball.position.clone();
  ballRec.take = { mode: S.ball.mode, pts: [] };
  log('Recording: drag the ball. The clock starts when the ball first moves; click ⏹ to finish');
  updateRecButtons();
}
function finishBallRec() {
  const tk = ballRec.take;
  ballRec.state = 'idle';
  if (!tk || tk.pts.length < 5) { log('Nothing recorded: the ball never moved', 'warn'); return updateRecButtons(); }
  const list = loadTakes();
  let i = list.length + 1;
  while (list.some((t) => t.name === 'Take ' + i)) i++;
  const take = { name: 'Take ' + i, mode: tk.mode, dur: tk.pts.at(-1)[0], pts: tk.pts, at: Date.now() };
  list.push(take);
  saveTakes(list);
  refreshTakes(take.name);
  log(`Saved ${take.name} (${take.dur.toFixed(1)} s). Press ▶ Loop to replay it`, 'ok');
}
function startBallLoop() {
  const tk = selectedTake();
  if (!tk) return;
  if (!S.ball.on) setBall(true);
  if (S.player) stopAll();
  ballRec.state = 'loop'; ballRec.take = tk; ballRec.t = 0; ballRec.loops = 0;
  ballRec.glideFrom = ball.position.clone(); ballRec.lead = GLIDE; // glide from wherever the ball is to the start
  S.ball.mode = tk.mode; S.ball.drive = true;
  log(`Looping ${tk.name} (${tk.mode} mode)${S.ball.follow && S.connected ? ', the real robot follows' : ', simulation only unless "Real robot follows" is on'}`);
  updateBallButtons();
}
function stopBallRec() {
  if (ballRec.state === 'rec') return finishBallRec();
  ballRec.state = 'idle';
  updateRecButtons();
}
function samplePath(pts, t, out) {
  let lo = 0, hi = pts.length - 1;
  if (t <= pts[0][0]) return out.set(pts[0][1], pts[0][2], pts[0][3]);
  if (t >= pts[hi][0]) return out.set(pts[hi][1], pts[hi][2], pts[hi][3]);
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (pts[m][0] <= t) lo = m; else hi = m; }
  const a = pts[lo], b = pts[hi], u = (t - a[0]) / (b[0] - a[0] || 1);
  return out.set(a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u, a[3] + (b[3] - a[3]) * u);
}
const _recP = new THREE.Vector3(), _recQ = new THREE.Vector3();
const smooth = (u) => u * u * (3 - 2 * u);
function tickBallRec(dt) {
  if (ballRec.state === 'rec') {
    const tk = ballRec.take, p = ball.position;
    if (!ballRec.armed) {
      if (p.distanceTo(ballRec.startPos) < 0.002) return;
      ballRec.armed = true; ballRec.t = 0;
      tk.pts.push([0, ...ballRec.startPos.toArray().map((v) => +v.toFixed(4))]);
    }
    ballRec.t += dt;
    if (ballRec.t - tk.pts.at(-1)[0] >= 1 / 30) tk.pts.push([+ballRec.t.toFixed(3), ...p.toArray().map((v) => +v.toFixed(4))]);
    tk.mode = S.ball.mode;
    if ((ballRec._ui = (ballRec._ui || 0) + dt) > 0.1) { ballRec._ui = 0; updateRecButtons(); }
  } else if (ballRec.state === 'loop') {
    const tk = ballRec.take, pts = tk.pts;
    if (ballRec.lead > 0) { // gliding back to the first point
      ballRec.lead -= dt;
      samplePath(pts, 0, _recQ);
      placeBall(_recP.copy(ballRec.glideFrom).lerp(_recQ, smooth(1 - Math.max(0, ballRec.lead) / GLIDE)));
    } else {
      ballRec.t += dt * ballSpeed();
      if (ballRec.t >= tk.dur) {
        ballRec.loops++;
        ballRec.t = 0;
        ballRec.glideFrom = samplePath(pts, tk.dur, new THREE.Vector3());
        // only glide if the take doesn't already end where it starts
        ballRec.lead = ballRec.glideFrom.distanceTo(samplePath(pts, 0, _recQ)) > 0.01 ? GLIDE : 0;
      }
      placeBall(samplePath(pts, ballRec.t, _recP));
    }
    S.ball.drive = true;
    $('#ballLoopBtn').textContent = `Stop loop · ${ballRec.loops + 1}`;
  }
}
// Ball speed: scales controller movement, loop replay and the real arm's speed limit (bridge caps it at 4 rad/s)
const BASE_ARM_SPEED = 1.5;
const ballSpeed = () => +$('#ballSpeed').value;
function applyBallSpeed(quiet) {
  const k = ballSpeed();
  $('#ballSpeedVal').textContent = k + '×';
  store.set('ballSpeed', k);
  const arm = Math.min(7, BASE_ARM_SPEED * k); // the bridge caps it at 7 rad/s too
  $('#speed').value = arm; $('#speedVal').textContent = arm.toFixed(1);
  send({ type: 'config', maxVel: arm });
  if (!quiet) log(`Ball speed ${k}×: real arm up to ${arm.toFixed(1)} rad/s`);
}
$('#ballSpeed').value = store.get('ballSpeed', 1);
$('#ballSpeedVal').textContent = ballSpeed() + '×';
$('#ballSpeed').oninput = () => applyBallSpeed(true);
$('#ballSpeed').onchange = () => applyBallSpeed(false);
$('#ballRecBtn').onclick = () => (ballRec.state === 'rec' ? finishBallRec() : startBallRec());
$('#ballLoopBtn').onclick = () => (ballRec.state === 'loop' ? stopBallRec() : startBallLoop());
$('#ballTakes').onchange = () => updateRecButtons();
$('#ballTakeDel').onclick = () => {
  const tk = selectedTake();
  if (!tk || !confirm(`Delete ${tk.name}?`)) return;
  saveTakes(loadTakes().filter((t) => t.name !== tk.name));
  refreshTakes();
  log(`Deleted ${tk.name}`);
};
refreshTakes();

// ------------------------------------------------------------------ head tracking (laptop webcam)
// Your head drives the robot: turning -> base yaw, nodding -> head pitch, tilting -> head roll,
// moving closer -> shoulder leans in. Smoothed, relative to the pose you have when tracking starts.
const tracker = new HeadTracker($('#trackVideo'));
const headTrack = { on: false, neutral: null, f: null, base: null, lost: 0 };
const trackOv = $('#trackOverlay').getContext('2d');
async function setHeadTrack(on) {
  if (on === headTrack.on) return;
  headTrack.on = on;
  $('#trackBtn').classList.toggle('on', on);
  $('#trackPanel').classList.toggle('on', on);
  $('#trackHelp').textContent = '';
  if (!on) {
    tracker.stop();
    headTrack.audio?.stop();
    S.lightGain = 1;
    $('#trackMood').textContent = '';
    $('#trackStatus').textContent = 'off';
    if (S.connected) syncFromRobot(true);
    return log('Head tracking off');
  }
  if (S.player) stopAll();
  if (S.ball?.on) setBall(false);
  setAim(false);
  headTrack.neutral = null; headTrack.f = null;
  // alive layer (+ its own lights and voice); audio must start inside this click
  headTrack.life = new HeadLife();
  headTrack.lights = new CharacterLights(headTrack.life.charLike(), S.leds?.count || 28);
  headTrack.audio = new CharacterAudio(headTrack.life.charLike());
  headTrack.audio.start();
  headTrack.audio.music = false;
  headTrack.audio.setMuted(!$('#charSound').checked);
  headTrack.audio.setVolume(+$('#charVol').value);
  headTrack.lights.onPop = (u) => headTrack.audio.pop(u);
  headTrack.ledSent = 0;
  headTrack.base = { ...S.poses?.home?.positions, ...{} };
  for (const j of JOINT_ORDER) if (headTrack.base[j] == null) headTrack.base[j] = S.target[j];
  try {
    await tracker.start((m) => ($('#trackStatus').textContent = m));
    if (!headTrack.on) return tracker.stop();
    log('Head tracking on: look straight at the screen, the robot copies your head' + (S.live && S.connected ? ' (Live: the real robot moves too)' : ' (simulation; turn on Live + Torque for the real robot)'));
  } catch (err) {
    const insecure = err.message === 'insecure';
    $('#trackStatus').textContent = 'camera unavailable';
    $('#trackHelp').innerHTML = insecure
      ? 'Browsers only allow the camera on <b>localhost</b> or https. Open the dashboard from your laptop instead: run <code>node serve.js</code> in the orion_dashboard folder, then open <b>http://localhost:5181</b>. It still connects to Orion.'
      : `Camera error: ${err.message}. Check that no other app is using it and that this page is allowed to use the camera.`;
    log(insecure ? 'Head tracking needs the dashboard opened from localhost (see the panel)' : 'Camera error: ' + err.message, 'warn');
    headTrack.on = false;
    $('#trackBtn').classList.remove('on');
    setTimeout(() => { if (!headTrack.on) $('#trackPanel').classList.add('on'); }, 0);
  }
}
$('#trackBtn').onclick = () => {
  if (headTrack.on) return setHeadTrack(false);
  if ($('#trackPanel').classList.contains('on')) return $('#trackPanel').classList.remove('on'); // close the help
  setHeadTrack(true);
};
$('#trackCenter').onclick = () => { headTrack.neutral = null; log('Head tracking recentred'); };
function drawFace(r) {
  const c = trackOv.canvas;
  trackOv.clearRect(0, 0, c.width, c.height);
  if (!r) return;
  trackOv.fillStyle = 'rgba(255,181,71,.8)';
  for (let i = 0; i < r.pts.length; i += 6) trackOv.fillRect(r.pts[i].x * c.width - 1, r.pts[i].y * c.height - 1, 2, 2);
}
function tickHead(dt) {
  if (!headTrack.on || !tracker.running) return;
  const now = performance.now();
  const r = tracker.update(now);
  drawFace(r);
  const alive = $('#trackAlive').checked && headTrack.life;
  if (!r) {
    headTrack.lost += dt;
    $('#trackStatus').textContent = headTrack.lost > 0.5 ? (alive && headTrack.lost > 1.2 ? 'looking for you…' : 'no face found') : 'tracking';
    if (alive) applyLife(dt, now, null, null);
    return; // otherwise hold the last pose while the face is lost
  }
  headTrack.lost = 0;
  $('#trackStatus').textContent = 'tracking';
  if (!headTrack.neutral) headTrack.neutral = { ...r };
  const n = headTrack.neutral, g = +$('#trackGain').value, m = $('#trackMirror').checked ? 1 : -1;
  const raw = {
    yaw: (r.yaw - n.yaw) * g * m + (n.x - r.x) * 1.6 * g * m, // turning your head + moving sideways
    pitch: (r.pitch - n.pitch) * g,
    roll: -(r.roll - n.roll) * g * m,
    lean: $('#trackLean').checked ? Math.max(-0.5, Math.min(0.6, (r.size / n.size - 1))) : 0,
  };
  // smoothing (time constant ~0.12 s): steady but still lively
  const k = 1 - Math.exp(-dt / 0.12);
  if (!headTrack.f) headTrack.f = { ...raw };
  for (const key in raw) headTrack.f[key] += (raw[key] - headTrack.f[key]) * k;
  const f = headTrack.f, b = headTrack.base;
  const goal = {
    base_yaw_joint: b.base_yaw_joint + f.yaw,
    head_pitch_joint: b.head_pitch_joint + f.pitch,
    head_roll_joint: b.head_roll_joint + f.roll,
    shoulder_pitch_joint: b.shoulder_pitch_joint + f.lean * 0.5,
    elbow_pitch_joint: b.elbow_pitch_joint + f.lean * 0.25,
  };
  if (alive) applyLife(dt, now, r, goal);
  else { Object.assign(S.target, goal); S.lightGain = 1; }
  $('#aimInfo').textContent = `head: turn ${deg(f.yaw).toFixed(0)}°, nod ${deg(f.pitch).toFixed(0)}°, tilt ${deg(f.roll).toFixed(0)}°`;
}

/** Run the alive layer: springy follow + reactions -> targets, light blink, LEDs and voice. */
function applyLife(dt, now, face, goal) {
  const life = headTrack.life;
  life.liveliness = +$('#trackLively').value;
  const q = life.update(dt, face, goal, headTrack.base);
  for (const j of JOINT_ORDER) S.target[j] = clamp(q[j], ...S.limits[j]);
  S.lightGain = life.light;
  $('#trackMood').textContent = life.move === 'watch' ? '' : '● ' + life.move;
  if (life.events.length && !life.events.every((e) => e === 'blink')) log('Lamp: ' + life.move);
  life.charLike();
  const px = headTrack.lights.render(now / 1000, dt, S.target);
  headTrack.audio.setMuted(!$('#charSound').checked);
  headTrack.audio.tick();
  if (S.connected && $('#charLeds').checked && now - headTrack.ledSent > 33) {
    const k = life.light;
    send({ type: 'leds_frame', px: toHex(px.map((c) => c.map((v) => Math.round(v * k)))), hold: 0.6 });
    headTrack.ledSent = now;
  }
}

// ------------------------------------------------------------------ cinematic mode
let cine = null, cineSaved = null, cineLed = 0;
function aimAt3D(point, from) {
  const q0 = { ...S.poses.home.positions, ...from };
  const { q } = ik.solve(q0, point, S.poses.home.positions, JOINT_ORDER, 60, 'look');
  for (const j of JOINT_ORDER) q[j] = clamp(q[j], ...S.limits[j]);
  return q;
}
function startCinematic() {
  if (!robot || !ik || !S.poses) return log('Robot not loaded yet', 'warn');
  if (headTrack.on) setHeadTrack(false);
  if (S.ball?.on) setBall(false);
  setAim(false);
  cineSaved = { pos: camera.position.clone(), target: controls.target.clone(), fov: camera.fov };
  cine = new Director({ aim: aimAt3D, poses: S.poses, camera });
  controls.enabled = false;
  $('#stage').classList.add('cine');
  $('#cineBtn').classList.add('on');
  const gen = () => {
    const shot = cine.nextShot();
    cine.begin(shot, performance.now());
    const tr = new Trajectory(compileMotion({ keyframes: shot.arm }, { ...S.target }, S.poses.home.positions, S.poses, 1), shot.name);
    $('#cineTitle').classList.remove('on');
    setTimeout(() => { if (cine) { $('#cineTitle').textContent = shot.title; $('#cineTitle').classList.add('on'); } }, 350);
    setTimeout(() => $('#cineTitle').classList.remove('on'), Math.max(1200, shot.dur * 1000 - 1600));
    return [tr];
  };
  play(gen(), 'Cinematic', { gen, onStop: endCinematic, kind: 'cinematic' });
  log('Cinematic mode: press M or ✕ Exit to leave' + (S.live && S.connected ? '. Live: the real robot performs too' : ''));
}
function endCinematic() {
  if (!cine) return;
  cine = null;
  $('#stage').classList.remove('cine');
  $('#cineBtn').classList.remove('on');
  $('#cineTitle').classList.remove('on');
  if (cineSaved) {
    camera.position.copy(cineSaved.pos); controls.target.copy(cineSaved.target);
    camera.fov = cineSaved.fov; camera.updateProjectionMatrix();
  }
  controls.enabled = true;
}
$('#cineBtn').onclick = () => (cine ? stopAll() : startCinematic());
$('#cineExit').onclick = () => stopAll();
const _cineHead = new THREE.Vector3(), _cineDir = new THREE.Vector3(), _cineSpot = new THREE.Vector3();
function tickCine(now) {
  robot.links.light_frame.getWorldPosition(_cineHead);
  _cineDir.set(0, 0, 1).transformDirection(robot.links.light_frame.matrixWorld);
  if (_cineDir.y < -0.05) _cineSpot.copy(_cineHead).addScaledVector(_cineDir, -_cineHead.y / _cineDir.y);
  else _cineSpot.copy(_cineHead).addScaledVector(_cineDir, 0.3);
  const u = cine.tick(S.player?.kind === 'cinematic' ? S.player.t : 0, now, { head: _cineHead.clone(), spotOnDesk: _cineSpot.clone(), povCam });
  const secs = cine.time || 0;
  $('#cineTime').textContent = `SHOT ${String(cine.n).padStart(2, '0')}  ·  ${secs.toFixed(1).padStart(4, '0')}s`;
  // the real LED strip glows with the lamp light
  if (S.connected && now - cineLed > 50) {
    const k = Math.min(1, cine.light), c = [255, 150, 60].map((v) => Math.round(v * k));
    send({ type: 'leds_frame', px: toHex(Array.from({ length: S.leds?.count || 28 }, () => c)), hold: 0.6 });
    cineLed = now;
  }
  return u;
}

// ------------------------------------------------------------------ keyboard + gamepad
const keys = new Set();
addEventListener('keydown', (e) => {
  if (e.target.matches('input:not([type=range]), select, textarea')) return;
  if (e.key === 'Escape') { estop(); e.preventDefault(); return; }
  keys.add(e.key);
  const n = '12345'.indexOf(e.key);
  if (n >= 0) select(JOINT_ORDER[n]);
  const k = e.key.toLowerCase();
  if (k === 'h') goPose(S.poses.home.positions, 'home');
  if (k === 'p') $('#kfPlay').click();
  if (k === 'f') setAim(!S.aim.on);
  if (k === 'b') setBall(!S.ball.on);
  if (k === 'r' && S.ball.on) $('#ballRecBtn').click();
  if (k === 'l' && S.ball.on && !$('#ballLoopBtn').disabled) $('#ballLoopBtn').click();
  if (k === 'c') $('#charBtn').click();
  if (k === 't') $('#trackBtn').click();
  if (k === 'm') $('#cineBtn').click();
  if (k === 'v') $('#povBtn').click();
  if (k === 'g') $('#ghostBtn').click();
  if (e.key.startsWith('Arrow')) e.preventDefault();
});
addEventListener('keyup', (e) => keys.delete(e.key));
let padWasConnected = false, padB = false, padA = false, padPrev = [];
const isPhone = () => matchMedia('(orientation: landscape) and (max-height: 540px)').matches;
const _fw = new THREE.Vector3(), _rt = new THREE.Vector3(), _bp = new THREE.Vector3(), _up = new THREE.Vector3(0, 1, 0);
/** Controller -> IK ball. Left stick moves it across the desk (relative to the camera), right stick up/down
 *  raises/lowers it and left/right orbits the view; triggers also raise/lower. */
function padBall(pad, dt, edge) {
  const dz = (v) => (Math.abs(v) < 0.12 ? 0 : Math.sign(v) * ((Math.abs(v) - 0.12) / 0.88) ** 1.6);
  const lx = dz(pad.axes[0] || 0), ly = dz(pad.axes[1] || 0), rx = dz(pad.axes[2] || 0), ry = dz(pad.axes[3] || 0);
  const trig = (pad.buttons[7]?.value || 0) - (pad.buttons[6]?.value || 0);
  // buttons
  if (edge(1)) estop();                                              // B: E-STOP
  if (edge(0)) $('#ballFollowBtn').click();                          // A: real robot follows
  if (edge(2)) $('#ballRecBtn').click();                             // X: record / stop
  if (edge(3) && !$('#ballLoopBtn').disabled) $('#ballLoopBtn').click(); // Y: loop / stop
  if (edge(4)) $('#ballModeBtn').click();                            // LB: Look / Reach
  if (edge(5) && robot) {                                            // RB: bring the ball back in front of the light
    robot.links.light_frame.getWorldPosition(_bp);
    _fw.set(0, 0, 1).transformDirection(robot.links.light_frame.matrixWorld);
    placeBall(_bp.addScaledVector(_fw, 0.22)); S.ball.drive = true;
  }
  if (edge(12) || edge(13)) { // d-pad up/down: previous/next take
    const sel = $('#ballTakes'), n = sel.options.length;
    if (n) { sel.selectedIndex = (sel.selectedIndex + (edge(13) ? 1 : n - 1)) % n; sel.onchange(); }
  }
  // orbit the camera
  if (rx && !cine) {
    const a = -rx * 1.6 * dt;
    camera.position.sub(controls.target).applyAxisAngle(_up, a).add(controls.target);
  }
  const lift = -ry + trig;
  if (!lx && !ly && !lift) return;
  if (ballRec.state === 'loop') { stopBallRec(); log('Loop stopped: controller took over'); }
  if (S.player) stopAll();
  camera.getWorldDirection(_fw).setY(0).normalize();
  _rt.crossVectors(_fw, _up).normalize();
  const v = 0.32 * ballSpeed(); // m/s at full stick
  _bp.copy(ball.position).addScaledVector(_rt, lx * v * dt).addScaledVector(_fw, -ly * v * dt);
  _bp.y += lift * 0.22 * ballSpeed() * dt;
  placeBall(_bp);
  S.ball.drive = true;
}
function tickInput(dt) {
  const jog = (j, v) => { if (!v) return; stopAll(); S.target[j] = clamp(S.target[j] + v * dt, ...S.limits[j]); };
  const rate = Math.min(1.5, speedLimit());
  if (keys.has('ArrowLeft')) jog(S.selected, -rate);
  if (keys.has('ArrowRight')) jog(S.selected, rate);
  if (keys.has('ArrowUp')) jog(S.selected, rate * 0.3);
  if (keys.has('ArrowDown')) jog(S.selected, -rate * 0.3);
  const pad = navigator.getGamepads?.().find((g) => g);
  if (!!pad !== padWasConnected) {
    padWasConnected = !!pad; log(pad ? `Gamepad: ${pad.id}` : 'Gamepad disconnected');
    $('#padHint').classList.toggle('pad', !!pad);
    $('#padState').textContent = pad ? '🎮 connected' : '🎮 press any button on your controller';
    if (pad && !S.ball.on && isPhone()) setBall(true);
  }
  if (!pad) return;
  if (pad.buttons.some((b) => b.pressed) || pad.axes.some((a) => Math.abs(a) > 0.3)) claimControl();
  const pressed = (i) => !!pad.buttons[i]?.pressed;
  const edge = (i) => pressed(i) && !padPrev[i];
  if (edge(9)) setBall(!S.ball.on); // Start: ball on/off
  if (S.ball.on) { padBall(pad, dt, edge); padPrev = pad.buttons.map((b) => b.pressed); return; }
  padPrev = pad.buttons.map((b) => b.pressed);
  const dz = (v) => (Math.abs(v) < 0.15 ? 0 : (v - Math.sign(v) * 0.15) / 0.85);
  jog('base_yaw_joint', dz(pad.axes[0]) * rate);
  jog('shoulder_pitch_joint', -dz(pad.axes[1]) * rate);
  jog('head_roll_joint', dz(pad.axes[2]) * rate);
  jog('elbow_pitch_joint', dz(pad.axes[3]) * rate);
  jog('head_pitch_joint', ((pad.buttons[7]?.value || 0) - (pad.buttons[6]?.value || 0)) * rate);
  const b = pad.buttons[1]?.pressed, a = pad.buttons[0]?.pressed;
  if (b && !padB) estop();
  if (a && !padA) goPose(S.poses.home.positions, 'home');
  padB = b; padA = a;
}

// ------------------------------------------------------------------ telemetry chart
const hist = [];
const chart = $('#chart'), cx = chart.getContext('2d');
function pushHist(now, actual) {
  if (hist.length && now - hist.at(-1).t < 30) return;
  hist.push({ t: now, tgt: { ...S.target }, act: { ...actual }, meas: { ...S.measured } });
  while (hist.length && now - hist[0].t > 10000) hist.shift();
}
function drawChart(now) {
  const w = chart.clientWidth, h = chart.clientHeight, dpr = devicePixelRatio;
  if (chart.width !== w * dpr || chart.height !== h * dpr) { chart.width = w * dpr; chart.height = h * dpr; }
  cx.setTransform(dpr, 0, 0, dpr, 0, 0);
  cx.clearRect(0, 0, w, h);
  const j = S.selected, [lo, hi] = S.limits[j];
  const pad = 0.06 * (hi - lo);
  const y = (v) => h - 4 - ((v - (lo - pad)) / (hi - lo + 2 * pad)) * (h - 8);
  const x = (t) => w - ((now - t) / 10000) * w;
  cx.strokeStyle = 'rgba(169,65,56,.12)'; cx.lineWidth = 1; cx.font = '10px "Space Mono", monospace'; cx.fillStyle = '#6b5d4f';
  for (let s = 0; s <= 10; s += 2) { cx.beginPath(); cx.moveTo(x(now - s * 1000), 0); cx.lineTo(x(now - s * 1000), h); cx.stroke(); }
  for (const v of [lo, 0, hi]) {
    cx.strokeStyle = v === 0 ? 'rgba(43,35,25,.3)' : 'rgba(169,65,56,.55)';
    cx.setLineDash(v === 0 ? [] : [4, 4]);
    cx.beginPath(); cx.moveTo(0, y(v)); cx.lineTo(w, y(v)); cx.stroke();
    cx.fillText(`${deg(v).toFixed(0)}°`, 4, y(v) - 2);
  }
  cx.setLineDash([]);
  const line = (key, color, width) => {
    cx.strokeStyle = color; cx.lineWidth = width; cx.beginPath();
    let started = false;
    for (const s of hist) {
      const v = s[key][j];
      if (v == null) { started = false; continue; }
      started ? cx.lineTo(x(s.t), y(v)) : cx.moveTo(x(s.t), y(v));
      started = true;
    }
    cx.stroke();
  };
  line('tgt', '#a94138', 1.6);
  line('meas', '#024943', 2);
}

// ------------------------------------------------------------------ render loop
function resize() {
  const r = canvas.parentElement.getBoundingClientRect();
  renderer.setSize(r.width, r.height, false);
  camera.aspect = r.width / r.height;
  camera.updateProjectionMatrix();
}
addEventListener('resize', resize);
new ResizeObserver(() => resize()).observe(canvas.parentElement);
// iOS changes the visible area without a window resize when its toolbars slide or the phone rotates
window.visualViewport?.addEventListener('resize', resize);
addEventListener('orientationchange', () => setTimeout(resize, 300));
resize();

let last = performance.now(), lastUI = 0;
const simTint = new THREE.Color(0x1f4a44);
// bg = called by the background clock while the tab is hidden (browsers pause requestAnimationFrame
// there): run motion, IK, LEDs and the robot link, but skip drawing.
function frame(now, bg = false) {
  if (!bg) requestAnimationFrame(frame);
  const dt = Math.max(0, Math.min(0.05, (now - last) / 1000));
  if (now <= last) return;
  last = now;

  tickInput(dt);
  tickPlayer(dt);
  tickAim();
  tickBallRec(dt);
  tickBall();
  tickCharLights(dt, now);
  tickHead(dt);

  const liveLink = S.live && S.connected;
  // the IK ball owns the targets while it drives; if the real robot isn't following, keep the real one where it is
  const ballDriving = S.ball.on && S.ball.drive;
  const holdReal = ballDriving && !S.ball.follow;
  // free (torque-off) servos can't be commanded; they're moved by hand, so the command follows the measured angle
  if (liveLink && !ballDriving) {
    for (const j of JOINT_ORDER) if (S.info[j]?.online && !S.info[j].torque && S.measured[j] != null) S.target[j] = S.measured[j];
  }
  for (const j of JOINT_ORDER) S.target[j] = clamp(S.target[j], ...S.limits[j]);

  // stream targets to the bridge (~30 Hz, only on change)
  if (liveLink && !holdReal && now - S.lastSend > 33) {
    const payload = {};
    for (const j of JOINT_ORDER) if (S.info[j]?.online && S.info[j].torque) payload[j] = +S.target[j].toFixed(4);
    const sig = JSON.stringify(payload);
    if (sig !== '{}' && sig !== S.lastSent) { send({ type: 'target', joints: payload }); S.lastSent = sig; S.lastSend = now; }
  }

  // solid robot = reality (measured where we have it), ghost = command
  const actual = {};
  for (const j of JOINT_ORDER) actual[j] = S.connected && S.measured[j] != null ? S.measured[j] : S.target[j];
  if (robot) {
    robot.set(actual);
    ghost.set(S.target);
    const diff = JOINT_ORDER.some((j) => Math.abs(actual[j] - S.target[j]) > 0.004);
    ghost.root.visible = S.ghost && (diff || (S.connected && JOINT_ORDER.some((j) => S.info[j]?.online)));
    // tint links whose joint is still simulated while connected to real hardware
    for (const j of JOINT_ORDER) {
      const simOnly = S.connected && !S.info[j]?.online;
      const link = robot.joints[j].rot.children[0];
      for (const holder of link.children) {
        if (holder.name.endsWith('_origin')) continue;
        for (const m of holder.children) {
          if (m.material.userData.isLamp) continue;
          m.material.emissive.copy(simOnly ? simTint : new THREE.Color(0));
          m.material.emissiveIntensity = simOnly ? 0.6 : 0;
        }
      }
    }
  }
  applyLight();
  tickRecord(now, actual);
  pushHist(now, actual);
  if (bg) return;

  if (cine && robot) tickCine(now); else controls.update();
  const W = renderer.domElement.clientWidth, H = renderer.domElement.clientHeight;
  renderer.setScissorTest(false);
  renderer.setViewport(0, 0, W, H);
  renderer.render(scene, camera);
  if (S.pov && povCam && !cine) {
    const pw = Math.round(Math.min(300, W * 0.3)), ph = Math.round(pw * 0.75), m = 12;
    renderer.setScissorTest(true);
    renderer.setScissor(W - pw - m, m, pw, ph);
    renderer.setViewport(W - pw - m, m, pw, ph);
    scene.fog.far = 8;
    renderer.setClearColor(0xa94138);
    renderer.clear(); // 1px amber frame around the inset
    renderer.setScissor(W - pw - m + 1, m + 1, pw - 2, ph - 2);
    renderer.setViewport(W - pw - m + 1, m + 1, pw - 2, ph - 2);
    renderer.render(scene, povCam);
    scene.fog.far = 5;
    renderer.setScissorTest(false);
    $('#pipLabel').style.bottom = `${ph + m + 4}px`;
    $('#pipLabel').style.right = `${m + 4}px`;
  }

  if (now - lastUI > 66) { lastUI = now; updateJointUI(); drawChart(now); }
}

if (servedByBridge) connect(); // served by the bridge itself: connect straight away

window.orion = { S, aimAt: (x, z) => aimAt(new THREE.Vector3(x, 0, z)), playMotion: (n) => playMotion(n, null), scene, renderer, camera, get robot() { return robot; }, get povCam() { return povCam; }, get spot() { return spot; } };
if (isPhone()) { S.pov = false; $('#povBtn').classList.remove('on'); }
function updatePadInfo() {
  $('#padInfo').textContent = S.ball.on
    ? 'L-stick move · R-stick height/orbit · A follow · X rec · Y loop · LB mode · RB recall · B stop'
    : 'Start: IK ball';
}
setInterval(updatePadInfo, 500);
$('#fullBtn').onclick = async () => {
  try {
    if (document.fullscreenElement) await document.exitFullscreen();
    else { await document.documentElement.requestFullscreen({ navigationUI: 'hide' }); await screen.orientation?.lock?.('landscape').catch(() => {}); }
  } catch (e) { log('Full screen not available here: ' + e.message, 'warn'); }
};
// ------------------------------------------------------------------ full-screen ball control
const isIOS = /iP(hone|od)/.test(navigator.userAgent) || (navigator.platform === 'MacIntel' && navigator.maxTouchPoints > 1 && !document.documentElement.requestFullscreen);
const standalone = navigator.standalone || matchMedia('(display-mode: standalone), (display-mode: fullscreen)').matches;
function setFocus(on) {
  document.body.classList.toggle('focus', on);
  if (on) {
    if (!S.ball.on) setBall(true);
    if (S.pov) { S.pov = false; $('#povBtn').classList.remove('on'); }
    const el = document.documentElement;
    if (el.requestFullscreen && !document.fullscreenElement) {
      el.requestFullscreen({ navigationUI: 'hide' }).then(() => screen.orientation?.lock?.('landscape').catch(() => {})).catch(() => {});
    } else if (el.webkitRequestFullscreen && !isIOS) el.webkitRequestFullscreen();
    else if (isIOS && !standalone && !store.get('focusTipSeen', false)) $('#focusTip').hidden = false;
    scrollTo(0, 1); // nudges iOS Safari to tuck its bars away in landscape
  } else if (document.fullscreenElement) document.exitFullscreen().catch(() => {});
  updateFocusBar();
  setTimeout(resize, 50);
}
function updateFocusBar() {
  const b = $('#focusCtl');
  b.textContent = !S.connected ? '○ offline' : S.hasControl ? '● in control' : S.hasControl === false ? '○ tap to control' : '';
  b.className = 'ctl ' + (S.connected && S.hasControl ? 'yes' : 'no');
}
setInterval(() => { if (document.body.classList.contains('focus')) updateFocusBar(); }, 500);
$('#focusBtn').onclick = () => setFocus(true);
$('#focusExit').onclick = () => setFocus(false);
$('#focusTorque').onclick = () => $('#torqueOn').click();
$('#focusEstop').onclick = () => estop();
$('#focusTipOk').onclick = () => { $('#focusTip').hidden = true; store.set('focusTipSeen', true); };
document.addEventListener('fullscreenchange', () => { if (!document.fullscreenElement && document.body.classList.contains('focus') && !isIOS) setFocus(false); });
// opened from the home screen (or with ?focus): go straight to the full-screen ball page
const startFocus = standalone || new URLSearchParams(location.search).has('focus');

init().then(() => { if (startFocus) setFocus(true); else if (isPhone() && !S.ball.on) setBall(true); }).catch((e) => { log('Init failed: ' + e.message, 'err'); console.error(e); });
