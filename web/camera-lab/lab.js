// Camera mount study: draws catalog cameras (catalog.json) from the simulation's TRUTH stream.
// A development tool only. It is not a console view: consoles never open /ws/truth, and the real camera
// viewer is fed by the degraded camera stream. Camera pose values are never shown as numbers.
//
// The newest snapshot is drawn as it is (no interpolation), as a camera client draws video frames. The
// run is kept in memory so any moment can be looked at again.
//
// URL: ?cameras=a,b  ?bare=1  ?plumes=off  ?sensor=off
// Test hooks: window.__lab (see the bottom of this file).
import * as THREE from 'three';
import { createTruthClient } from '../js/truthClient.js';
import { createWorld } from '../js/world.js';
import { createCameraRenderer } from '../js/camera/cameraRenderer.js';
import { resolveCatalog } from './labCatalog.js';

const MAX_SNAPSHOTS = 60000; // 10 minutes of sim time at 100 Hz
const params = new URLSearchParams(location.search);
const $ = (id) => document.getElementById(id);
if (params.get('bare') === '1') document.body.classList.add('bare');

const notes = [];
function note(text) { notes.push(text); $('notes').textContent = notes.join('\n'); console.warn(text); }

// The effects modules are optional: without them the plumes are cones and the cameras draw directly.
async function optionalImport(path, name) {
  try {
    const module = await import(path);
    if (typeof module[name] !== 'function') throw new Error('no export ' + name);
    return module[name];
  } catch (e) {
    note(name + ' not available, using the fallback: ' + (e.message || e));
    return null;
  }
}

const createPlume = params.get('plumes') === 'off' ? null
  : await optionalImport('../js/camera/effects/plumes.js', 'createPlume');
const createSensorPass = await optionalImport('../js/camera/effects/sensorPass.js', 'createSensorPass');
const fixture = await (await fetch('catalog.json')).json();

const canvas = $('view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
const world = createWorld(renderer, { createPlume, pinsWithModel: true, baseUrl: '../' });
let sensorPass = null;
let sensorWanted = !!createSensorPass && params.get('sensor') !== 'off';
if (createSensorPass) sensorPass = createSensorPass(renderer);
$('opt-plumes').checked = !!createPlume;
$('opt-plumes').disabled = false;
$('opt-sensor').checked = sensorWanted;
$('opt-sensor').disabled = !createSensorPass;

const assets = { ship: false, ground: false };
const assetsDone = Promise.allSettled([
  world.loadShipModel().then(() => { assets.ship = true; })
    .catch((e) => note('Ship model not loaded: ' + (e.message || e))),
  world.loadGroundImagery().then((m) => { assets.ground = !!m; if (!m) note('No ground imagery (web/data/ground).'); })
    .catch((e) => note('Ground imagery not loaded: ' + (e.message || e))),
]);

let catalog = null, views = null, hello = null;
let selected = params.get('cameras') ? params.get('cameras').split(',') : fixture.cameras.map((c) => c.id);
let trace = [], held = null, dirty = true;

function current() { return held ?? trace[trace.length - 1] ?? null; }

function buildCameraList() {
  $('camera-list').replaceChildren(...catalog.map((c) => {
    const label = document.createElement('label');
    const box = document.createElement('input');
    box.type = 'checkbox';
    box.value = c.id;
    box.checked = selected.includes(c.id);
    box.onchange = () => setCameras(catalog.filter((x) =>
      $('camera-list').querySelector(`input[value="${x.id}"]`).checked).map((x) => x.id));
    const only = document.createElement('button');
    only.textContent = 'only';
    only.onclick = (e) => { e.preventDefault(); setCameras([c.id]); };
    label.append(box, ' ' + c.index + ' ' + c.name + ' ', only);
    return label;
  }));
  const presets = ['all', ...new Set(catalog.flatMap((c) => c.presets))];
  $('presets').replaceChildren(...presets.map((p) => {
    const b = document.createElement('button');
    b.textContent = p;
    b.onclick = () => setCameras(catalog.filter((c) => p === 'all' || c.presets.includes(p)).map((c) => c.id));
    return b;
  }));
}

function setCameras(ids) {
  selected = ids;
  for (const box of $('camera-list').querySelectorAll('input')) box.checked = ids.includes(box.value);
  dirty = true;
}

function setHello(h) {
  hello = h;
  world.setHello(h);
  catalog = resolveCatalog(fixture, h.tower.pinHeight);
  if (views) views.setSensorPass(null);
  // The camera renderer lights the vehicle with the effects plume light (camera/effects/plumeLight.js).
  views = createCameraRenderer({ renderer, world, catalog, sensorPass: sensorWanted ? sensorPass : null });
  buildCameraList();
  trace = [];
  held = null;
  dirty = true;
}

function push(snapshot) {
  const last = trace[trace.length - 1];
  if (last && snapshot.simTime <= last.simTime) return; // heartbeats repeat the final snapshot
  snapshot.time = snapshot.simTime;
  trace.push(snapshot);
  if (trace.length > MAX_SNAPSHOTS) trace.shift();
  if (!held) dirty = true;
}

// Splits the stage into a grid for n 16:9 pictures, as large as they fit. CSS pixels, top-left origin.
function grid(n, width, height) {
  let best = null;
  for (let columns = 1; columns <= n; columns++) {
    const rows = Math.ceil(n / columns);
    const size = Math.min(width / columns / 16, height / rows / 9);
    if (!best || size > best.size) best = { columns, rows, size };
  }
  const w = width / best.columns, h = height / best.rows;
  return Array.from({ length: n }, (_, i) => ({
    x: Math.floor((i % best.columns) * w), y: Math.floor(Math.floor(i / best.columns) * h),
    width: Math.floor(w) - 2, height: Math.floor(h) - 2,
  }));
}

const labelPool = new Map();
function labelFor(id) {
  let el = labelPool.get(id);
  if (!el) {
    el = document.createElement('div');
    el.className = 'tile-label';
    labelPool.set(id, el);
    $('labels').appendChild(el);
  }
  return el;
}

let viewportSize = '';
function resize() {
  const w = Math.max(1, $('stage').clientWidth), h = Math.max(1, $('stage').clientHeight);
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  const key = w + 'x' + h + '@' + ratio;
  if (key === viewportSize) return;
  viewportSize = key;
  renderer.setPixelRatio(ratio);
  renderer.setSize(w, h, false);
  dirty = true;
}

function draw() {
  const sample = current();
  if (!sample || !views) return false;
  const shown = catalog.filter((c) => selected.includes(c.id));
  views.clear();
  for (const el of labelPool.values()) el.style.display = 'none';
  const rects = shown.length ? grid(shown.length, $('stage').clientWidth, $('stage').clientHeight) : [];
  const info = { frameSeq: Math.round(sample.simTime * 25), linkQuality: Number($('quality').value) / 100 };
  shown.forEach((camera, i) => {
    const picture = views.renderView(camera.id, sample, rects[i], info);
    const el = labelFor(camera.id);
    el.style.display = 'block';
    el.style.left = picture.x + 'px';
    el.style.top = picture.y + 'px';
    el.textContent = camera.name + '  T=' + sample.simTime.toFixed(2) + ' s';
  });
  return true;
}

function updateTimeUi() {
  const s = current();
  const scrub = $('scrub');
  scrub.max = String(Math.max(0, trace.length - 1));
  if (!held) scrub.value = scrub.max;
  $('time').textContent = s ? (held ? 'held at ' : 'live ') + 'T=' + s.simTime.toFixed(2) + ' s' : 'no data';
}

function frame() {
  requestAnimationFrame(frame);
  resize();
  if (!dirty) return;
  if (draw()) dirty = false;
  updateTimeUi();
}

// Time to draw the selected cameras once, including the GPU's work (a one pixel read waits for it).
function measure(frames = 60) {
  const gl = renderer.getContext();
  const pixel = new Uint8Array(4);
  const sync = () => gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixel);
  resize();
  for (let i = 0; i < 5; i++) draw(); // warm up: shader compilation and uploads
  sync();
  let submit = 0;
  const start = performance.now();
  for (let i = 0; i < frames; i++) {
    const t0 = performance.now();
    draw();
    submit += performance.now() - t0;
    sync();
  }
  const total = performance.now() - start;
  renderer.info.autoReset = false;
  renderer.info.reset();
  draw();
  const result = {
    cameras: selected.length, msPerFrame: total / frames, cpuMsPerFrame: submit / frames,
    drawCalls: renderer.info.render.calls, triangles: renderer.info.render.triangles,
    canvas: [canvas.width, canvas.height],
  };
  renderer.info.autoReset = true;
  return result;
}

let client = null;
function connect() {
  client = createTruthClient({
    url: (location.protocol === 'https:' ? 'wss' : 'ws') + '://' + location.host + '/ws/truth',
    onHello: setHello,
    onRunStarted: () => { trace = []; held = null; dirty = true; },
    onSnapshot: push,
    onState: (s) => { $('conn').textContent = s; },
    onProtocolError: (reason) => { $('conn').textContent = reason; note('truth stream: ' + reason); },
  });
  client.connect();
}

$('btn-live').onclick = () => { held = null; dirty = true; };
$('btn-pause').onclick = () => { held = current(); dirty = true; };
$('btn-restart').onclick = () => client && client.sendRestart();
$('scrub').oninput = () => { held = trace[Number($('scrub').value)] ?? null; dirty = true; };
$('quality').oninput = () => { dirty = true; };
$('opt-sensor').onchange = () => {
  sensorWanted = $('opt-sensor').checked;
  if (views) views.setSensorPass(sensorWanted ? sensorPass : null);
  dirty = true;
};
$('opt-plumes').onchange = () => { // the plume factory is fixed when the scene is built
  const url = new URL(location.href);
  if ($('opt-plumes').checked) url.searchParams.delete('plumes');
  else url.searchParams.set('plumes', 'off');
  location.href = url;
};
$('btn-measure').onclick = () => {
  const r = measure();
  $('cost').textContent = r.msPerFrame.toFixed(1) + ' ms for ' + r.cameras + ' cameras (CPU ' +
    r.cpuMsPerFrame.toFixed(1) + ' ms), ' + r.drawCalls + ' draws, ' + (r.triangles / 1e6).toFixed(2) +
    ' M triangles, canvas ' + r.canvas.join('x');
};
window.addEventListener('resize', () => { dirty = true; });
requestAnimationFrame(frame);

window.__lab = {
  assetsDone: assetsDone.then(() => ({ ...assets, plumes: !!createPlume, sensor: !!createSensorPass })),
  setCameras,
  // Replays a recorded run instead of the live stream: hello and snapshots in the truth client's form.
  loadTrace(recordedHello, snapshots) {
    if (client) { client.close(); client = null; }
    setHello(recordedHello);
    for (const s of snapshots) push(s);
    $('conn').textContent = 'replaying a recorded run';
  },
  // Holds the last snapshot at or before sim time t and draws it now.
  seek(t) {
    let found = trace[0] ?? null;
    for (const s of trace) { if (s.simTime > t) break; found = s; }
    held = found;
    dirty = !draw();
    updateTimeUi();
    return held ? held.simTime : null;
  },
  redraw: () => draw(),
  setSensor(on) { $('opt-sensor').checked = on; $('opt-sensor').onchange(); },
  setQuality(q) { $('quality').value = String(Math.round(q * 100)); dirty = true; },
  measure,
  state: () => ({ samples: trace.length, last: trace.length ? trace[trace.length - 1].simTime : null,
    halted: trace.length ? trace[trace.length - 1].halted : false, hello, notes }),
  catalog: () => catalog,
};
connect();
