// Master camera viewer. It is fed only by /ws/camera (docs/protocol/camera_stream.md): never the truth
// or telemetry streams.
//
// A frame's values go into the pictures and nowhere else. The only text taken from a frame is its mission
// time (with its age and the feed status), and the test hooks at the bottom expose counters, statuses
// and tile rectangles only.
//
// URL: ?preset=all|flight|prop|gnc|struct  ?camera=<id> (single view)  ?embed=1 (compact chrome for a
// console iframe)  ?quality=high|medium|low  ?debug=1 (performance readout)  ?preserve=0 (see
// pictureWall.js)
import { createWsClient } from '../js/wsClient.js';
import { decodeSceneFrame, CAMERA_PROTOCOL } from '../js/camera/feed/sceneFrame.js';
import { checkCameraHello } from '../js/camera/feed/cameraHello.js';
import { createFeedState, createCameraView, STATUS } from '../js/camera/feed/feedState.js';
import { PRESETS, camerasForPreset, parseViewQuery, viewQuery, resolveCamera, gridRects } from '../js/camera/feed/layout.js';
import { statusText, missionTimeText, ageText } from '../js/camera/feed/tileText.js';
import { createPictureWall, probeGraphics } from './pictureWall.js';
import { createFrameMeter } from './frameMeter.js';

const TEXT_INTERVAL = 0.1; // [s] tile time and age text refresh; a status change shows at once

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const debug = params.get('debug') === '1';
const view = parseViewQuery(location.search); // {preset, camera, embed, quality}
document.body.classList.toggle('embed', view.embed);

const feed = createFeedState();
const meter = createFrameMeter();
const wallClock = () => performance.now() / 1000;

let hello = null, catalog = [], catalogKey = '';
let shown = []; // {camera, el, view, held shown, text caches}
const tileElements = new Map(); // camera id -> element record
let stage = { width: 0, height: 0 };
let lastRatio = 0;
let connState = 'starting';
let fatal = null;

// ---- pictures ----
const alerts = new Map();
function setAlert(key, text) {
  if (text) alerts.set(key, text); else alerts.delete(key);
  $('alert').textContent = [...alerts.values()].join('  |  ');
  $('alert').hidden = alerts.size === 0;
}
const notes = [];
function note(text) {
  notes.push(text);
  $('notes').textContent = notes.join('. ');
  console.warn(text);
}

let wall = null;
let layoutDirty = true;
{
  const graphics = probeGraphics();
  if (!graphics.webgl2) {
    setAlert('graphics', 'NO PICTURES: this browser or device does not provide WebGL2. Feed status is still shown.');
  } else {
    if (!graphics.floatTargets) {
      setAlert('float', 'REDUCED PICTURE: no float render targets. The camera sensor look is off and the sky and reflected light may be wrong.');
    }
    try {
      wall = createPictureWall({
        canvas: $('view'), preserve: params.get('preserve') !== '0', sensor: graphics.floatTargets,
        onNote: note, onReady: () => { layoutDirty = true; },
      });
    } catch (e) {
      setAlert('graphics', 'NO PICTURES: the 3D renderer failed to start (' + (e.message || e) + ').');
    }
  }
}
$('view').addEventListener('webglcontextlost', (e) => {
  e.preventDefault();
  setAlert('context', 'NO PICTURES: the graphics context was lost. Reload the page if it does not come back.');
  wallLost = true;
});
// Textures rendered once at start (sky, light probe) are not restored by three.js: start again.
$('view').addEventListener('webglcontextrestored', () => location.reload());
let wallLost = false;
const picturesPossible = () => wall !== null && !wallLost;
// Still coming, as opposed to never coming (no WebGL2, lost context: the alert says so).
const picturesLoading = () => picturesPossible() && !wall.isReady();

// ---- tiles ----
function span(parent, className, text = '') {
  const s = document.createElement('span');
  s.className = className;
  s.textContent = text;
  parent.appendChild(s);
  return s;
}

function createTile(camera) {
  const el = document.createElement('button');
  el.type = 'button';
  el.className = 'tile';
  el.dataset.camera = camera.id;
  el.dataset.status = STATUS.NO_SIGNAL;
  span(el, 't-name', camera.name);
  const record = {
    camera, el,
    status: span(el, 't-status', STATUS.NO_SIGNAL),
    time: span(el, 't-time', missionTimeText(null)),
    age: span(el, 't-age', ageText(null)),
    view: createCameraView(), statusText: '', textAt: -Infinity, drawnSerial: 0,
  };
  span(el, 't-center', STATUS.NO_SIGNAL).setAttribute('aria-hidden', 'true');
  el.addEventListener('click', () => (view.camera === camera.id ? showGrid() : showCamera(camera.id)));
  return record;
}

function rebuildTiles() {
  tileElements.clear();
  $('tiles').replaceChildren();
  for (const camera of catalog) {
    const record = createTile(camera);
    tileElements.set(camera.id, record);
    $('tiles').appendChild(record.el);
  }
  layoutDirty = true;
}

function applyLayout() {
  layoutDirty = false;
  const single = resolveCamera(catalog, view.camera);
  const cameras = single ? [single] : camerasForPreset(catalog, view.preset);
  const aspect = cameras.length ? cameras[0].width / cameras[0].height : 16 / 9;
  const rects = gridRects(cameras.length, stage.width, stage.height, aspect);
  shown = cameras.map((c) => tileElements.get(c.id));
  for (const record of tileElements.values()) record.el.hidden = !shown.includes(record);
  shown.forEach((record, i) => {
    const r = rects[i];
    record.rect = r;
    record.el.style.left = r.x + 'px';
    record.el.style.top = r.y + 'px';
    record.el.style.width = r.width + 'px';
    record.el.style.height = r.height + 'px';
    record.statusText = ''; // refresh text and label
  });
  held.length = shown.length;
  lastRatio = window.devicePixelRatio;
  if (wall) wall.setLayout(stage.width, stage.height, shown.map((s) => ({ camera: s.camera, rect: s.rect })), lastRatio, view.quality);
  $('back').hidden = !single;
  const message = !hello ? 'Waiting for the camera stream.' : !cameras.length ? 'No camera has this preset.'
    : wall && !wall.isReady() ? 'Loading pictures.' : '';
  $('empty').textContent = message;
  $('empty').hidden = !message;
}

// ---- view selection and the URL ----
function syncControls() {
  for (const b of $('presets').children) b.setAttribute('aria-pressed', String(b.dataset.preset === view.preset));
  $('quality').value = view.quality;
}

// push: add a browser history entry. A console iframe must not add entries to the console's history.
function writeUrl(push) {
  const url = location.pathname + viewQuery(view, location.search) + location.hash;
  if (push && !view.embed) history.pushState({ cameraViewer: true }, '', url);
  else history.replaceState(history.state, '', url);
}

function changeView(push) {
  layoutDirty = true;
  syncControls();
  writeUrl(push);
}

function showCamera(id) {
  view.camera = id;
  changeView(true);
}

function showGrid() {
  const from = view.camera;
  view.camera = null;
  changeView(false);
  applyLayout();
  const tile = tileElements.get(from);
  if (tile && !tile.el.hidden) tile.el.focus();
}

function showPreset(preset) {
  view.preset = preset;
  view.camera = null;
  changeView(true);
}

$('presets').replaceChildren(...PRESETS.map((preset) => {
  const b = document.createElement('button');
  b.type = 'button';
  b.dataset.preset = preset;
  b.textContent = preset.toUpperCase();
  b.addEventListener('click', () => showPreset(preset));
  return b;
}));
$('back').addEventListener('click', showGrid);
$('quality').addEventListener('change', () => { view.quality = $('quality').value; changeView(false); });
window.addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && view.camera && !e.defaultPrevented) { e.preventDefault(); showGrid(); }
});
window.addEventListener('popstate', () => {
  const next = parseViewQuery(location.search);
  view.preset = next.preset;
  view.camera = next.camera;
  view.quality = next.quality;
  layoutDirty = true;
  syncControls();
});
syncControls();

new ResizeObserver((entries) => {
  const r = entries[entries.length - 1].contentRect;
  stage = { width: Math.floor(r.width), height: Math.floor(r.height) };
  layoutDirty = true;
}).observe($('stage'));

// ---- frame loop: statuses, text and pictures ----
const held = [];

function updateText(record, now) {
  const { view: v, el } = record;
  const status = statusText(v.status, picturesLoading());
  const statusChanged = status !== record.statusText;
  if (statusChanged) {
    record.statusText = status;
    el.dataset.status = status;
    record.status.textContent = status;
    el.setAttribute('aria-label', record.camera.name + ', ' + status + '. ' + (view.camera ? 'Back to all cameras' : 'Enlarge'));
  }
  if (!statusChanged && now - record.textAt < TEXT_INTERVAL) return;
  record.textAt = now;
  const time = missionTimeText(v.held ? v.held.frame.captureTime : null);
  const age = ageText(v.age);
  if (record.time.textContent !== time) record.time.textContent = time;
  if (record.age.textContent !== age) record.age.textContent = age;
}

function evaluate(now) {
  for (let i = 0; i < shown.length; i++) {
    const record = shown[i];
    feed.cameraView(record.camera, now, record.view);
    held[i] = record.view.held;
  }
}

function step(time) {
  meter.tick(time);
  if (window.devicePixelRatio !== lastRatio) layoutDirty = true;
  if (layoutDirty) applyLayout();
  const now = wallClock();
  evaluate(now);
  for (const record of shown) updateText(record, now);
  if (!picturesPossible()) return;
  if (debug) meter.poll(wall.context());
  const start = performance.now();
  let drawn = 0;
  try {
    drawn = wall.draw(held);
  } catch (e) {
    wallLost = true;
    setAlert('draw', 'NO PICTURES: drawing failed (' + (e.message || e) + '). Reload the page.');
    console.error(e);
    return;
  }
  if (!drawn) return;
  const end = performance.now();
  meter.drew(end - start);
  for (let i = 0; i < shown.length; i++) {
    const record = shown[i];
    if (held[i] && held[i].serial !== record.drawnSerial) {
      record.drawnSerial = held[i].serial;
      meter.shown(end - held[i].frame.acceptedAt);
    }
  }
  if (debug) meter.fence(wall.context());
}

// The loop stops while the tab is hidden; the feed state keeps taking frames.
let raf = 0;
function loop(time) {
  raf = requestAnimationFrame(loop);
  step(time);
}
function applyVisibility() {
  if (document.hidden) {
    cancelAnimationFrame(raf);
    raf = 0;
    meter.pause();
  } else if (!raf) {
    raf = requestAnimationFrame(loop);
  }
}
document.addEventListener('visibilitychange', applyVisibility);
applyVisibility();

if (debug) {
  $('debug').hidden = false;
  setInterval(() => {
    const m = meter.summary(), w = wall ? wall.stats() : null;
    $('debug').textContent = 'draw ' + m.passMs.p50.toFixed(1) + '/' + m.passMs.p95.toFixed(1) + ' ms (p50/p95), gpu done ' +
      m.gpuDoneMs.p95.toFixed(0) + ' ms p95, frame ' + m.frameIntervalMs.p95.toFixed(1) + ' ms p95' +
      (w ? ', canvas ' + w.canvas.join('x') + ', ' + w.tileDraws + ' tile draws' : '');
  }, 1000);
}

// ---- stream ----
function showConnection() {
  const el = $('conn');
  el.textContent = fatal ? 'STREAM ERROR' : connState === 'open' ? 'CONNECTED' : connState.toUpperCase();
  el.className = 'conn' + (fatal ? ' error' : connState === 'open' ? ' open' : '');
}

function onHello(msg) {
  hello = msg;
  feed.hello(msg);
  const key = JSON.stringify(msg.cameras);
  if (key !== catalogKey) {
    catalogKey = key;
    catalog = msg.cameras;
    if (view.camera && !resolveCamera(catalog, view.camera)) {
      view.camera = null;
      writeUrl(false);
    }
    rebuildTiles();
  }
  if (wall) {
    try {
      wall.setHello(msg);
    } catch (e) {
      wallLost = true;
      setAlert('draw', 'NO PICTURES: the scene could not be built (' + (e.message || e) + ').');
      console.error(e);
    }
  }
  layoutDirty = true;
}

let protocolErrors = 0;
const client = createWsClient({
  url: (location.protocol === 'https:' ? 'wss' : 'ws') + '://' + location.host + '/ws/camera',
  protocol: CAMERA_PROTOCOL,
  acceptHello: checkCameraHello,
  decodeBinary: decodeSceneFrame,
  onHello,
  onRunStarted: (m) => feed.runStarted(m),
  onMessage: (m) => { if (m.type === 'run_ended') feed.runEnded(m); },
  onData: ({ frame }) => {
    if (feed.frame(frame, wallClock())) frame.acceptedAt = performance.now(); // for the meter
  },
  onState: (s) => {
    connState = s.startsWith('error:') ? 'error' : s;
    showConnection();
  },
  onProtocolError: (reason) => {
    protocolErrors++;
    // Called before wsClient reports a fatal state, and also for single bad messages, which are skipped.
    queueMicrotask(() => {
      if (!client.getState().startsWith('error:')) return;
      fatal = reason;
      feed.reset(); // nothing from a stream that is not understood stays on screen
      setAlert('stream', 'CAMERA STREAM ERROR: ' + reason + '. Not reconnecting. Reload the page; if it persists, the viewer and sim_server versions differ.');
      showConnection();
    });
  },
});
client.connect();

// ---- test hooks: counters, statuses and rectangles only ----
window.__cameraViewer = {
  tiles: () => shown.map((s) => ({
    id: s.camera.id, status: s.el.dataset.status, hasPicture: !!s.view.held, rect: s.rect ? { ...s.rect } : null,
  })),
  stats: () => ({
    connection: client.getState(), fatal: fatal !== null, protocolErrors, view: { ...view },
    feed: feed.stats(), pictures: wall ? wall.stats() : null, meter: meter.summary(),
  }),
  resetMeter: () => meter.reset(),
  // Times drawing all shown pictures, waiting for the GPU (see pictureWall.benchmark).
  benchmark(frames) {
    if (!picturesPossible()) return null;
    if (layoutDirty) applyLayout();
    evaluate(wallClock());
    return wall.benchmark(held, frames);
  },
};
