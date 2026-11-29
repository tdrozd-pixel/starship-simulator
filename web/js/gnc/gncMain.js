// GNC console page. Connects ONLY to /ws/telemetry (and the ground service HTTP API under /api/v1/);
// never opens the truth stream. Everything shown comes from downlinked packets and the ground
// service's messages about them; time shown is onboard time.
// Built on the console kit (web/js/console/): store, ground model and session, header with the alarm
// banner, widgets and charts. The page shows one screen at a time (screens are data: regimes.js).
// The store collects every packet regardless of the screen; only the screen being shown builds DOM,
// draws canvases or charts.
import uPlot from 'uplot';
import { createWsClient } from '../wsClient.js';
import { decodeGroundFrame } from '../console/ccsds.js';
import { createTelemetryStore } from '../console/telemetryStore.js';
import { createGroundModel } from '../console/groundModel.js';
import { createGroundSession } from '../console/session.js';
import { createHistoryClient } from '../console/historyClient.js';
import { createHeader } from '../console/header.js';
import { orderAlarms, bannerModel } from '../console/alarmModel.js';
import { createChartSet, chartStats } from '../console/charts.js';
import { createPerfMonitor } from '../console/perfMonitor.js';
import { buildScreen } from '../console/widgets.js';
import { APID, APID_NAMES, DICTIONARY_HASH, RAD2DEG, decodePayload } from './gncPackets.js';
import { GROUPS, HISTORY_RANK } from './gncGroups.js';
import { dictionary, params } from './gncDictionary.js';
import { describeAlarm } from './gncAlarms.js';
import { attitudeAngles, buildModel, createModeTimeline, localLinkConfig } from './gncModel.js';
import { expandSeries } from './chartDefs.js';
import { createMapView } from './mapView.js';
import { drawModeTimeline } from './gncWidgets.js'; // importing it registers the GNC widget types
import { drawAttitudeMini } from './attitudeView.js';
import { createNavInterpolator } from './navInterpolator.js';
import {
  REGIMES, DEFAULT_REGIME, getRegime, isLive, screensOf, getScreen, screenFromKey, formatHash, parseHash,
  initialSelection, followStep, selectManual, resumeFollow,
} from './regimes.js';

const $ = (sel) => document.querySelector(sel);
const wall = () => performance.now() / 1000;
const NOTICE_MS = 6000;

// localStorage may be blocked or throw: every access is guarded.
const lsGet = (k) => { try { return localStorage.getItem(k); } catch (e) { return null; } };
const lsSet = (k, v) => { try { localStorage.setItem(k, v); } catch (e) { /* ignore */ } };

const store = createTelemetryStore({ groups: GROUPS, decode: decodePayload });
const ground = createGroundModel();
const linkCfg = localLinkConfig(ground);
const timeline = createModeTimeline();
const navInterpolator = createNavInterpolator();
const map = createMapView();
let perf = null; // null: zero cost when off
const rates = {}; // packets per second of wall clock, per APID
const apids = Object.entries(APID_NAMES);
let connState = 'connecting';
const currentView = (now) => ground.view(store, now, linkCfg);

// ---- Selection state: regime, screen, follow ----
let sel = { follow: lsGet('gnc.follow') !== '0', ...initialSelection(location.hash, lsGet('gnc.sel')) };
if (parseHash(location.hash)) sel.follow = false; // a deep link pins its screen
let lastMode = null;
let windowSec = 60, engine = 0;
let screenRt = null, chartSet = null;

// ---- Header: the kit header with the GNC items in its slots ----
// Header and tabs share one sticky block, so the tabs stay under a header of any height.
const top = $('#top');
const header = createHeader(top, {
  position: 'GNC', apids, describe: describeAlarm,
  send: (text) => client.send(text),
  onPopoverOpen: () => closeGncPopovers(),
});
function fromTemplate(id) { return $('#' + id).content.cloneNode(true); }
header.slots.start.append(fromTemplate('tpl-start'));
header.slots.center.append(fromTemplate('tpl-center'));
header.slots.end.append(fromTemplate('tpl-end'));
const tabsEl = $('#tabs');
top.append(tabsEl);
const host = $('#screen-host');

const textEls = new Map();
for (const el of header.el.querySelectorAll('[data-k]')) textEls.set(el, el.dataset.k);
const modeBadge = $('#mode-badge');
const timelineEl = $('#timeline');

// ---- Popovers (the kit header owns the staleness and alarm popovers) ----
const pops = [];
function closeGncPopovers() { for (const p of pops) { p.pop.hidden = true; p.btn.setAttribute('aria-expanded', 'false'); } }
function addPopover(btn, pop) {
  pops.push({ btn, pop });
  btn.addEventListener('click', () => {
    const open = pop.hidden;
    closeGncPopovers();
    header.closePopovers();
    pop.hidden = !open;
    btn.setAttribute('aria-expanded', String(open));
  });
}
document.addEventListener('pointerdown', (e) => { if (!e.target.closest('.pop-anchor')) closeGncPopovers(); });

// ---- Regime menu, tabs, follow ----
const regimePop = $('#regime-pop');
function buildRegimeMenu() {
  for (const r of REGIMES) {
    const b = document.createElement('button');
    b.className = 'regime-item' + (r.status === 'live' ? '' : ' planned');
    b.dataset.regime = r.id;
    const name = document.createElement('b');
    name.textContent = r.label;
    const desc = document.createElement('span');
    desc.textContent = r.status === 'live' ? r.description : r.description + ' ' + (r.note || 'Not yet simulated.');
    b.append(name, desc);
    if (r.status !== 'live') { b.disabled = true; b.title = r.note || 'Not yet simulated'; }
    b.addEventListener('click', () => { closeGncPopovers(); applySelection(selectManual(sel, r.id, sel.screen), true); });
    regimePop.append(b);
  }
}

function renderTabs() {
  tabsEl.replaceChildren();
  screensOf(sel.regime).forEach((s, i) => {
    const b = document.createElement('button');
    b.setAttribute('role', 'tab');
    b.dataset.screen = s.id;
    b.setAttribute('aria-selected', String(s.id === sel.screen));
    b.textContent = (i + 1) + '  ' + s.title;
    b.addEventListener('click', () => applySelection(selectManual(sel, sel.regime, s.id), true));
    tabsEl.append(b);
  });
  for (const b of regimePop.children) b.classList.toggle('current', b.dataset.regime === sel.regime);
  $('#regime-label').textContent = getRegime(sel.regime).label.toUpperCase();
  const fb = $('#follow-btn');
  fb.textContent = sel.follow ? 'FOLLOW PHASE: ON' : 'FOLLOW PHASE: OFF (CLICK TO RESUME)';
  fb.setAttribute('aria-pressed', String(sel.follow));
  fb.classList.toggle('off', !sel.follow);
}

// A phase notice must not replace a dictionary mismatch warning.
let stickyNotice = false;
function showNotice(text, ms = NOTICE_MS) {
  if (stickyNotice && ms > 0) return;
  if (ms <= 0) stickyNotice = true;
  header.setNotice(text, ms);
}

// Remember the operator's choice (manual selections only) and keep the URL in step: the hash is
// present only while pinned, so a reload while following keeps following.
function persist(manual) {
  lsSet('gnc.follow', sel.follow ? '1' : '0');
  if (manual) lsSet('gnc.sel', formatHash(sel.regime, sel.screen));
  try {
    history.replaceState(null, '', sel.follow ? location.pathname + location.search : location.pathname + location.search + formatHash(sel.regime, sel.screen));
  } catch (e) { /* ignore */ }
}

function applySelection(next, manual) {
  const changed = next.regime !== sel.regime || next.screen !== sel.screen;
  sel = next;
  persist(manual);
  if (changed || !screenRt) showScreen(); else renderTabs();
}

function showScreen() {
  if (screenRt) screenRt.destroy();
  const engineSel = engine;
  chartSet = createChartSet(store, { windowSec, uPlot, expandSeries: (series) => expandSeries(series, engineSel) });
  const spec = getScreen(sel.regime, sel.screen);
  screenRt = buildScreen(spec, { store, charts: chartSet, params, dictionary, map, timeline, apids, rates }, host);
  renderTabs();
  refresh();
}

function toggleFollow() {
  const next = sel.follow ? { ...sel, follow: false } : resumeFollow(sel, store.latest[APID.FSW] ? store.latest[APID.FSW].mode : -1);
  lastMode = null; // the jump back is silent
  applySelection(next, false);
}

function onMode(mode) {
  const r = followStep(sel, mode, lastMode !== null);
  lastMode = mode;
  if (r.state !== sel) { applySelection(r.state, false); if (r.notice) showNotice(r.notice); }
}

// ---- Packet rates (wall clock) ----
let rateT = wall();
const prevCounts = {};
function updateRates(now) {
  const dt = now - rateT;
  if (dt < 1) return;
  for (const [apid] of apids) {
    const c = store.counts[apid];
    rates[apid] = c ? Math.max(0, c.received - (prevCounts[apid] || 0)) / dt : NaN;
    prevCounts[apid] = c ? c.received : 0;
  }
  rateT = now;
}

// ---- Views derived from the store ----
function resetViews() {
  timeline.reset();
  map.reset();
  navInterpolator.reset();
  for (const k of Object.keys(prevCounts)) delete prevCounts[k];
  lastMode = null;
  if (chartSet) chartSet.drawAll();
}

// The mode timeline and the map trail are collected packet by packet; after history is merged into
// the store they are rebuilt from it.
function rebuildViews() {
  timeline.reset();
  map.reset();
  const [ft, mode] = store.series(['fsw_status.mode'], -Infinity);
  for (let i = 0; i < ft.length; i++) timeline.update(mode[i], ft[i]);
  const [nt, east, north] = store.series(['navigation.east', 'navigation.north'], -Infinity);
  for (let i = 0; i < nt.length; i++) map.addNav(nt[i], east[i], north[i]);
  const [gt, lat, lon, h, fix] = store.series(['gnss.latitude', 'gnss.longitude', 'gnss.height', 'gnss.fixType'], -Infinity);
  for (let i = 0; i < gt.length; i++) if (fix[i] > 0) map.addFix(lat[i] / RAD2DEG, lon[i] / RAD2DEG, h[i]);
  refresh();
}

function onPacket(pkt) {
  const d = store.latest[pkt.apid];
  if (pkt.apid === APID.FSW) { timeline.update(d.mode, pkt.time); onMode(d.mode); }
  else if (pkt.apid === APID.NAV) { map.addNav(pkt.time, d.east, d.north); navInterpolator.push(d, wall()); }
  else if (pkt.apid === APID.GNSS && d.fixType > 0) map.addFix(d.latitude, d.longitude, d.height);
}

// ---- Connection ----
const historyClient = createHistoryClient({ fetch: (url) => fetch(url), store, rank: HISTORY_RANK });
const session = createGroundSession({
  store, ground, history: historyClient, wall, expectedDictionaryHash: DICTIONARY_HASH,
  onReset: () => { header.resetAlarms(); resetViews(); },
  onPacket,
  onBackfilled: rebuildViews,
  onNotice: (text) => showNotice(text, text.startsWith('DICTIONARY') ? 0 : NOTICE_MS),
});
const client = createWsClient({
  url: (location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws/telemetry',
  decodeBinary: decodeGroundFrame,
  acceptHello: (m) => (m.stream === 'telemetry' ? null : 'unexpected stream ' + m.stream),
  onHello: (m) => session.hello(m),
  onData: (pkt) => session.packet(pkt),
  onMessage: (m) => session.message(m),
  onRunStarted: (m) => session.runStarted(m),
  onState: (s) => { connState = s; },
});

// ---- Header ----
function updateHeader(model, view) {
  header.update({ view, connState });
  for (const [el, k] of textEls) {
    const v = model.text[k];
    if (v !== undefined && el.textContent !== v) el.textContent = v;
  }
  if (modeBadge.dataset.color !== model.modeColor) { modeBadge.style.background = model.modeColor; modeBadge.dataset.color = model.modeColor; }
}

// ---- Update loop ----
// Text panels refresh at 20 Hz, screen canvases at 10 Hz, and charts remain staggered at 4 Hz.
// The always-visible attitude indicator is interpolated and drawn separately at display rate.
const TICK_MS = 50;
let panelTicks = 0, lastSegs = -1, needFull = false;
// canvases: also redraw the screen's canvases and the timeline.
function updatePanels(now, canvases) {
  updateRates(now);
  const view = currentView(now);
  const model = buildModel(store, now, view.link, navInterpolator.sample(now));
  updateHeader(model, view);
  if (screenRt) screenRt.update(model, canvases);
  if (canvases && (panelTicks % 4 === 0 || timeline.segs.length !== lastSegs)) { lastSegs = timeline.segs.length; drawModeTimeline(timelineEl, timeline.segs, store.met); }
}
function refresh() {
  updatePanels(wall(), true);
  if (chartSet) chartSet.drawAll();
}

function tick() {
  if (document.hidden) { needFull = true; return; }
  const ms = performance.now();
  if (perf) perf.frame(ms);
  if (needFull) { needFull = false; refresh(); return; }
  panelTicks++;
  const t0 = perf ? performance.now() : 0;
  updatePanels(wall(), (panelTicks & 1) === 0);
  if (perf) perf.record('panels', performance.now() - t0);
  const chartT0 = perf ? performance.now() : 0;
  if (chartSet.update(ms) && perf) perf.record('charts', performance.now() - chartT0);
}

const miniAttitude = $('#attitude-mini-canvas');
const miniAngles = { tiltE: 0, tiltN: 0, roll: 0 };
function drawMiniFrame() {
  if (!document.hidden) {
    const nav = navInterpolator.sample(wall());
    const attitude = nav ? attitudeAngles(nav.attitude, miniAngles) : null;
    drawAttitudeMini(miniAttitude, attitude);
  }
  requestAnimationFrame(drawMiniFrame);
}

// ---- Menu and keys ----
function setPerf(on) {
  if (on && !perf) perf = createPerfMonitor(() => store.totalReceived);
  else if (!on && perf) { perf.destroy(); perf = null; }
  $('#perf-toggle').checked = on;
}
$('#win').addEventListener('change', (e) => { windowSec = Number(e.target.value); showScreen(); });
$('#eng').addEventListener('change', (e) => { engine = e.target.value === 'all' ? 'all' : Number(e.target.value); showScreen(); });
$('#perf-toggle').addEventListener('change', (e) => setPerf(e.target.checked));
// Clears this browser's history only; ground service alarms and its archive are not touched.
$('#clear-btn').addEventListener('click', () => { store.reset(); resetViews(); closeGncPopovers(); refresh(); });
$('#follow-btn').addEventListener('click', toggleFollow);
addPopover($('#regime-btn'), regimePop);
addPopover($('#menu-btn'), $('#menu'));
document.addEventListener('keydown', (e) => {
  if (e.key === 'Escape') { closeGncPopovers(); return; } // the header closes its own on Escape
  if (e.ctrlKey || e.metaKey || e.altKey || /^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName)) return;
  const id = screenFromKey(sel.regime, e.key);
  if (id) applySelection(selectManual(sel, sel.regime, id), true);
});
window.addEventListener('hashchange', () => {
  const s = parseHash(location.hash);
  if (s && (s.regime !== sel.regime || s.screen !== sel.screen)) applySelection(selectManual({ ...sel, follow: false }, s.regime, s.screen), true);
});

// Test hooks: feed a ground frame as if received, and read key displayed values.
window.__gncInject = (arrayBuffer) => {
  const pkt = decodeGroundFrame(arrayBuffer);
  if (pkt.kind === 'packet') session.packet(pkt);
  return pkt.kind;
};
// Charts of the screen being shown and how often each chart id has been drawn.
window.__gncCharts = {
  ids: () => (chartSet ? chartSet.ids() : []),
  draws: () => ({ total: chartStats.draws, byId: { ...chartStats.byId } }),
};
window.__gncPerf = () => (perf ? perf.snapshot() : null);
window.__gncState = () => {
  const view = currentView(wall());
  const m = buildModel(store, wall(), view.link);
  const g = store.latest[APID.GNSS];
  const alarms = orderAlarms(view.alarms);
  return {
    runId: store.runId, met: m.text.met, mode: m.text.mode, modeValue: m.modeValue,
    fixType: m.text.gnssFix, sats: m.text.gnssSats,
    satsUsed: g ? g.satellitesUsed : null, satsVisible: g ? g.satellitesVisible : null,
    rawDelta: m.raw, navDelta: m.navDelta, text: m.text, lamps: m.lamps, stale: m.stale,
    received: Object.fromEntries(Object.entries(store.counts).map(([a, c]) => [a, { ...c }])),
    segments: timeline.segs.map((s) => ({ ...s })),
    sampleCounts: { nav: store.sampleCount(APID.NAV), gnc: store.sampleCount(APID.GNC) },
    firstTime: { fsw: store.firstTime(APID.FSW), nav: store.firstTime(APID.NAV) },
    chartWindow: windowSec, regime: sel.regime, screen: sel.screen, follow: sel.follow,
    linkSource: view.source, link: view.link, connState,
    alarms: alarms.map((a) => ({ ...a })), alarmsKnown: view.alarmsKnown,
    banner: bannerModel(alarms, describeAlarm),
  };
};

buildRegimeMenu();
if (!isLive(sel.regime)) sel = { follow: true, regime: DEFAULT_REGIME, screen: screensOf(DEFAULT_REGIME)[0].id };
setPerf(new URLSearchParams(location.search).get('debug') === '1');
showScreen();
persist(false);
client.connect();
setInterval(tick, TICK_MS);
requestAnimationFrame(drawMiniFrame);
document.addEventListener('visibilitychange', () => { if (!document.hidden) tick(); });
