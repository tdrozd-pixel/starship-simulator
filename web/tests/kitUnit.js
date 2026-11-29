// Unit tests for the shared console kit (web/js/console/), pure modules plus load checks of the DOM
// modules. Run from run_unit_node.mjs (node) or a browser harness. No DOM needed.
import { decodeGroundFrame } from '../js/console/ccsds.js';
import { createDictionary, limitFor, limitLevel } from '../js/console/dictionary.js';
import { createGroundSession } from '../js/console/session.js';
import * as TG from '../js/console/telemetry.generated.js';
import { createTelemetryStore, sequenceGap } from '../js/console/telemetryStore.js';
import { buildHistoryUrl, decodeFrames, createHistoryClient } from '../js/console/historyClient.js';
import { createGroundModel, localLink } from '../js/console/groundModel.js';
import { orderAlarms, alarmCounts, bannerModel, buildAckMessage, buildAckAllMessage } from '../js/console/alarmModel.js';
import { formatMet, linkBadge, lossText, latencyText, staleRows, staleChip, headerModel } from '../js/console/headerModel.js';
import { createParamFormatter, fmt, fmtSigned } from '../js/console/paramFormat.js';
import { buildData } from '../js/console/chartData.js';
import { createDecimator } from '../js/console/decimate.js';
import { packFrame, packFsw } from './gncPack.js';

// A synthetic packet: user data is one f32 value, the store decodes it to {v}.
const APID_A = 0x200, APID_B = 0x201;
const fakeDecode = (apid, dv) => (dv.byteLength === 4 ? { v: dv.getFloat32(0, false) } : null);
function userF32(v) { const b = new ArrayBuffer(4); new DataView(b).setFloat32(0, v, false); return new Uint8Array(b); }
function frame(o) { return packFrame({ user: userF32(o.v === undefined ? 0 : o.v), apid: APID_A, ...o }); }
function ground(o) { return decodeGroundFrame(frame(o)); }
const GROUPS = {
  [APID_A]: { names: ['a.v', 'a.twice'], fill: (d, r) => { r[0] = d.v; r[1] = 2 * d.v; } },
  [APID_B]: { names: ['b.v'], fill: (d, r) => { r[0] = d.v; } },
};
const mkStore = (capacity = 50) => createTelemetryStore({ groups: GROUPS, capacity, decode: fakeDecode });
const times = (store, apid = APID_A) => Array.from(store.series([apid === APID_A ? 'a.v' : 'b.v'], -Infinity)[0]);
const vals = (store, name = 'a.v') => Array.from(store.series([name], -Infinity)[1]);
const concat = (bufs) => {
  const out = new Uint8Array(bufs.reduce((n, b) => n + b.byteLength, 0));
  let o = 0;
  for (const b of bufs) { out.set(new Uint8Array(b), o); o += b.byteLength; }
  return out.buffer;
};

export async function runKitTests({ ok, approx, approxArr, test, testAsync }) {
  test('kit ccsds decode and errors', () => {
    const r = ground({ runId: 7, groundTime: 12.5, seq: 5, time: 10.25, v: 3 });
    ok(r.kind === 'packet' && r.runId === 7 && r.apid === APID_A && r.seq === 5, 'fields');
    approx(r.time, 10.25, 'time'); approx(r.groundTime, 12.5, 'ground time');
    ok(decodeGroundFrame(packFrame({ apid: 1, user: userF32(0), magic: 'XXXX' })).reason === 'bad magic', 'magic');
    ok(/version/.test(decodeGroundFrame(packFrame({ apid: 1, user: userF32(0), version: 2 })).reason), 'ground version');
    ok(decodeGroundFrame(new ArrayBuffer(4)).kind === 'error', 'short');
  });

  test('dictionary: params, enums, names', () => {
    const d = createDictionary(TG, { apidNames: { 256: 'FSW' }, derived: { units: { tilt: 'deg', thrCmd: '%' }, indexed: { thrCmd: 3 } } });
    ok(d.apidName(256) === 'FSW', 'injected name');
    ok(d.apidName(0x110) === 'NAVIGATION', 'default name from packet name');
    ok(d.apidName(0x999) === '0x999', 'unknown apid');
    ok(d.apidByName('FSW') === 256, 'by name');
    ok(d.isValidParam('navigation.altitude'), 'scalar');
    ok(d.isValidParam('navigation.angularRate[2]') && !d.isValidParam('navigation.angularRate[3]') && !d.isValidParam('navigation.angularRate'), 'array');
    ok(d.isValidParam('guidance_control.engines[1].pitch') && !d.isValidParam('guidance_control.engines[9].pitch'), 'record');
    ok(d.isValidParam('fsw_status.flags.enginesOn') && !d.isValidParam('fsw_status.flags.nope'), 'bits');
    ok(d.isValidParam('derived.tilt') && !d.isValidParam('derived.tilt[0]') && !d.isValidParam('derived.nope'), 'derived');
    ok(d.isValidParam('derived.thrCmd[2]') && !d.isValidParam('derived.thrCmd[3]') && !d.isValidParam('derived.thrCmd'), 'derived indexed');
    ok(!d.isValidParam('nonsense') && !d.isValidParam('navigation.nope'), 'invalid');
    ok(d.parseParam('navigation.altitude') === d.parseParam('navigation.altitude'), 'cached');
    ok(d.enumLabel('mode', 0) === 'PRELAUNCH' && d.enumLabel('mode', 3) === '3', 'enum label and gap');
    const store = { latest: { 256: { flags: { }, mode: 4 } } };
    ok(d.resolveParam(store, d.parseParam('fsw_status.mode')) === 4, 'resolve');
    ok(d.resolveParam({ latest: {} }, d.parseParam('fsw_status.mode')) === undefined, 'resolve missing');
    ok(d.resolveParam(store, d.parseParam('derived.tilt')) === undefined, 'resolve derived');
    // decodePayload with a real packet
    const fr = decodeGroundFrame(packFrame({ apid: 0x100, user: packFsw({ mode: 4, flags: 3, fixCount: 1, cycles: 2, timeInMode: 1.5, prop: 10, mass: 20 }) }));
    ok(d.decodePayload(0x100, fr.payload).mode === 4, 'decode payload');
    ok(d.decodePayload(0x100, new DataView(new ArrayBuffer(3))) === null && d.decodePayload(0x999, fr.payload) === null, 'decode rejects');
  });

  test('paramFormat', () => {
    const d = createDictionary(TG, { derived: { units: { tilt: 'deg' }, indexed: {} } });
    const f = createParamFormatter(d, { derivedText: (m, p) => m.text[p.key], derivedLamp: (m, p) => m.lamps[p.key], formats: { hex: (v) => '0x' + v.toString(16) } });
    const store = { latest: { 256: { mode: 4, flags: { }, enginesOn: true, timeInMode: 1.234 } } };
    ok(f.formatParam({ param: 'fsw_status.mode' }, store, {}) === 'DESCENT', 'enum text');
    ok(f.formatParam({ param: 'fsw_status.timeInMode', dp: 1 }, store, {}) === '1.2', 'float dp');
    ok(f.formatParam({ param: 'fsw_status.flags.enginesOn' }, store, {}) === 'YES', 'bit');
    ok(f.formatParam({ param: 'fsw_status.flags.enginesOn', bool: ['ON', 'OFF'] }, store, {}) === 'ON', 'bit text');
    ok(f.formatParam({ param: 'fsw_status.mode', fmt: 'hex' }, store, {}) === 'DESCENT', 'enum wins over fmt');
    ok(f.formatParam({ param: 'derived.tilt' }, store, { text: { tilt: '1.0' } }) === '1.0', 'derived text');
    ok(f.formatParam({ param: 'navigation.altitude' }, { latest: {} }, {}) === '--', 'missing packet');
    ok(f.formatParam({ param: 'bogus.x' }, store, {}) === '--', 'invalid param');
    ok(f.paramUnit({ param: 'fsw_status.timeInMode' }) === 's' && f.paramUnit({ param: 'derived.tilt' }) === 'deg' && f.paramUnit({ param: 'x', unit: 'u' }) === 'u', 'units');
    const pd = d.parseParam('derived.tilt');
    ok(f.lampOn(pd, store, { lamps: { tilt: true } }) === true && f.lampOn(pd, store, { lamps: { tilt: false } }) === false, 'derived lamp');
    ok(f.lampOn(d.parseParam('fsw_status.flags.enginesOn'), store, {}) === true, 'stored lamp');
    ok(fmt(1.005, 1) === '1.0' && fmt(NaN, 1) === '--' && fmtSigned(2, 1) === '+2.0' && fmtSigned(-2, 1) === '-2.0', 'fmt helpers');
  });

  test('store: ingest, sequence rule, counts', () => {
    const s = mkStore();
    ok(s.ingest(ground({ seq: 16382, time: 1, v: 1 }), 10), 'first');
    ok(s.ingest(ground({ seq: 16383, time: 2, v: 2 }), 10), 'second');
    ok(s.ingest(ground({ seq: 0, time: 3, v: 3 }), 10), 'wrap at 16383');
    ok(s.counts[APID_A].lost === 0, 'no loss over the wrap');
    ok(!s.ingest(ground({ seq: 0, time: 3, v: 3 }), 10), 'duplicate rejected');
    ok(s.ingest(ground({ seq: 3, time: 4, v: 4 }), 10), 'gap accepted');
    ok(s.counts[APID_A].lost === 2, 'gap of two lost');
    ok(!s.ingest(ground({ seq: 2, time: 3.5, v: 9 }), 10), 'out of order rejected');
    ok(s.counts[APID_A].received === 4 && s.counts[APID_A].lost === 2, 'counts unchanged by rejects');
    approx(s.lossPercent(), 100 * 2 / 6, 'loss percent');
    ok(s.sampleCount(APID_A) === 4 && s.met === 4 && s.latest[APID_A].v === 4, 'state');
    ok(sequenceGap(undefined, 5) === 0 && sequenceGap(5, 5) === -1 && sequenceGap(0x3fff, 0) === 0 && sequenceGap(5, 8) === 2, 'sequenceGap');
    ok(sequenceGap(0, 0x2002) === -1 && sequenceGap(0, 0x2001) === 0x2000, 'half-range boundary');
  });

  test('store: bad payload, run change, reset', () => {
    const s = mkStore();
    s.ingest(ground({ runId: 1, seq: 0, time: 1, v: 1 }), 1);
    const bad = decodeGroundFrame(packFrame({ apid: APID_A, seq: 1, user: new Uint8Array(3) }));
    ok(!s.ingest(bad, 1) && s.badPackets === 1, 'bad payload counted');
    s.ingest(ground({ runId: 2, seq: 0, time: 0.5, v: 5 }), 2);
    ok(s.runId === 2 && s.sampleCount(APID_A) === 1 && s.counts[APID_A].received === 1 && s.badPackets === 0, 'run change resets');
    const v = s.version; s.reset();
    ok(s.version > v && s.sampleCount(APID_A) === 0, 'reset');
    ok(Number.isNaN(s.firstTime(APID_A)) && Number.isNaN(s.firstTime(0x999)), 'firstTime empty');
  });

  test('store: ring capacity and series window', () => {
    const s = mkStore(5);
    for (let i = 0; i < 8; i++) s.ingest(ground({ seq: i, time: i, v: i }), 1);
    ok(times(s).join() === '3,4,5,6,7', 'ring keeps newest');
    const w = s.series(['a.twice'], 5);
    ok(Array.from(w[0]).join() === '5,6,7' && Array.from(w[1]).join() === '10,12,14', 'window with wrap');
    ok(s.firstTime(APID_A) === 3, 'first time');
  });

  test('store backfill: merge ordering', () => {
    const s = mkStore();
    for (let i = 10; i < 13; i++) s.ingest(ground({ seq: i, time: i, v: i }), 1);
    const frames = [7, 5, 8, 6].map((t) => ground({ seq: 0, time: t, v: t }));
    const before = { c: { ...s.counts[APID_A] }, latest: s.latest[APID_A], met: s.met, ls: s.lastSeq[APID_A] };
    const v0 = s.version;
    const r = s.backfill(frames);
    ok(r.merged === 4 && r.perApid[APID_A] === 4, 'merged count');
    ok(times(s).join() === '5,6,7,8,10,11,12', 'sorted before live');
    ok(vals(s, 'a.v').join() === '5,6,7,8,10,11,12' && vals(s, 'a.twice').join() === '10,12,14,16,20,22,24', 'columns follow');
    ok(s.counts[APID_A].received === before.c.received && s.counts[APID_A].lost === before.c.lost && s.lastSeq[APID_A] === before.ls, 'accounting bypassed');
    ok(s.latest[APID_A] === before.latest && s.met === before.met && s.totalReceived === 3, 'latest and met untouched');
    ok(s.version > v0, 'version bumped');
    s.ingest(ground({ seq: 13, time: 13, v: 13 }), 1);
    ok(times(s).join() === '5,6,7,8,10,11,12,13', 'live continues after backfill');
  });

  test('store backfill: overlap, duplicates, other APIDs', () => {
    const s = mkStore();
    s.ingest(ground({ seq: 0, time: 10, v: 1 }), 1);
    s.ingest(ground({ seq: 0, apid: APID_B, time: 20, v: 1 }), 1);
    const r = s.backfill([
      ground({ time: 9, v: 9 }), ground({ time: 9, v: 99 }), // duplicate time inside the batch: first kept
      ground({ time: 10, v: 8 }), ground({ time: 11, v: 7 }), // not older than the oldest live sample: dropped
      ground({ apid: APID_B, time: 19, v: 5 }), ground({ apid: 0x999, time: 1, v: 5 }),
    ]);
    ok(r.perApid[APID_A] === 1 && r.perApid[APID_B] === 1 && r.merged === 2, 'merged per apid');
    ok(times(s).join() === '9,10' && vals(s).join() === '9,1', 'overlap dropped, duplicate time dropped');
    ok(times(s, APID_B).join() === '19,20', 'other apid merged independently');
    ok(s.backfill([ground({ time: 9, v: 9 })]).merged === 0, 'second identical backfill is a no-op');
    ok(s.backfill([]).merged === 0, 'empty');
    const bad = decodeGroundFrame(packFrame({ apid: APID_A, user: new Uint8Array(3), time: 1 }));
    const rb = s.backfill([bad]);
    ok(rb.bad === 1 && rb.merged === 0, 'bad payload counted not merged');
    ok(s.backfill([{ kind: 'error' }, null]).merged === 0, 'non packets ignored');
  });

  test('store backfill: no live data and run handling', () => {
    const s = mkStore();
    const r = s.backfill([ground({ runId: 4, time: 2, v: 2 }), ground({ runId: 4, time: 1, v: 1 }), ground({ runId: 5, time: 0, v: 0 })]);
    ok(s.runId === 4 && r.merged === 2 && r.otherRun === 1, 'adopts first run, ignores other');
    ok(times(s).join() === '1,2', 'ordered');
    s.ingest(ground({ runId: 4, seq: 0, time: 3, v: 3 }), 1);
    ok(times(s).join() === '1,2,3' && s.counts[APID_A].received === 1, 'live joins same run without reset');
    const s2 = mkStore();
    s2.ingest(ground({ runId: 9, seq: 0, time: 10, v: 1 }), 1);
    ok(s2.backfill([ground({ runId: 8, time: 1, v: 1 })]).merged === 0 && times(s2).join() === '10', 'older run frames never merge');
    s2.ingest(ground({ runId: 10, seq: 0, time: 0.1, v: 1 }), 1); // run change resets
    ok(s2.backfill([ground({ runId: 9, time: 0.05, v: 1 })]).merged === 0, 'old run after a run change is ignored');
  });

  test('store backfill: ring capacity and wrapped live ring', () => {
    const s = mkStore(6);
    for (let i = 20; i < 28; i++) s.ingest(ground({ seq: i, time: i, v: i }), 1); // 8 live into 6: holds 22..27, head wrapped
    ok(times(s).join() === '22,23,24,25,26,27', 'live ring is full');
    ok(s.backfill([ground({ time: 21, v: 21 }), ground({ time: 20, v: 20 })]).merged === 0, 'full ring accepts no history');
    const s2 = mkStore(6);
    for (let i = 20; i < 24; i++) s2.ingest(ground({ seq: i, time: i, v: i }), 1);
    for (let i = 24; i < 26; i++) s2.ingest(ground({ seq: i, time: i, v: i }), 1);
    s2.ingest(ground({ seq: 26, time: 26, v: 26 }), 1); // wraps: holds 21..26? capacity 6 keeps 21..26
    ok(times(s2).join() === '21,22,23,24,25,26', 'wrapped');
    const s3 = mkStore(6);
    for (let i = 10; i < 17; i++) s3.ingest(ground({ seq: i, time: i, v: i }), 1); // holds 11..16, wrapped
    const s4 = mkStore(6);
    for (let i = 10; i < 14; i++) s4.ingest(ground({ seq: i, time: i, v: i }), 1); // 10..13, 4 live, room 2
    const hist = [5, 6, 7, 8, 9].map((t) => ground({ time: t, v: t }));
    const r = s4.backfill(hist);
    ok(r.merged === 2 && times(s4).join() === '8,9,10,11,12,13', 'only the newest history that fits is kept');
    s4.ingest(ground({ seq: 14, time: 14, v: 14 }), 1);
    ok(times(s4).join() === '9,10,11,12,13,14', 'live pushes evict the oldest after a backfill');
    ok(vals(s4).join() === '9,10,11,12,13,14', 'values consistent after eviction');
    // live ring wrapped before backfill, with room: 8 live into capacity 12 is not wrapped; force wrap by clear
    const s5 = mkStore(8);
    for (let i = 0; i < 11; i++) s5.ingest(ground({ seq: i, time: 100 + i, v: i }), 1); // holds 103..110, wrapped, full
    ok(s5.sampleCount(APID_A) === 8, 'full');
    const s6 = mkStore(8);
    for (let i = 0; i < 6; i++) s6.ingest(ground({ seq: i, time: 100 + i, v: i }), 1);
    s6.backfill([ground({ time: 50, v: 50 }), ground({ time: 51, v: 51 })]); // exactly fills
    ok(times(s6).join() === '50,51,100,101,102,103,104,105', 'exact fill');
    s6.ingest(ground({ seq: 6, time: 106, v: 6 }), 1);
    ok(times(s6).join() === '51,100,101,102,103,104,105,106', 'wraps correctly after exact fill');
    const w = s6.series(['a.v'], 102);
    ok(Array.from(w[0]).join() === '102,103,104,105,106', 'window after rebuilt ring');
  });

  test('chartData: single and multi apid', () => {
    const s = mkStore();
    for (let i = 0; i < 4; i++) { s.ingest(ground({ seq: i, time: i, v: i }), 1); s.ingest(ground({ seq: i, apid: APID_B, time: i, v: 10 + i }), 1); }
    const one = buildData(s, [{ param: 'a.v' }, { param: 'a.twice' }], 0);
    ok(one.length === 3 && Array.from(one[2]).join() === '0,2,4,6', 'single apid');
    const two = buildData(s, [{ param: 'b.v' }, { param: 'a.v' }], 1);
    ok(Array.from(two[0]).join() === '1,2,3' && Array.from(two[1]).join() === '11,12,13' && Array.from(two[2]).join() === '1,2,3', 'two apids in series order');
    let threw = false;
    try { buildData(s, [{ param: 'nope' }], 0); } catch (e) { threw = true; }
    ok(threw, 'unknown column throws');
  });

  test('decimate copy keeps spikes', () => {
    const n = 1000, x = new Float64Array(n), y = new Float64Array(n);
    for (let i = 0; i < n; i++) { x[i] = i; y[i] = i === 500 ? 100 : 0; }
    const out = createDecimator()([x, y], 20);
    ok(out[0].length <= 24 && Math.max(...out[1]) === 100 && out[0][out[0].length - 1] === n - 1, 'spike and live edge kept');
  });

  test('historyClient: url building', () => {
    const u = buildHistoryUrl('http://h:1', { run: 3, apid: 272, from: 1.5, to: 20, points: 99999, rank: ['navigation.altitude', 'a b'] });
    ok(u === 'http://h:1/api/v1/history?run=3&apid=272&from=1.500000&to=20.000000&points=4000&rank=navigation.altitude&rank=a%20b', u);
    ok(buildHistoryUrl('', { run: 1, apid: 1, from: 0, to: 1 }).includes('points=1500'), 'default points');
    ok(buildHistoryUrl('', { run: 1, apid: 1, from: 0, to: 1, points: 0 }).includes('points=1'), 'points clamped low');
  });

  test('historyClient: decodeFrames', () => {
    const a = frame({ time: 1, v: 1 }), b = frame({ time: 2, v: 2 });
    const r = decodeFrames(concat([a, b]));
    ok(r.frames.length === 2 && r.errors === 0 && r.frames[1].time === 2, 'two frames');
    const cut = decodeFrames(concat([a, b.slice(0, 20)]));
    ok(cut.frames.length === 1 && cut.errors === 1, 'truncated tail');
    const junk = decodeFrames(concat([a, packFrame({ apid: 1, user: userF32(0), magic: 'XXXX' })]));
    ok(junk.frames.length === 1 && junk.errors === 1, 'bad frame counted');
    ok(decodeFrames(new ArrayBuffer(0)).frames.length === 0, 'empty body');
  });

  await testAsync('historyClient: join backfill with injected fetch', async () => {
    const s = mkStore(100);
    for (let i = 0; i < 3; i++) s.ingest(ground({ runId: 6, seq: i, time: 100 + i, v: i }), 1);
    const urls = [];
    const fetchFn = async (url) => {
      urls.push(url);
      const q = new URL(url, 'http://x');
      const apid = Number(q.searchParams.get('apid'));
      if (apid === APID_B) return { ok: false, status: 503 };
      const from = Number(q.searchParams.get('from')), to = Number(q.searchParams.get('to'));
      const fs = [];
      for (let t = 90; t < 105; t += 1) if (t >= from && t <= to) fs.push(frame({ runId: 6, apid, time: t, v: t }));
      return { ok: true, status: 200, arrayBuffer: async () => concat(fs) };
    };
    const slept = [];
    const sleep = async (ms) => { slept.push(ms); };
    const hc = createHistoryClient({ fetch: fetchFn, store: s, baseUrl: '', windowSec: 10, rank: { [APID_A]: ['a.v'] }, sleep });
    const res = await hc.backfill();
    const ua = new URL(urls[0], 'http://x');
    ok(urls.length === 1 && ua.searchParams.get('run') === '6' && ua.searchParams.get('rank') === 'a.v', 'request per apid with run and rank');
    approx(Number(ua.searchParams.get('to')), 100 - 0.001, 'to = first live minus epsilon', 1e-6);
    approx(Number(ua.searchParams.get('from')), 100 - 0.001 - 10, 'from = to minus window', 1e-6);
    ok(res.perApid[APID_A].merged === 10 && res.merged === 10, 'merged history');
    ok(times(s).join() === '90,91,92,93,94,95,96,97,98,99,100,101,102', 'history precedes live, live untouched');
    ok(res.perApid[APID_B].error === 'no live samples yet', 'apid with no live data skipped');
    // 503 for an APID with live data: reported, nothing thrown
    s.ingest(ground({ runId: 6, apid: APID_B, seq: 0, time: 100, v: 1 }), 1);
    const res2 = await hc.backfill();
    ok(res2.perApid[APID_B].error === 'HTTP 503' && res2.perApid[APID_A].merged === 0, 'http error reported, repeat is a no-op');
    // 409 on ranked request retries without rank
    const s2 = mkStore(100);
    s2.ingest(ground({ runId: 1, seq: 0, time: 50, v: 0 }), 1);
    const seen = [];
    const f409 = async (url) => {
      seen.push(url);
      if (url.includes('rank=')) return { ok: false, status: 409 };
      return { ok: true, status: 200, arrayBuffer: async () => concat([frame({ runId: 1, time: 49, v: 49 })]) };
    };
    const hc2 = createHistoryClient({ fetch: f409, store: s2, rank: { [APID_A]: ['a.v'] }, apids: [APID_A] });
    const r2 = await hc2.backfill(1);
    ok(seen.length === 2 && !seen[1].includes('rank=') && r2.merged === 1, '409 retries with stride');
    // fetch rejection is caught
    const hc3 = createHistoryClient({ fetch: async () => { throw new Error('offline'); }, store: s2, apids: [APID_A] });
    const r3 = await hc3.backfill(1);
    ok(r3.perApid[APID_A].error === 'offline', 'network error reported');
    // window clamped at zero and empty window skipped
    const s3 = mkStore();
    s3.ingest(ground({ runId: 1, seq: 0, time: 0.0005, v: 0 }), 1);
    const hc4 = createHistoryClient({ fetch: async () => { throw new Error('should not fetch'); }, store: s3, apids: [APID_A] });
    ok((await hc4.backfill(1)).perApid[APID_A].error === 'empty window', 'nothing before the first live sample');
  });

  await testAsync('historyClient: 503 retried with backoff, then given up', async () => {
    const s = mkStore(100);
    s.ingest(ground({ runId: 1, seq: 0, time: 50, v: 0 }), 1);
    s.ingest(ground({ runId: 1, apid: APID_B, seq: 0, time: 50, v: 0 }), 1);
    const slept = [], urls = [];
    const sleep = async (ms) => { slept.push(ms); };
    let busy = 2;
    const f = async (url) => {
      urls.push(url);
      if (busy-- > 0) return { ok: false, status: 503 };
      return { ok: true, status: 200, arrayBuffer: async () => concat([frame({ runId: 1, time: 49, v: 49 })]) }; // fewer than asked
    };
    const r = await createHistoryClient({ fetch: f, store: s, apids: [APID_A], sleep, retryDelayMs: 100 }).backfill(1);
    ok(urls.length === 3 && slept.join() === '100,200' && r.merged === 1, 'two retries then success: ' + slept.join());
    urls.length = 0; slept.length = 0;
    const r2 = await createHistoryClient({ fetch: async (u) => { urls.push(u); return { ok: false, status: 503 }; }, store: s, sleep, retries: 3 }).backfill(1);
    ok(urls.length === 4 && r2.perApid[APID_A].status === 503 && r2.perApid[APID_B] === undefined, 'always busy: bounded, and the other APIDs are not tried');
    // A stale backfill (reconnect or run change while fetching) never touches the store.
    let live = true;
    const s2 = mkStore(100);
    s2.ingest(ground({ runId: 1, seq: 0, time: 50, v: 0 }), 1);
    const r3 = await createHistoryClient({
      fetch: async () => { live = false; return { ok: true, status: 200, arrayBuffer: async () => concat([frame({ runId: 1, time: 49, v: 49 })]) }; }, store: s2, apids: [APID_A],
    }).backfill(1, { isCurrent: () => live });
    ok(r3.abandoned && r3.merged === 0 && times(s2).join() === '50', 'abandoned');
  });

  await testAsync('historyClient: alarm events with paging and 503', async () => {
    const urls = [];
    const ev = (n) => ({ eventSeq: n, kind: 'raised', t: n, alarm: { id: n } });
    let first = true;
    const f = async (url) => {
      urls.push(url);
      if (first) { first = false; return { ok: false, status: 503 }; }
      const since = Number(new URL(url, 'http://x').searchParams.get('since'));
      const page = [];
      for (let n = since + 1; n <= 1500 && page.length < 1000; n++) page.push(ev(n));
      return { ok: true, status: 200, json: async () => ({ runId: 1, events: page, next: page.length ? page[page.length - 1].eventSeq : since }) };
    };
    const hc = createHistoryClient({ fetch: f, store: mkStore(), sleep: async () => {} });
    const r = await hc.alarmEvents(1, 2);
    ok(r.ok && r.events.length === 1498 && urls.length === 3 && urls[0].includes('/api/v1/alarms?run=1&since=2&limit=1000') && urls[2].includes('since=1002'), 'paged: ' + r.events.length + ' ' + urls.length);
    const bad = await createHistoryClient({ fetch: async () => ({ ok: false, status: 404 }), store: mkStore() }).alarmEvents(9, 0);
    ok(!bad.ok && bad.status === 404 && bad.events.length === 0, 'failure reported');
  });

  const AL = (id, state, severity = 'caution', extra = {}) => ({ id, key: 'k' + id, title: 'T' + id, severity, state, value: 1, unit: 'm', limit: '', raisedAt: 5, ...extra });
  const alarmMsg = (eventSeq, alarm) => ({ type: 'alarm', eventSeq, kind: 'raised', t: eventSeq, alarm });
  const ids = (g) => g.alarms.map((a) => a.id + ':' + a.state).sort().join(' ');

  test('groundModel: lastEventSeq, run_started, older runs, gaps', () => {
    const g = createGroundModel();
    g.apply({ type: 'hello', ground: 1, runId: 1 }, 0);
    ok(g.view(mkStore(), 0, { apids: [], staleAfter: () => 1 }).alarmsKnown === false, 'alarm state unknown before a state');
    g.apply({ type: 'state', runId: 1, alarms: [AL(1, 'active_unack')], lastEventSeq: 7 }, 0);
    ok(g.stateReceived && g.lastEventSeq === 7, 'state sets lastEventSeq');
    ok(!g.apply(alarmMsg(7, AL(1, 'normal')), 0) && !g.apply(alarmMsg(3, AL(9, 'active_unack')), 0) && ids(g) === '1:active_unack', 'events already in the snapshot are ignored');
    ok(g.apply(alarmMsg(8, AL(2, 'active_unack', 'warning', { value: null, apid: 0 })), 0) && g.takeGap() === null, 'next event applies without a gap');
    // A new state replaces the table, including removing alarms it does not list.
    g.apply({ type: 'state', runId: 1, alarms: [AL(3, 'active_ack')], lastEventSeq: 20 }, 0);
    ok(ids(g) === '3:active_ack' && g.lastEventSeq === 20, 'state replaces');
    // Gap: 22 arrives after 20.
    g.apply(alarmMsg(22, AL(4, 'active_unack')), 0);
    const gap = g.takeGap();
    ok(gap && gap.runId === 1 && gap.since === 20 && g.takeGap() === null, 'gap reported once');
    // HTTP events have no type. Event 21 raises alarm 5; a stale event of alarm 4 must not override seq 22.
    const n = g.applyEvents(1, [{ eventSeq: 22, kind: 'raised', t: 22, alarm: AL(4, 'active_unack') }, { eventSeq: 21, kind: 'raised', t: 21, alarm: AL(5, 'rtn_unack') },
      { eventSeq: 19, kind: 'cleared', t: 19, alarm: AL(3, 'normal') }]);
    ok(n === 1 && ids(g) === '3:active_ack 4:active_unack 5:rtn_unack', 'filled: ' + ids(g));
    g.apply(alarmMsg(25, AL(5, 'normal')), 0);
    g.applyEvents(1, [{ eventSeq: 23, alarm: AL(5, 'active_unack') }, { eventSeq: 24, alarm: AL(3, 'normal') }]);
    ok(ids(g) === '4:active_unack', 'a later removal is not undone by older events: ' + ids(g));
    ok(g.applyEvents(2, [{ eventSeq: 99, alarm: AL(8, 'active_unack') }]) === 0, 'events of another run are ignored');
    // Run change: run_started first; alarm messages are ignored until the new state (ids restart).
    g.apply({ type: 'run_started', runId: 2, seed: 1 }, 0);
    ok(g.alarms.length === 0 && !g.stateReceived && g.takeGap() === null, 'cleared on run_started');
    ok(!g.apply(alarmMsg(26, AL(4, 'active_unack')), 0) && g.alarms.length === 0, 'late alarm of the old run ignored');
    ok(!g.apply({ type: 'link', runId: 1, lossPercent: 50, apids: {} }, 0) && g.link === null && g.runId === 2, 'late link of the old run ignored');
    ok(!g.apply({ type: 'state', runId: 1, alarms: [AL(4, 'active_unack')], lastEventSeq: 30 }, 0) && g.runId === 2, 'late state of the old run ignored');
    g.apply({ type: 'state', runId: 2, met: null, groundTime: 0, alarms: [], link: { lossPercent: 0, apids: {} }, lastEventSeq: 0 }, 0);
    ok(g.apply(alarmMsg(1, AL(1, 'active_unack')), 0) && g.takeGap() === null && ids(g) === '1:active_unack', 'new run numbering starts at 1');
    // A restarted server counts runs from 1 again: hello resets.
    g.apply({ type: 'hello', ground: 1, runId: 1 }, 0);
    ok(g.runId === 1 && g.alarms.length === 0 && g.apply({ type: 'state', runId: 1, alarms: [], lastEventSeq: 0 }, 0), 'hello accepts a smaller run id');
    // groundTime going backwards (silence extrapolation) changes nothing but the stored value.
    g.apply({ type: 'link', runId: 1, met: 5, groundTime: 40, lossPercent: 0, apids: {} }, 1);
    ok(g.apply({ type: 'link', runId: 1, met: 5.5, groundTime: 6, lossPercent: 1, apids: {} }, 2) && g.link.lossPercent === 1, 'non-monotonic groundTime accepted');
  });

  await testAsync('session: join, run change, reconnect and gap', async () => {
    const store = mkStore(100);
    const g = createGroundModel();
    const log = [];
    let fetches = 0;
    const history = {
      async backfill(run, { isCurrent }) {
        fetches++;
        log.push('backfill ' + run + ' first ' + store.firstTime(APID_A));
        await null;
        if (!isCurrent()) return { merged: 0, perApid: {}, abandoned: true };
        const m = store.backfill([ground({ runId: run, time: store.firstTime(APID_A) - 1, v: 0 })]);
        return { merged: m.merged, perApid: {} };
      },
      async alarmEvents(run, since) { log.push('events ' + run + ' ' + since); return { ok: true, events: [{ eventSeq: since + 1, alarm: AL(50, 'active_unack') }] }; },
    };
    const sess = createGroundSession({
      store, ground: g, history, wall: () => 1, expectedDictionaryHash: 5,
      onReset: () => log.push('reset'), onBackfilled: () => log.push('merged'), onNotice: (t) => log.push('notice ' + t.slice(0, 19)),
    });
    // Join: hello, value table, state.
    sess.hello({ type: 'hello', ground: 1, runId: 3, dictionaryHash: 6 });
    ok(log.join() === 'reset,notice DICTIONARY MISMATCH', 'hello clears and warns about the dictionary: ' + log.join());
    sess.packet(ground({ runId: 3, seq: 9, time: 30, v: 1 }));
    ok(fetches === 0, 'no backfill before the state');
    sess.message({ type: 'state', runId: 3, alarms: [], lastEventSeq: 0 });
    await sess.idle();
    ok(fetches === 1 && times(store).join() === '29,30' && log.includes('merged'), 'backfill on the first state');
    sess.message({ type: 'state', runId: 3, alarms: [], lastEventSeq: 0 });
    await sess.idle();
    ok(fetches === 1 && times(store).join() === '29,30', 'a later state neither fetches again nor clears data');
    // Gap.
    log.length = 0;
    sess.message(alarmMsg(2, AL(2, 'active_unack')));
    await sess.idle();
    ok(log.join() === 'events 3 0' && g.alarms.length === 2, 'gap filled: ' + log.join() + ' ' + ids(g));
    sess.message({ type: 'ack_rejected', alarmId: 2, reason: 'not_acknowledgeable' });
    ok(log[log.length - 1] === 'notice ACK refused (alarm ', 'rejection shown');
    // Run change: run_started, new frames, new state. Data cleared at run_started only.
    log.length = 0;
    sess.runStarted({ type: 'run_started', runId: 4, seed: 1 });
    ok(log.join() === 'reset' && store.sampleCount(APID_A) === 0 && g.alarms.length === 0, 'cleared on run_started');
    sess.packet(ground({ runId: 4, seq: 0, time: 0.1, v: 1 }));
    sess.message({ type: 'state', runId: 4, alarms: [], lastEventSeq: 0 });
    await sess.idle();
    ok(times(store).length === 1 && fetches === 1, 'state keeps the new frames and needs no backfill');
    // A packet of a new run without run_started also clears, once.
    log.length = 0;
    sess.packet(ground({ runId: 5, seq: 0, time: 0.2, v: 1 }));
    ok(log.join() === 'reset' && g.runId === 5 && store.sampleCount(APID_A) === 1, 'run change seen on a packet');
    // Reconnect (also a restarted server with the same run id and restarted sequence counts).
    log.length = 0;
    sess.hello({ type: 'hello', ground: 1, runId: 5, dictionaryHash: 5 });
    ok(store.sampleCount(APID_A) === 0 && log.join() === 'reset', 'reconnect clears');
    ok(sess.packet(ground({ runId: 5, seq: 0, time: 0.05, v: 2 })), 'a repeated sequence count is accepted after a reconnect');
    sess.message({ type: 'state', runId: 5, alarms: [], lastEventSeq: 0 });
    // A reconnect while the backfill is in flight abandons it.
    sess.hello({ type: 'hello', ground: 1, runId: 5, dictionaryHash: 5 });
    await sess.idle();
    ok(store.sampleCount(APID_A) === 0, 'stale backfill dropped');
    // No ground service: no backfill.
    const before = fetches;
    sess.hello({ type: 'hello', runId: 6 });
    sess.packet(ground({ runId: 6, seq: 0, time: 3, v: 1 }));
    sess.message({ type: 'state', runId: 6, alarms: [] });
    ok(fetches === before, 'no history without a ground service');
  });

  test('dictionary limits', () => {
    const age = limitFor(TG, 'navigation.gnssUpdateAge');
    ok(age.yellowHi === 1 && age.redHi === 3 && limitFor(TG, 'navigation.altitude') === null && limitFor(TG, 'nope') === null, 'lookup');
    ok(limitLevel(age, 1) === 0 && limitLevel(age, 1.01) === 1 && limitLevel(age, 3.01) === 2 && limitLevel(age, -1) === 0 && limitLevel(age, NaN) === 0 && limitLevel(null, 9) === 0, 'levels and ignore');
    const prop = limitFor(TG, 'fsw_status.propellant');
    ok(limitLevel(prop, 31000) === 0 && limitLevel(prop, 29999) === 1 && limitLevel(prop, 14999) === 2, 'low limits');
    const fix = limitFor(TG, 'gnss.fixType');
    ok(limitLevel(fix, 2) === 0 && limitLevel(fix, 1) === 1 && limitLevel(fix, 0) === 2, 'enum states');
    ok(limitLevel(limitFor(TG, 'catch_status.flags.aborted'), true) === 2 && limitLevel(limitFor(TG, 'fsw_status.flags.navValid'), false) === 2, 'boolean states');
    const d = createDictionary(TG);
    ok(d.limitFor('navigation.gnssUpdateAge') === age, 'through the dictionary');
  });

  test('alarmModel: link.all first, null and boolean values, console describe', () => {
    const list = [AL(1, 'active_unack', 'warning', { raisedAt: 1 }), AL(2, 'active_unack', 'warning', { key: 'link.all', title: 'All telemetry stale', raisedAt: 90, value: null, unit: '', apid: 0, limit: 'every received APID stale' })];
    const o = orderAlarms(list);
    ok(o[0].id === 2, 'an unacknowledged link.all leads even over older warnings');
    ok(bannerModel(o).text === 'WARNING All telemetry stale [limit every received APID stale] +1 more', bannerModel(o).text);
    ok(orderAlarms([list[0], { ...list[1], state: 'active_ack' }])[0].id === 1, 'once acknowledged it sorts normally');
    ok(bannerModel([AL(3, 'active_unack', 'caution', { value: false, unit: '' })]).text === 'CAUTION T3 false', 'boolean value');
    ok(bannerModel([AL(3, 'active_unack')], () => ({ title: 'Mine', value: '2 deg', limit: '' })).text === 'CAUTION Mine 2 deg', 'console text');
    ok(bannerModel([AL(1, 'active_ack', 'warning'), AL(2, 'active_unack', 'caution')]).level === 'warning', 'worst severity colors the banner');
  });

  test('groundModel: header MET', () => {
    const cfg = { apids: [APID_A], staleAfter: () => 1 };
    const g = createGroundModel();
    const s = mkStore();
    ok(Number.isNaN(g.view(s, 0, cfg).met), 'no data');
    s.ingest(ground({ seq: 0, time: 8, v: 1 }), 1);
    g.apply({ type: 'link', runId: 1, met: 7.6, lossPercent: 0, apids: {} }, 1);
    ok(g.view(s, 1.2, cfg).met === 8, 'newer packets win over the 2 Hz server value');
  });

  test('groundModel: state, alarm, link, ack_rejected', () => {
    const g = createGroundModel();
    const A = (id, state, severity = 'caution', extra = {}) => ({ id, key: 'k' + id, title: 'T' + id, severity, state, value: 1, unit: 'm', raisedAt: 5, ...extra });
    ok(g.apply({ type: 'hello', protocol: 1, ground: 1, dictionaryVersion: 2, dictionaryHash: 77, stale: { 272: 1, 256: 2.5 } }, 0), 'hello');
    ok(g.groundAvailable && g.dictionaryVersion === 2 && g.staleAfterFor(256, 9) === 2.5 && g.staleAfterFor(1, 9) === 9, 'hello fields');
    g.apply({ type: 'state', runId: 1, met: 12.5, groundTime: 13, alarms: [A(1, 'active_unack'), A(2, 'normal'), A(3, 'active_ack', 'warning')],
      link: { lossPercent: 1.5, apids: { 272: { state: 'ok', latencyMs: 4 }, 256: { state: 'stale', latencyMs: 9 } } } }, 100);
    ok(g.alarms.length === 2 && g.met === 12.5 && g.link.lossPercent === 1.5 && g.link.source === 'server', 'state reduces');
    approx(g.link.latencyMs, 9, 'worst latency');
    g.apply({ type: 'alarm', eventSeq: 1, kind: 'raised', t: 14, alarm: A(4, 'active_unack', 'warning') }, 101);
    g.apply({ type: 'alarm', eventSeq: 2, kind: 'acked', t: 15, alarm: A(1, 'active_ack') }, 101);
    ok(g.alarms.length === 3 && g.alarms.find((a) => a.id === 1).state === 'active_ack', 'alarm upsert');
    g.apply({ type: 'alarm', eventSeq: 3, kind: 'cleared', t: 16, alarm: A(3, 'normal', 'warning') }, 101);
    ok(g.alarms.length === 2 && !g.alarms.some((a) => a.id === 3), 'normal removes');
    ok(!g.apply({ type: 'alarm', eventSeq: 1, alarm: A(4, 'normal') }, 101) && g.alarms.some((a) => a.id === 4), 'older event ignored');
    g.apply({ type: 'link', runId: 1, met: 20, groundTime: 21, lossPercent: 0.5, apids: { 272: { state: 'ok', latencyMs: 3 } } }, 102);
    ok(g.met === 20 && g.link.lossPercent === 0.5 && g.alarms.length === 2, 'link keeps alarms');
    g.apply({ type: 'ack_rejected', alarmId: 4, reason: 'unknown alarm' }, 102);
    ok(g.rejections.length === 1 && g.rejections[0].reason === 'unknown alarm', 'rejection recorded');
    for (let i = 0; i < 20; i++) g.apply({ type: 'ack_rejected', alarmId: i, reason: 'x' }, 102);
    ok(g.rejections.length === 8, 'rejections bounded');
    ok(!g.apply({ type: 'mystery' }, 0) && !g.apply(null, 0) && !g.apply({}, 0), 'unknown ignored');
    g.apply({ type: 'state', runId: 2, met: 1, alarms: [] }, 103);
    ok(g.alarms.length === 0 && g.runId === 2 && g.rejections.length === 0, 'run change resets');
    g.apply({ type: 'run_started', runId: 3 }, 104);
    ok(g.runId === 3 && g.link === null, 'run_started resets');
    const v = g.version; g.apply({ type: 'link', runId: 3, lossPercent: 0, apids: {} }, 105);
    ok(g.version > v, 'version bumps');
  });

  test('groundModel: wall-clock fallback and local link', () => {
    const s = mkStore();
    s.ingest(ground({ seq: 0, time: 5, groundTime: 5.004, v: 1 }), 100);
    s.ingest(ground({ seq: 2, time: 6, groundTime: 6.004, v: 1 }), 101);
    const cfg = { apids: [APID_A, APID_B], staleAfter: (a) => (a === APID_A ? 1 : 2.5) };
    const L = localLink(s, 101.5, cfg);
    ok(L.source === 'local' && L.apids[APID_A].state === 'ok' && L.apids[APID_B].state === 'none', 'local ok and none');
    ok(L.apids[APID_A].lost === 1 && Math.abs(L.lossPercent - 100 / 3) < 1e-9, 'local loss');
    approx(L.latencyMs, 4, 'local latency ms', 1e-6);
    ok(localLink(s, 103, cfg).apids[APID_A].state === 'stale', 'local stale');
    approx(L.apids[APID_A].ageSec, 0.5, 'age');
    const g = createGroundModel({ linkTimeoutSec: 3 });
    ok(g.view(s, 101.5, cfg).source === 'local' && g.view(s, 101.5, cfg).met === 6, 'no server link: local');
    g.apply({ type: 'link', runId: 1, met: 7.5, lossPercent: 9, apids: { [APID_A]: { state: 'ok', latencyMs: 2 } } }, 101);
    const v1 = g.view(s, 102, cfg);
    ok(v1.source === 'server' && v1.met === 7.5 && v1.link.lossPercent === 9, 'fresh server link wins');
    const v2 = g.view(s, 104.5, cfg);
    ok(v2.source === 'local' && v2.met === 6 && v2.link.apids[APID_A].state === 'stale', 'silent server: fallback');
  });

  test('alarmModel: ordering', () => {
    const A = (id, state, severity, raisedAt) => ({ id, key: id, title: id, severity, state, raisedAt, value: 1, unit: 'm' });
    const list = [
      A('ack-w', 'active_ack', 'warning', 1), A('un-c-old', 'active_unack', 'caution', 2), A('un-w-new', 'active_unack', 'warning', 9),
      A('un-w-old', 'active_unack', 'warning', 3), A('rtn-c', 'rtn_unack', 'caution', 1), A('gone', 'normal', 'warning', 0), A('ack-c', 'active_ack', 'caution', 0),
    ];
    const o = orderAlarms(list);
    ok(o.map((a) => a.id).join() === 'un-w-old,un-w-new,rtn-c,un-c-old,ack-w,ack-c', 'unacked, severity, age: ' + o.map((a) => a.id).join());
    ok(list.length === 7 && list[0].id === 'ack-w', 'input not mutated');
    const same = orderAlarms([A('b', 'active_unack', 'caution', 1), A('a', 'active_unack', 'caution', 1)]);
    ok(same[0].id === 'a', 'tie broken by id');
    ok(orderAlarms([A('x', 'active_unack', 'caution', NaN), A('y', 'active_unack', 'caution', 4)])[0].id === 'y', 'unknown age last');
    const c = alarmCounts(list);
    ok(c.total === 6 && c.unacked === 4 && c.warning === 3 && c.caution === 3 && c.warningUnacked === 2 && c.cautionUnacked === 2 && c.returnedUnacked === 1, 'counts');
  });

  test('alarmModel: banner and ack messages', () => {
    const A = (id, state, severity, extra = {}) => ({ id, key: id, title: 'Gimbal limit', severity, state, raisedAt: 1, value: 14.93, unit: 'deg', ...extra });
    ok(bannerModel([]).level === 'none' && bannerModel([]).text === '' && bannerModel([]).ackId === null, 'empty');
    const b = bannerModel(orderAlarms([A(1, 'active_unack', 'warning')]));
    ok(b.text === 'WARNING Gimbal limit 14.9 deg' && b.level === 'warning' && b.flashing && b.ackId === 1, 'single: ' + b.text);
    const b2 = bannerModel(orderAlarms([A(1, 'active_ack', 'caution'), A(2, 'rtn_unack', 'caution', { value: NaN })]));
    ok(b2.text === 'CAUTION Gimbal limit (RTN) +1 more' && b2.ackId === 2 && b2.level === 'caution', 'rtn and more: ' + b2.text);
    const b3 = bannerModel(orderAlarms([A(1, 'active_ack', 'caution'), A(2, 'active_ack', 'warning', { raisedAt: 5 })]));
    ok(!b3.flashing && b3.ackId === null && b3.level === 'warning' && b3.counts.unacked === 0, 'all acked: steady, nothing to ack');
    ok(bannerModel([A(1, 'active_unack', 'caution', { value: 12345.6, unit: '' })]).text.includes('12346'), 'large value');
    ok(bannerModel([A(1, 'active_unack', 'caution', { value: 0.5 })]).text.endsWith('0.50 deg'), 'small value');
    ok(buildAckMessage(12) === '{"type":"ack","alarmId":12}' && buildAckMessage('a-1') === '{"type":"ack","alarmId":"a-1"}', 'ack message');
    ok(buildAckAllMessage() === '{"type":"ack_all"}', 'ack all');
  });

  test('headerModel: text, badge, rows', () => {
    ok(formatMet(0) === 'T+00:00.0' && formatMet(75.34) === 'T+01:15.3' && formatMet(NaN) === 'T+--:--.-' && formatMet(-1) === 'T+--:--.-', 'met');
    ok(lossText({ lossPercent: 1.26 }) === '1.3' && lossText(null) === '--' && latencyText({ latencyMs: 4.4 }) === '4' && latencyText({ latencyMs: NaN }) === '--', 'loss and latency');
    const L = (loss, ...states) => ({ lossPercent: loss, apids: Object.fromEntries(states.map((s, i) => [i, { state: s }])) });
    ok(linkBadge('open', L(0, 'ok', 'ok')).text === 'LINK UP' && linkBadge('open', L(0, 'ok', 'ok')).cls === 'green', 'up');
    ok(linkBadge('open', L(0, 'stale', 'none')).text === 'NO TLM' && linkBadge('open', L(0, 'none', 'none')).text === 'LINK UP', 'no tlm only after data seen');
    ok(linkBadge('open', L(3, 'ok')).cls === 'amber' && linkBadge('open', L(11, 'ok')).cls === 'red', 'loss thresholds');
    ok(linkBadge('connecting', null).cls === 'amber' && linkBadge('reconnecting', null).text === 'RECONNECTING' && linkBadge('closed', null).cls === 'red', 'conn states');
    ok(linkBadge('error:protocol version 2 unsupported', null).text === 'PROTOCOL ERROR' && linkBadge('open', null).text === 'LINK UP', 'error and null link');
    const rows = staleRows({ apids: { 256: { state: 'ok', ageSec: 0.25 }, 272: { state: 'stale', ageSec: 3.04 } } }, [[256, 'FSW'], [272, 'NAV'], [320, 'GNSS']]);
    ok(rows.map((r) => r.text).join() === 'OK,STALE,NO DATA' && rows[1].ageText === '3.0 s' && rows[2].ageText === '--' && rows[0].name === 'FSW', 'rows');
    ok(staleChip(rows).text === 'TLM STALE 1' && staleChip(rows).cls === 'bad', 'chip stale');
    ok(staleChip(rows.filter((r) => r.state === 'ok')).text === 'TLM OK' && staleChip([rows[2]]).text === 'TLM --', 'chip ok and empty');
    const m = headerModel({ met: 61, link: L(0, 'ok') }, 'open', [[0, 'X']]);
    ok(m.met === 'T+01:01.0' && m.badge.text === 'LINK UP' && m.loss === '0.0' && m.latency === '--' && m.chip.text === 'TLM OK', 'headerModel');
  });

  await testAsync('DOM modules load under node stubs', async () => {
    for (const name of ['widgets', 'header', 'charts', 'timeline', 'canvasUtil', 'perfMonitor', 'session']) {
      const mod = await import('../js/console/' + name + '.js');
      ok(Object.keys(mod).length > 0, name + ' exports');
    }
    const W = await import('../js/console/widgets.js');
    ok(['readouts', 'lamps', 'table', 'details', 'note', 'stack', 'chart'].every((t) => W.widgetTypes().includes(t)), 'generic widget types');
    W.registerWidget('probe', () => ({ el: null }));
    ok(W.widgetTypes().includes('probe') && W.build({ type: 'probe' }, {}).el === null, 'registerWidget');
    let threw = false;
    try { W.build({ type: 'nope' }, {}); } catch (e) { threw = /unknown widget type/.test(e.message); }
    ok(threw, 'unknown widget type throws');
  });
}
