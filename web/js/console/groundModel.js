// Ground service state of a console: reduces the JSON messages of docs/protocol/ground_service.md
// (hello, state, link, alarm, ack_rejected) into {alarms, link, met}. Pure module (no DOM, no clock:
// wall time is passed in and used only for link staleness).
//
// Ordering rules (docs/protocol/ground_service.md and telemetry_stream.md):
//   - join order is hello, value table frames, state; on a run change it is run_started, some frames of
//     the new run, then the new state;
//   - every state replaces the alarm table and the link model;
//   - alarm messages carry no runId: they are applied only when eventSeq is newer than the last state's
//     lastEventSeq, and are ignored between run_started and the new run's state;
//   - a skipped eventSeq is reported by takeGap(); the console fills it from /api/v1/alarms with
//     applyEvents();
//   - link.groundTime is not monotonic while the downlink is silent, so nothing is ordered by it.
//
// The ground service is the authority for link health (it counts per-APID loss before any per-client
// queue). When it sends no link message (older server, or silence for linkTimeoutSec of wall time),
// view() falls back to link health computed from the local telemetry store.

export const LINK_TIMEOUT_SEC = 3; // [s] wall time without a link message before the local fallback is used
export const DEFAULT_STALE_AFTER_SEC = 1.0; // [s] local fallback, matches the existing console (2.5 s for slow APIDs)
export const REJECTION_LIMIT = 8;

// Local link view from a telemetry store. cfg: {apids: [apid...], staleAfter: (apid) => seconds}.
// Same shape as the server link message minus the server-only fields.
export function localLink(store, wallNow, cfg) {
  const apids = {};
  for (const apid of cfg.apids) {
    const w = store.lastWall[apid];
    const c = store.counts[apid];
    if (w === undefined) { apids[apid] = { state: 'none', received: c ? c.received : 0, lost: c ? c.lost : 0, ageSec: NaN }; continue; }
    const age = wallNow - w;
    apids[apid] = {
      state: age > cfg.staleAfter(apid) ? 'stale' : 'ok',
      received: c.received, lost: c.lost, lastSeq: store.lastSeq[apid], ageSec: age,
      onboardTime: store.latestTime[apid],
    };
  }
  return {
    source: 'local', lossPercent: store.lossPercent(), latencyMs: Number.isFinite(store.latency) ? store.latency * 1000 : NaN, apids,
  };
}

export function createGroundModel(opts = {}) {
  const linkTimeout = opts.linkTimeoutSec === undefined ? LINK_TIMEOUT_SEC : opts.linkTimeoutSec;
  const m = {
    groundAvailable: false, // hello announced a ground service
    dictionaryVersion: null, dictionaryHash: null,
    staleAfter: {}, // apid -> seconds, from hello
    runId: null,
    met: NaN, // onboard mission elapsed time from the server [s]
    groundTime: NaN,
    alarms: [], // every alarm not Normal, in arrival order (use alarmModel.orderAlarms)
    link: null, // last server link message, or null
    linkWall: -Infinity, // wall time of the last server link message
    rejections: [], // recent ack_rejected {alarmId, reason}, newest last
    lastEventSeq: -1, // newest alarm eventSeq seen, -1 before a state that carries one
    stateReceived: false, // a state of the current run has arrived, so the alarm table is known
    version: 0, // bumps on every change
  };
  const byId = new Map();
  const seqById = new Map(); // alarm id -> eventSeq of the transition applied last
  let snapshotSeq = -1; // lastEventSeq of the last state
  let awaitingState = false; // between run_started and the new run's state
  let gapSince = null; // fetch /api/v1/alarms?since=gapSince

  function setAlarms(list) {
    byId.clear();
    for (const a of list) if (a.state !== 'normal') byId.set(a.id, a);
    m.alarms = [...byId.values()];
  }
  function reset(runId = null) {
    byId.clear(); seqById.clear();
    snapshotSeq = -1; gapSince = null; awaitingState = false;
    m.alarms = []; m.link = null; m.linkWall = -Infinity; m.met = NaN; m.groundTime = NaN;
    m.rejections = []; m.lastEventSeq = -1; m.stateReceived = false; m.runId = runId; m.version++;
  }
  function upsert(a, seq) {
    if (a.state === 'normal') byId.delete(a.id); else byId.set(a.id, a); // alarm records in normal are gone
    if (Number.isFinite(seq)) seqById.set(a.id, seq);
  }
  function linkFrom(msg, wallNow) {
    m.link = { source: 'server', lossPercent: msg.lossPercent, latencyMs: NaN, apids: msg.apids || {}, groundTime: msg.groundTime };
    let lat = NaN;
    for (const a of Object.values(m.link.apids)) if (Number.isFinite(a.latencyMs) && !(a.latencyMs <= lat)) lat = a.latencyMs;
    m.link.latencyMs = lat; // worst per-APID latency
    m.linkWall = wallNow;
  }
  // False for a late message of an older run (drop it). A newer run resets the model. Server restarts
  // restart the run counter, which is why hello resets the model.
  function checkRun(msg) {
    if (msg.runId === undefined || msg.runId === m.runId) return true;
    if (m.runId !== null && msg.runId < m.runId) return false;
    reset(msg.runId);
    return true;
  }

  // Apply one parsed JSON message. Returns true if the model changed.
  m.apply = (msg, wallNow = 0) => {
    if (!msg || typeof msg.type !== 'string') return false;
    switch (msg.type) {
      case 'hello': // a new connection: everything derived from the previous one is void
        reset(msg.runId === undefined ? null : msg.runId);
        m.groundAvailable = Number(msg.ground) >= 1;
        m.dictionaryVersion = msg.dictionaryVersion === undefined ? null : msg.dictionaryVersion;
        m.dictionaryHash = msg.dictionaryHash === undefined ? null : msg.dictionaryHash;
        m.staleAfter = msg.stale ? { ...msg.stale } : {};
        return true;
      case 'run_started':
        reset(msg.runId === undefined ? null : msg.runId);
        awaitingState = true;
        return true;
      case 'state':
        if (!checkRun(msg)) return false;
        setAlarms(Array.isArray(msg.alarms) ? msg.alarms : []);
        snapshotSeq = Number.isFinite(msg.lastEventSeq) ? msg.lastEventSeq : -1;
        m.lastEventSeq = snapshotSeq;
        seqById.clear(); gapSince = null; awaitingState = false; m.stateReceived = true;
        if (Number.isFinite(msg.met)) m.met = msg.met;
        if (Number.isFinite(msg.groundTime)) m.groundTime = msg.groundTime;
        if (msg.link) linkFrom(msg.link, wallNow);
        m.version++;
        return true;
      case 'link':
        if (!checkRun(msg)) return false;
        if (Number.isFinite(msg.met)) m.met = msg.met;
        if (Number.isFinite(msg.groundTime)) m.groundTime = msg.groundTime;
        linkFrom(msg, wallNow);
        m.version++;
        return true;
      case 'alarm': {
        if (awaitingState || !msg.alarm || msg.alarm.id === undefined) return false;
        if (Number.isFinite(msg.eventSeq)) {
          if (msg.eventSeq <= m.lastEventSeq) return false; // already in the snapshot, or a duplicate
          if (m.lastEventSeq >= 0 && msg.eventSeq > m.lastEventSeq + 1 && gapSince === null) gapSince = m.lastEventSeq;
          m.lastEventSeq = msg.eventSeq;
        }
        upsert(msg.alarm, msg.eventSeq);
        m.alarms = [...byId.values()];
        m.version++;
        return true;
      }
      case 'ack_rejected':
        m.rejections.push({ alarmId: msg.alarmId, reason: msg.reason });
        if (m.rejections.length > REJECTION_LIMIT) m.rejections.shift();
        m.version++;
        return true;
      default:
        return false; // unknown types are ignored (protocol rule)
    }
  }

  // The pending event gap as {runId, since}, or null. Taking it clears it.
  m.takeGap = () => {
    if (gapSince === null) return null;
    const g = { runId: m.runId, since: gapSince };
    gapSince = null;
    return g;
  };

  // Apply events fetched from /api/v1/alarms (same objects as alarm messages, without "type"). An
  // event never overrides a newer transition of the same alarm. Returns how many were applied.
  m.applyEvents = (runId, events) => {
    if (runId !== m.runId || awaitingState) return 0;
    let n = 0;
    for (const e of [...events].sort((a, b) => a.eventSeq - b.eventSeq)) {
      if (!e || !e.alarm || !Number.isFinite(e.eventSeq)) continue;
      const have = seqById.has(e.alarm.id) ? seqById.get(e.alarm.id) : snapshotSeq;
      if (e.eventSeq <= have) continue;
      upsert(e.alarm, e.eventSeq);
      if (e.eventSeq > m.lastEventSeq) m.lastEventSeq = e.eventSeq;
      n++;
    }
    if (n) { m.alarms = [...byId.values()]; m.version++; }
    return n;
  };

  // Link to display at wall time wallNow: the server's while it is fresh, otherwise computed from the
  // local store. localCfg: {apids, staleAfter(apid)} for localLink.
  m.view = (store, wallNow, localCfg) => {
    const fresh = m.link && wallNow - m.linkWall <= linkTimeout;
    const link = fresh ? m.link : localLink(store, wallNow, localCfg);
    // MET: the newer of the 2 Hz server value and the newest packet seen here; NaN before any data.
    const local = store.totalReceived > 0 ? store.met : NaN;
    const met = Number.isFinite(m.met) && fresh ? (local > m.met ? local : m.met) : local;
    return { alarms: m.alarms, alarmsKnown: m.stateReceived, link, met, source: link.source };
  };

  m.staleAfterFor = (apid, fallback) => (m.staleAfter[apid] !== undefined ? m.staleAfter[apid] : fallback);
  m.reset = reset;
  return m;
}
