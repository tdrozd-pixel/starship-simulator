// Ground service state of a console: reduces the JSON messages of docs/protocol/ground_service.md
// (hello, state, link, alarm, ack_rejected) into {alarms, link, met}. Pure module (no DOM, no clock:
// wall time is passed in and used only for link staleness).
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
    lastEventSeq: -1,
    version: 0, // bumps on every change
  };
  const byId = new Map();

  function setAlarms(list) {
    byId.clear();
    for (const a of list) if (a.state !== 'normal') byId.set(a.id, a);
    m.alarms = [...byId.values()];
  }
  function reset(runId = null) {
    byId.clear();
    m.alarms = []; m.link = null; m.linkWall = -Infinity; m.met = NaN; m.groundTime = NaN;
    m.rejections = []; m.lastEventSeq = -1; m.runId = runId; m.version++;
  }
  function linkFrom(msg, wallNow) {
    m.link = { source: 'server', lossPercent: msg.lossPercent, latencyMs: NaN, apids: msg.apids || {}, groundTime: msg.groundTime };
    let lat = NaN;
    for (const a of Object.values(m.link.apids)) if (Number.isFinite(a.latencyMs) && !(a.latencyMs <= lat)) lat = a.latencyMs;
    m.link.latencyMs = lat; // worst per-APID latency
    m.linkWall = wallNow;
  }
  function checkRun(msg) {
    if (msg.runId !== undefined && msg.runId !== m.runId) reset(msg.runId);
  }

  // Apply one parsed JSON message. Returns true if the model changed.
  m.apply = (msg, wallNow = 0) => {
    if (!msg || typeof msg.type !== 'string') return false;
    switch (msg.type) {
      case 'hello':
        m.groundAvailable = Number(msg.ground) >= 1;
        m.dictionaryVersion = msg.dictionaryVersion === undefined ? null : msg.dictionaryVersion;
        m.dictionaryHash = msg.dictionaryHash === undefined ? null : msg.dictionaryHash;
        m.staleAfter = msg.stale ? { ...msg.stale } : {};
        m.version++;
        return true;
      case 'run_started':
        reset(msg.runId === undefined ? null : msg.runId);
        return true;
      case 'state':
        checkRun(msg);
        setAlarms(Array.isArray(msg.alarms) ? msg.alarms : []);
        m.lastEventSeq = -1;
        if (Number.isFinite(msg.met)) m.met = msg.met;
        if (Number.isFinite(msg.groundTime)) m.groundTime = msg.groundTime;
        if (msg.link) linkFrom(msg.link, wallNow);
        m.version++;
        return true;
      case 'link':
        checkRun(msg);
        if (Number.isFinite(msg.met)) m.met = msg.met;
        if (Number.isFinite(msg.groundTime)) m.groundTime = msg.groundTime;
        linkFrom(msg, wallNow);
        m.version++;
        return true;
      case 'alarm': {
        if (!msg.alarm || msg.alarm.id === undefined) return false;
        if (Number.isFinite(msg.eventSeq)) {
          if (msg.eventSeq < m.lastEventSeq) return false; // late duplicate of an older event
          m.lastEventSeq = msg.eventSeq;
        }
        if (msg.alarm.state === 'normal') byId.delete(msg.alarm.id); else byId.set(msg.alarm.id, msg.alarm);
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

  // Link to display at wall time wallNow: the server's while it is fresh, otherwise computed from the
  // local store. localCfg: {apids, staleAfter(apid)} for localLink.
  m.view = (store, wallNow, localCfg) => {
    const fresh = m.link && wallNow - m.linkWall <= linkTimeout;
    const link = fresh ? m.link : localLink(store, wallNow, localCfg);
    const met = Number.isFinite(m.met) && fresh ? m.met : store.met;
    return { alarms: m.alarms, link, met, source: link.source };
  };

  m.staleAfterFor = (apid, fallback) => (m.staleAfter[apid] !== undefined ? m.staleAfter[apid] : fallback);
  m.reset = reset;
  return m;
}
