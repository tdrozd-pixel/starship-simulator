// History backfill client for GET /api/v1/history (docs/protocol/ground_service.md). Pure module: the
// fetch function is injected, so it runs under node. Not a clock: all times are onboard time [s].
//
// Join order (a console does this once per connection or run):
//   1. open /ws/telemetry and read hello (run id, ground service availability);
//   2. let the first live packets arrive, so store.firstTime(apid) is known;
//   3. await history.backfill(runId): per APID, fetch from = firstLive - windowSec to = firstLive - epsilon,
//      decode the returned ground frames and hand them to store.backfill.
// Live data is never touched: backfill only fills the part of the ring older than the live samples.
import { decodeGroundFrame, GROUND_HEADER_SIZE } from './ccsds.js';

export const DEFAULT_POINTS = 1500; // server default; hard max 4000
export const MAX_POINTS = 4000;
export const DEFAULT_EPSILON = 0.001; // [s] gap kept between history and the first live sample

// Request URL. params: {run, apid, from, to, points, rank: [path...]}. Times [s] with microsecond
// resolution; `rank` is repeated once per path (the server picks the dominant normalized series).
export function buildHistoryUrl(base, { run, apid, from, to, points = DEFAULT_POINTS, rank = [] }) {
  const q = [];
  if (run !== undefined && run !== null) q.push('run=' + encodeURIComponent(String(run)));
  q.push('apid=' + Number(apid));
  q.push('from=' + Number(from).toFixed(6));
  q.push('to=' + Number(to).toFixed(6));
  q.push('points=' + Math.max(1, Math.min(MAX_POINTS, Math.floor(points))));
  for (const r of rank) q.push('rank=' + encodeURIComponent(r));
  return base + '/api/v1/history?' + q.join('&');
}

// Split a body of concatenated ground frames (24-byte header with the packet length at offset 12) and
// decode each. Returns {frames: [decodedPacket...], errors: n}; stops at the first malformed frame.
export function decodeFrames(buf) {
  const frames = [];
  let errors = 0;
  const dv = new DataView(buf);
  let off = 0;
  while (off < buf.byteLength) {
    if (off + GROUND_HEADER_SIZE > buf.byteLength) { errors++; break; }
    const len = GROUND_HEADER_SIZE + dv.getUint16(off + 12, true);
    if (off + len > buf.byteLength) { errors++; break; }
    const r = decodeGroundFrame(buf.slice(off, off + len));
    if (r.kind === 'packet') frames.push(r); else errors++;
    off += len;
  }
  return { frames, errors };
}

// opts: {fetch, store, baseUrl = '', points, windowSec = 600, epsilon, rank: {apid: [paths]}, apids}
//   fetch(url) -> Promise<{ok, status, arrayBuffer(), json?(), headers?}>   (window.fetch fits)
//   apids defaults to every APID with a store group (the ones that have chart history).
export function createHistoryClient(opts) {
  const doFetch = opts.fetch;
  const store = opts.store;
  const base = opts.baseUrl || '';
  const points = opts.points || DEFAULT_POINTS;
  const windowSec = opts.windowSec === undefined ? 600 : opts.windowSec;
  const epsilon = opts.epsilon === undefined ? DEFAULT_EPSILON : opts.epsilon;
  const rank = opts.rank || {};
  const apidList = () => opts.apids || [...new Set(Object.values(store.paramApid))];

  // One APID: returns {ok, status, frames, errors, url} (frames empty on failure).
  async function fetchApid(run, apid, from, to) {
    const ranked = rank[apid] || [];
    let url = buildHistoryUrl(base, { run, apid, from, to, points, rank: ranked });
    let res = await doFetch(url);
    if (res.status === 409 && ranked.length) { // dictionary hash mismatch: ranking refused, stride still served
      url = buildHistoryUrl(base, { run, apid, from, to, points });
      res = await doFetch(url);
    }
    if (!res.ok) return { ok: false, status: res.status, frames: [], errors: 0, url };
    const { frames, errors } = decodeFrames(await res.arrayBuffer());
    return { ok: true, status: res.status, frames, errors, url };
  }

  // Backfill every APID that already has live samples. Never throws: failures are reported per APID.
  // Returns {merged, perApid: {apid: {requested, received, merged, error?}}}.
  async function backfill(run = store.runId) {
    const out = { merged: 0, perApid: {} };
    for (const apid of apidList()) {
      const first = store.firstTime(apid);
      if (!Number.isFinite(first)) { out.perApid[apid] = { requested: false, error: 'no live samples yet' }; continue; }
      const to = first - epsilon;
      const from = Math.max(0, to - windowSec);
      if (to <= from) { out.perApid[apid] = { requested: false, error: 'empty window' }; continue; }
      try {
        const r = await fetchApid(run, apid, from, to);
        if (!r.ok) { out.perApid[apid] = { requested: true, received: 0, merged: 0, error: 'HTTP ' + r.status }; continue; }
        const m = store.backfill(r.frames);
        const n = m.perApid[apid] || 0;
        out.perApid[apid] = { requested: true, received: r.frames.length, merged: n };
        out.merged += n;
      } catch (e) {
        out.perApid[apid] = { requested: true, received: 0, merged: 0, error: String(e && e.message || e) };
      }
    }
    return out;
  }

  return { fetchApid, backfill, buildUrl: (p) => buildHistoryUrl(base, p) };
}
