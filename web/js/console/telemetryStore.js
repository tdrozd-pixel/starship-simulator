// Per-parameter ring buffers and latest values for downlinked telemetry. Pure module (no DOM).
// x is onboard time [s]. Rings are allocated up front; live ingest allocates only the decoded packet.
// The console supplies its chart columns (groups) and the payload decoder, so the store is generic.
export const DEFAULT_CAPACITY = 6000;

// groups: { [apid]: { names: [paramPath...], fill: (decoded, row) => void } }
//   names are the stored columns in order (display units); fill writes one value per column into row.
//   APIDs without a group still get latest values, counts and sequence accounting, but no history.
// decode: (apid, payloadDataView) => decodedObject | null   (dictionary.decodePayload)
class Group {
  constructor(spec, capacity) {
    this.spec = spec;
    this.capacity = capacity;
    this.t = new Float64Array(capacity);
    this.cols = spec.names.map(() => new Float64Array(capacity));
    this.row = new Float64Array(spec.names.length);
    this.clear();
  }
  clear() { this.head = 0; this.count = 0; }
  firstIndex() { return (this.head - this.count + this.capacity) % this.capacity; }
  firstTime() { return this.count ? this.t[this.firstIndex()] : NaN; }
  push(t, decoded) {
    this.spec.fill(decoded, this.row);
    const h = this.head;
    this.t[h] = t;
    for (let c = 0; c < this.cols.length; c++) this.cols[c][h] = this.row[c];
    this.head = (h + 1) % this.capacity;
    if (this.count < this.capacity) this.count++;
  }
  // Insert older samples before the live ones and rebuild the ring once. items: [{time, d}] time
  // ordered, strictly older than the oldest live sample, at most capacity - count long.
  prepend(items) {
    const n = items.length, nc = this.cols.length, total = n + this.count;
    const first = this.firstIndex();
    const oldT = new Float64Array(this.count);
    copyRing(this.t, oldT, first, this.count, this.capacity);
    for (let i = 0; i < n; i++) this.t[i] = items[i].time;
    this.t.set(oldT, n);
    for (let c = 0; c < nc; c++) {
      const old = new Float64Array(this.count);
      copyRing(this.cols[c], old, first, this.count, this.capacity);
      this.cols[c].set(old, n);
    }
    for (let i = 0; i < n; i++) {
      this.spec.fill(items[i].d, this.row);
      for (let c = 0; c < nc; c++) this.cols[c][i] = this.row[c];
    }
    this.head = total % this.capacity;
    this.count = total;
  }
  // Samples with t >= tMin as [x, y...] for the requested names: Float64Array views into per-group
  // scratch buffers (no per-call array allocation beyond the small view objects). Valid until the
  // next window() call on this group; consumers must copy or consume them immediately.
  window(tMin, names) {
    const first = this.firstIndex();
    let lo = 0, hi = this.count;
    while (lo < hi) { // samples are time ordered: binary search the first t >= tMin
      const mid = (lo + hi) >> 1;
      if (this.t[(first + mid) % this.capacity] < tMin) lo = mid + 1; else hi = mid;
    }
    const n = this.count - lo;
    const start = (first + lo) % this.capacity;
    if (!this.scratchT) {
      this.scratchT = new Float64Array(this.capacity);
      this.scratch = this.cols.map(() => null);
    }
    copyRing(this.t, this.scratchT, start, n, this.capacity);
    const out = [this.scratchT.subarray(0, n)];
    for (const nm of names) {
      const c = this.spec.names.indexOf(nm);
      if (!this.scratch[c]) this.scratch[c] = new Float64Array(this.capacity);
      copyRing(this.cols[c], this.scratch[c], start, n, this.capacity);
      out.push(this.scratch[c].subarray(0, n));
    }
    return out;
  }
}

function copyRing(src, dst, start, n, cap) {
  if (start + n <= cap) { dst.set(src.subarray(start, start + n)); return; }
  const a = cap - start;
  dst.set(src.subarray(start, cap));
  dst.set(src.subarray(0, n - a), a);
}

// 14-bit CCSDS sequence rule: returns the number of lost packets between the last accepted sequence
// count and this one, or -1 when the packet is a duplicate or older than the newest (out of order).
export function sequenceGap(last, seq) {
  if (last === undefined) return 0;
  if (seq === last) return -1;
  const gap = (seq - ((last + 1) & 0x3fff)) & 0x3fff;
  return gap > 0x2000 ? -1 : gap;
}

export function createTelemetryStore({ groups: specs, capacity = DEFAULT_CAPACITY, decode }) {
  const groups = {};
  const paramApid = {}; // stored column path -> APID
  for (const [apid, spec] of Object.entries(specs)) {
    groups[apid] = new Group(spec, capacity);
    for (const n of spec.names) paramApid[n] = Number(apid);
  }
  const s = {
    runId: null,
    paramApid,
    latest: {}, // apid -> decoded object
    latestTime: {}, // apid -> onboard time [s]
    lastWall: {}, // apid -> wall-clock seconds of the last accepted packet (staleness only)
    counts: {}, // apid -> {received, lost}
    lastSeq: {},
    met: 0, // newest onboard time seen [s]
    latency: NaN, // latest groundTime - onboard time [s]
    totalReceived: 0,
    badPackets: 0,
    version: 0, // bumps on every accepted packet, reset and backfill: cheap "data changed" check for redraws
  };

  function reset() {
    s.latest = {}; s.latestTime = {}; s.lastWall = {}; s.counts = {}; s.lastSeq = {};
    s.met = 0; s.latency = NaN; s.totalReceived = 0; s.badPackets = 0; s.version++;
    for (const g of Object.values(groups)) g.clear();
  }

  // Feed a decoded ground frame ({kind:'packet', ...}). Returns true if accepted as a new packet.
  s.ingest = (pkt, wallNow = 0) => {
    if (s.runId !== pkt.runId) { reset(); s.runId = pkt.runId; }
    const apid = pkt.apid;
    const gap = sequenceGap(s.lastSeq[apid], pkt.seq);
    if (gap < 0) return false; // replayed duplicate or out of order
    const d = decode(apid, pkt.payload);
    if (!d) { s.badPackets++; return false; }
    const c = s.counts[apid] || (s.counts[apid] = { received: 0, lost: 0 });
    c.lost += gap;
    c.received++;
    s.lastSeq[apid] = pkt.seq;
    s.totalReceived++;
    s.version++;
    s.latest[apid] = d;
    s.latestTime[apid] = pkt.time;
    s.lastWall[apid] = wallNow;
    if (pkt.time > s.met) s.met = pkt.time;
    s.latency = pkt.groundTime - pkt.time;
    const g = groups[apid];
    if (g) g.push(pkt.time, d);
    return true;
  };

  // Merge archived history (decoded ground frames from /api/v1/history) older than the oldest live
  // sample of each group into the chart rings, rebuilding each ring once. Backfilled frames bypass
  // loss and sequence accounting and never change latest values, counts or the newest time.
  //   - frames of another run than the store's are ignored (a store with no run adopts the frames' run);
  //   - a group with no live sample accepts every frame; otherwise only frames strictly older than its
  //     oldest live sample (overlap with live data is dropped);
  //   - frames are sorted by onboard time and equal times are dropped;
  //   - the ring keeps all live samples and the newest backfilled ones that still fit the capacity.
  // Returns {merged, perApid: {apid: n}, otherRun, bad}.
  s.backfill = (frames) => {
    const res = { merged: 0, perApid: {}, otherRun: 0, bad: 0 };
    const byApid = {};
    for (const f of frames) {
      if (!f || f.kind !== 'packet' || !groups[f.apid]) continue;
      if (s.runId === null) s.runId = f.runId;
      if (f.runId !== s.runId) { res.otherRun++; continue; }
      (byApid[f.apid] || (byApid[f.apid] = [])).push(f);
    }
    for (const [apid, list] of Object.entries(byApid)) {
      const g = groups[apid];
      const liveFirst = g.count ? g.firstTime() : Infinity;
      const items = [];
      for (const f of list) {
        if (!(f.time < liveFirst)) continue;
        const d = decode(Number(apid), f.payload);
        if (!d) { res.bad++; continue; }
        items.push({ time: f.time, d });
      }
      items.sort((a, b) => a.time - b.time);
      const uniq = [];
      for (const it of items) if (!uniq.length || it.time > uniq[uniq.length - 1].time) uniq.push(it);
      const room = capacity - g.count;
      const keep = room >= uniq.length ? uniq : uniq.slice(uniq.length - Math.max(0, room));
      if (!keep.length) continue;
      g.prepend(keep);
      res.perApid[apid] = keep.length;
      res.merged += keep.length;
    }
    if (res.merged) s.version++;
    return res;
  };

  s.reset = reset;
  s.sampleCount = (apid) => (groups[apid] ? groups[apid].count : 0);
  // Oldest onboard time held for an APID's history [s], NaN when empty or the APID has no group.
  s.firstTime = (apid) => (groups[apid] ? groups[apid].firstTime() : NaN);
  // Series for charts: all names must belong to one APID. Returns [x, y...].
  s.series = (names, tMin) => groups[paramApid[names[0]]].window(tMin, names);
  s.lossPercent = () => {
    let r = 0, l = 0;
    for (const c of Object.values(s.counts)) { r += c.received; l += c.lost; }
    return r + l > 0 ? 100 * l / (r + l) : 0;
  };
  return s;
}
