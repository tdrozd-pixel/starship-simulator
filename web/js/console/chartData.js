// Chart data assembly. Pure module (no DOM, no uPlot).
// A chart series is {param, label, color, dash?}; x is onboard time [s]. The store maps each stored
// column name to its APID (store.paramApid), so one chart may mix packets: columns are aligned on time.
import { createAligner } from './decimate.js';

const sharedAlign = createAligner();

// Build [x, y...] for a series list. Typed-array views into store scratch: consume before the next
// store.series call on the same APID.
export function buildData(store, series, tMin, align = sharedAlign) {
  const byApid = new Map();
  series.forEach((s, i) => {
    const a = store.paramApid[s.param];
    if (a === undefined) throw new Error('chart parameter is not a stored column: ' + s.param);
    if (!byApid.has(a)) byApid.set(a, []);
    byApid.get(a).push(i);
  });
  const tables = [], order = [];
  for (const [, idxs] of byApid) {
    tables.push(store.series(idxs.map((i) => series[i].param), tMin));
    order.push(idxs);
  }
  if (tables.length === 1) return tables[0];
  const joined = align(tables);
  // joined is [x, ...columns in table order]; restore series order.
  const out = [joined[0]];
  let col = 1;
  const placed = new Array(series.length);
  for (const idxs of order) for (const i of idxs) placed[i] = joined[col++];
  for (let i = 0; i < placed.length; i++) out.push(placed[i]);
  return out;
}
