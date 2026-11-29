// Text and state of the common console header. Pure module (no DOM).
import { fmt } from './paramFormat.js';

// Onboard mission elapsed time as "T+MM:SS.t".
export function formatMet(t) {
  if (!Number.isFinite(t) || t < 0) return 'T+--:--.-';
  const tenths = Math.floor(t * 10 + 1e-6); // round to tenths first, then split
  const m = Math.floor(tenths / 600);
  const rem = tenths - m * 600;
  const s = Math.floor(rem / 10);
  return 'T+' + String(m).padStart(2, '0') + ':' + String(s).padStart(2, '0') + '.' + (rem % 10);
}

// PLACEHOLDER thresholds for the link badge (the ground service raises the real link alarms).
export const LOSS_CAUTION_PERCENT = 2;
export const LOSS_WARNING_PERCENT = 10;

export function lossText(link) { return link && Number.isFinite(link.lossPercent) ? fmt(link.lossPercent, 1) : '--'; }
export function latencyText(link) { return link && Number.isFinite(link.latencyMs) ? fmt(link.latencyMs, 0) : '--'; }

const CONN = {
  open: ['LINK UP', 'green'], connecting: ['CONNECTING', 'amber'], reconnecting: ['RECONNECTING', 'amber'], closed: ['CLOSED', 'red'],
};
// Link badge from the socket state ('open', 'connecting', 'reconnecting', 'closed', 'error:...') and the
// link model. While open: every seen APID stale -> NO TLM (red); loss over the thresholds -> amber/red.
export function linkBadge(connState, link) {
  if (typeof connState === 'string' && connState.startsWith('error:')) return { text: 'PROTOCOL ERROR', cls: 'red' };
  const c = CONN[connState];
  if (!c) return { text: String(connState || '--').toUpperCase(), cls: 'red' };
  if (connState !== 'open' || !link) return { text: c[0], cls: c[1] };
  const states = Object.values(link.apids || {}).map((a) => a.state);
  if (states.length && states.some((s) => s !== 'none') && states.every((s) => s !== 'ok')) return { text: 'NO TLM', cls: 'red' };
  if (link.lossPercent > LOSS_WARNING_PERCENT) return { text: 'LINK LOSS', cls: 'red' };
  if (link.lossPercent > LOSS_CAUTION_PERCENT) return { text: 'LINK DEGRADED', cls: 'amber' };
  return { text: c[0], cls: c[1] };
}

const STATE_TEXT = { ok: 'OK', stale: 'STALE', none: 'NO DATA' };
// Rows of the staleness popover, in the given APID order. apids: [[apid, name]...].
export function staleRows(link, apids) {
  return apids.map(([apid, name]) => {
    const a = link && link.apids ? link.apids[apid] : undefined;
    const state = a ? a.state : 'none';
    return {
      apid: Number(apid), name, state, text: STATE_TEXT[state] || 'NO DATA',
      ageText: a && Number.isFinite(a.ageSec) ? a.ageSec.toFixed(1) + ' s' : '--',
    };
  });
}

// One chip summarising the rows: "TLM --" before any data, "TLM OK", "TLM STALE n".
export function staleChip(rows) {
  const n = rows.filter((r) => r.state === 'stale').length;
  if (rows.every((r) => r.state === 'none')) return { text: 'TLM --', cls: '' };
  if (n) return { text: 'TLM STALE ' + n, cls: 'bad' };
  return { text: 'TLM OK', cls: 'ok' };
}

// Everything the header shows, from the ground view ({alarms, link, met}) and the socket state.
export function headerModel(view, connState, apids) {
  const rows = staleRows(view.link, apids);
  return {
    met: formatMet(view.met),
    badge: linkBadge(connState, view.link),
    loss: lossText(view.link),
    latency: latencyText(view.link),
    rows,
    chip: staleChip(rows),
  };
}
