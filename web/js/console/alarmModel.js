// Alarm presentation logic: ordering, banner text, counts and acknowledge messages. Pure module.
// Alarm objects are the wire form of docs/protocol/ground_service.md:
//   {id, key, title, severity: 'caution'|'warning', state: 'active_unack'|'active_ack'|'rtn_unack'|'normal',
//    value, unit, limit, raisedAt, ackedAt, rtnAt, apid}
export const SEVERITY_RANK = { warning: 2, caution: 1 };
export const SEVERITY_LABEL = { warning: 'WARNING', caution: 'CAUTION' };

export const isUnacked = (a) => a.state === 'active_unack' || a.state === 'rtn_unack';
// Shown alarms: everything not back to Normal.
export const isShown = (a) => a.state !== 'normal';

// The "every APID is stale" alarm: nothing on the console is current while it is active.
export const LINK_ALL_KEY = 'link.all';
const silentRank = (a) => (a.key === LINK_ALL_KEY && a.state === 'active_unack' ? 1 : 0);

// Ordered copy of the shown alarms: an unacknowledged active link.all first (it invalidates everything
// else shown), then unacknowledged first, then severity (warning before caution),
// then age (raisedAt, oldest first: the longest outstanding), then id for a stable order.
export function orderAlarms(alarms) {
  const out = alarms.filter(isShown);
  out.sort((a, b) => {
    const la = silentRank(a), lb = silentRank(b);
    if (la !== lb) return lb - la;
    const ua = isUnacked(a) ? 1 : 0, ub = isUnacked(b) ? 1 : 0;
    if (ua !== ub) return ub - ua;
    const sa = SEVERITY_RANK[a.severity] || 0, sb = SEVERITY_RANK[b.severity] || 0;
    if (sa !== sb) return sb - sa;
    const ta = Number.isFinite(a.raisedAt) ? a.raisedAt : Infinity, tb = Number.isFinite(b.raisedAt) ? b.raisedAt : Infinity;
    if (ta !== tb) return ta - tb;
    return a.id < b.id ? -1 : a.id > b.id ? 1 : 0;
  });
  return out;
}

// Counts of the shown alarms.
export function alarmCounts(alarms) {
  const c = { total: 0, unacked: 0, warning: 0, caution: 0, warningUnacked: 0, cautionUnacked: 0, returnedUnacked: 0 };
  for (const a of alarms) {
    if (!isShown(a)) continue;
    const un = isUnacked(a);
    c.total++;
    if (un) c.unacked++;
    if (a.state === 'rtn_unack') c.returnedUnacked++;
    if (a.severity === 'warning') { c.warning++; if (un) c.warningUnacked++; }
    else { c.caution++; if (un) c.cautionUnacked++; }
  }
  return c;
}

// Alarm value as text. value may be null (link alarms) or a boolean.
export function alarmValueText(a) {
  if (typeof a.value === 'boolean') return String(a.value);
  if (!Number.isFinite(a.value)) return '';
  const v = Math.abs(a.value) >= 1000 ? a.value.toFixed(0) : Math.abs(a.value) >= 10 ? a.value.toFixed(1) : a.value.toFixed(2);
  return v + (a.unit ? ' ' + a.unit : '');
}

// Display text of an alarm as {title, value, limit}. A console may pass its own function (keyed on
// alarm.key, units converted); this one shows the server's text.
export function describeDefault(a) { return { title: a.title, value: alarmValueText(a), limit: a.limit || '' }; }

// Banner for the most urgent alarm of an ordered list (orderAlarms). Returns
//   {level: 'none'|'caution'|'warning', flashing, text, ackId, counts}
// text: "WARNING Gimbal limit 14.9 deg [limit > 13.5 deg]", " (RTN)" for returned-unacked, " +N more"
// when others exist. level is the worst severity of all shown alarms.
// flashing is true while any shown alarm is unacknowledged. ackId is the alarm an ACK button would
// acknowledge (the top unacknowledged one, null when none).
export function bannerModel(ordered, describe = describeDefault) {
  const counts = alarmCounts(ordered);
  if (!ordered.length) return { level: 'none', flashing: false, text: '', ackId: null, counts };
  const top = ordered[0];
  const worst = counts.warning ? 'warning' : 'caution';
  const d = describe(top);
  let text = (SEVERITY_LABEL[top.severity] || 'ALARM') + ' ' + d.title + (d.value ? ' ' + d.value : '') + (d.limit ? ' [limit ' + d.limit + ']' : '');
  if (top.state === 'rtn_unack') text += ' (RTN)';
  if (ordered.length > 1) text += ' +' + (ordered.length - 1) + ' more';
  const firstUn = ordered.find(isUnacked);
  return { level: worst, flashing: counts.unacked > 0, text, ackId: firstUn ? firstUn.id : null, counts };
}

// Messages for the telemetry socket (client to server JSON text).
export function buildAckMessage(alarmId) { return JSON.stringify({ type: 'ack', alarmId }); }
export function buildAckAllMessage() { return JSON.stringify({ type: 'ack_all' }); }
