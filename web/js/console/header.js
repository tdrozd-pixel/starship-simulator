// Common console header (DOM): position name, MET, link badge with loss and latency, staleness chip
// with popover, alarm banner with ACK buttons and a notice slot. DOM-bound; all text comes from the
// pure headerModel.js and alarmModel.js. Console-specific items go into the returned slots.
//
// createHeader(container, {position, apids: [[apid, name]...], send: (jsonText) => void,
//                          describe?: (alarm) => {title, value, limit}, onPopoverOpen?: () => void})
//   -> {el, slots: {start, center, end}, update({view, connState}), setNotice(text, ms), closePopovers(),
//       resetAlarms(), destroy()}
// view is groundModel.view(...): {alarms, alarmsKnown, link, met}. send is called with the ack messages
// built by alarmModel (typically ws client send). Clicking the banner text lists every alarm, each with
// its own ACK. Call resetAlarms() on a run change: alarm ids restart, so a button must not keep an id
// of the previous run. One header per page (it uses fixed element ids). The page styles the classes.
import { h, textCell } from './widgets.js';
import { headerModel, formatMet } from './headerModel.js';
import { orderAlarms, bannerModel, buildAckMessage, buildAckAllMessage, describeDefault, isUnacked, SEVERITY_LABEL } from './alarmModel.js';

const STATE_LABEL = { active_unack: 'ACTIVE, UNACK', active_ack: 'ACTIVE, ACKED', rtn_unack: 'RETURNED, UNACK' };

export function createHeader(container, opts) {
  const apids = opts.apids;
  const el = h('header', 'console-header');
  el.id = 'bar';
  const slots = { start: h('div', 'hdr-slot hdr-start'), center: h('div', 'hdr-slot hdr-center'), end: h('div', 'hdr-slot hdr-end') };

  const pos = h('div', 'pos', opts.position || '');
  const met = h('div', 'met', 'T+--:--.-');
  const notice = h('span', 'notice');
  notice.id = 'notice';
  notice.setAttribute('role', 'status');

  const describe = opts.describe || describeDefault;
  const banner = h('div', 'alarm-slot none');
  banner.id = 'alarm-slot';
  const listAnchor = h('div', 'pop-anchor alarm-anchor');
  const bannerText = h('button', 'alarm-text', 'ALARM STATE UNKNOWN');
  bannerText.setAttribute('aria-live', 'polite');
  bannerText.setAttribute('aria-haspopup', 'true');
  bannerText.setAttribute('aria-expanded', 'false');
  bannerText.title = 'List all alarms';
  const listPop = h('div', 'pop alarm-list');
  listPop.id = 'alarm-list';
  listPop.hidden = true;
  listAnchor.append(bannerText, listPop);
  const ackBtn = h('button', 'ack-btn', 'ACK');
  ackBtn.id = 'ack-btn';
  const ackAllBtn = h('button', 'ack-btn', 'ACK ALL');
  ackAllBtn.id = 'ack-all-btn';
  ackBtn.hidden = true;
  ackAllBtn.hidden = true;
  banner.append(listAnchor, ackBtn, ackAllBtn);
  let ackId = null;
  const sendAck = (id) => { if (id !== null && opts.send) opts.send(buildAckMessage(id)); };
  ackBtn.addEventListener('click', () => sendAck(ackId));
  ackAllBtn.addEventListener('click', () => { if (opts.send) opts.send(buildAckAllMessage()); });

  // The alarm list is rebuilt only when its content changes, so its buttons stay clickable.
  let ordered = [], listKey = null;
  function paintList() {
    const items = ordered.map((a) => ({ a, d: describe(a) }));
    const key = JSON.stringify(items.map(({ a, d }) => [a.id, a.severity, a.state, d.title, d.value, d.limit]));
    if (key === listKey) return;
    listKey = key;
    listPop.replaceChildren();
    if (!items.length) { listPop.append(h('div', 'alarm-empty', 'No alarms in the list.')); return; }
    for (const { a, d } of items) {
      const row = h('div', 'alarm-row ' + a.severity + (isUnacked(a) ? ' unacked' : ''));
      row.dataset.alarm = a.key;
      row.append(h('b', 'sev', SEVERITY_LABEL[a.severity] || 'ALARM'), h('span', 'what', d.title), h('span', '', d.value),
        h('span', 'lim', d.limit ? 'limit ' + d.limit : ''), h('span', 'lim', formatMet(a.raisedAt)), h('span', 'st', STATE_LABEL[a.state] || a.state));
      const b = h('button', 'ack-btn', 'ACK');
      b.disabled = !isUnacked(a);
      b.addEventListener('click', () => sendAck(a.id));
      row.append(b);
      listPop.append(row);
    }
  }

  const link = h('div', 'link');
  const badge = h('span', 'badge amber', 'CONNECTING');
  badge.id = 'conn';
  const lossB = h('b', '', '--'), latB = h('b', '', '--');
  const loss = h('span'), lat = h('span');
  loss.append('LOSS ', lossB, '%');
  lat.append('LAT ', latB, ' ms');
  link.append(badge, loss, lat);

  const anchor = h('div', 'pop-anchor');
  const staleBtn = h('button', 'chip', 'TLM --');
  staleBtn.id = 'stale-btn';
  staleBtn.setAttribute('aria-haspopup', 'true');
  staleBtn.setAttribute('aria-expanded', 'false');
  staleBtn.title = 'Packet staleness';
  const stalePop = h('div', 'pop');
  stalePop.id = 'stale-pop';
  stalePop.hidden = true;
  const staleRowEls = apids.map(([, name]) => {
    const row = h('div', 'stale-row');
    const state = h('b', '', '--');
    row.append(h('span', '', name), state);
    stalePop.append(row);
    return { state, set: textCell(state) };
  });
  anchor.append(staleBtn, stalePop);

  let lastRows = [];
  function closePopovers() {
    for (const [btn, pop] of [[staleBtn, stalePop], [bannerText, listPop]]) { pop.hidden = true; btn.setAttribute('aria-expanded', 'false'); }
  }
  function togglePopover(btn, pop, paint) {
    const open = pop.hidden;
    closePopovers();
    if (!open) return;
    if (opts.onPopoverOpen) opts.onPopoverOpen();
    pop.hidden = false;
    btn.setAttribute('aria-expanded', 'true');
    paint();
  }
  function paintRows() {
    lastRows.forEach((r, i) => {
      const e = staleRowEls[i];
      e.set(r.text + (r.state === 'ok' ? '' : r.ageText === '--' ? '' : ' ' + r.ageText));
      e.state.className = r.state;
    });
  }
  staleBtn.addEventListener('click', () => togglePopover(staleBtn, stalePop, paintRows));
  bannerText.addEventListener('click', () => togglePopover(bannerText, listPop, () => { listKey = null; paintList(); }));
  const onPointer = (e) => {
    const t = e.target;
    if (!anchor.contains(t) && !listAnchor.contains(t)) closePopovers();
  };
  const onKey = (e) => { if (e.key === 'Escape') closePopovers(); };
  document.addEventListener('pointerdown', onPointer);
  document.addEventListener('keydown', onKey);

  el.append(pos, met, slots.start, slots.center, link, slots.end, anchor, notice, banner);
  container.append(el);

  const setMet = textCell(met), setBadge = textCell(badge), setLoss = textCell(lossB), setLat = textCell(latB), setChip = textCell(staleBtn);
  const setBanner = textCell(bannerText);
  let lastBadgeCls = '', lastChipCls = '', lastLevel = '', lastFlash = null;
  let noticeTimer = 0;

  function update({ view, connState }) {
    const m = headerModel(view, connState, apids);
    setMet(m.met);
    setBadge(m.badge.text);
    if (m.badge.cls !== lastBadgeCls) { badge.className = 'badge ' + m.badge.cls; lastBadgeCls = m.badge.cls; }
    setLoss(m.loss); setLat(m.latency);
    setChip(m.chip.text);
    if (m.chip.cls !== lastChipCls) { staleBtn.className = 'chip ' + m.chip.cls; lastChipCls = m.chip.cls; }
    lastRows = m.rows;
    if (!stalePop.hidden) paintRows();

    ordered = orderAlarms(view.alarms || []);
    const b = bannerModel(ordered, describe);
    const up = connState === 'open';
    // An empty banner says "no alarms" only when the ground service has actually said so.
    let text = b.text;
    if (!text) text = up && view.alarmsKnown ? 'NO ACTIVE ALARMS' : 'ALARM STATE UNKNOWN';
    else if (!up) text = 'LINK TO SERVER DOWN, LAST KNOWN: ' + text;
    ackId = b.ackId;
    setBanner(text);
    if (b.level !== lastLevel || b.flashing !== lastFlash) {
      banner.className = 'alarm-slot ' + b.level + (b.flashing ? ' flashing' : '');
      lastLevel = b.level; lastFlash = b.flashing;
    }
    ackBtn.hidden = b.ackId === null;
    ackAllBtn.hidden = b.counts.unacked < 2;
    ackBtn.disabled = ackAllBtn.disabled = !up;
    if (!listPop.hidden) paintList();
  }

  // Forget everything tied to alarm ids (run change, reconnect).
  function resetAlarms() {
    ackId = null; ordered = []; listKey = null;
    ackBtn.hidden = true; ackAllBtn.hidden = true;
    listPop.replaceChildren();
    listPop.hidden = true;
    bannerText.setAttribute('aria-expanded', 'false');
    banner.className = 'alarm-slot none';
    lastLevel = 'none'; lastFlash = false;
    setBanner('ALARM STATE UNKNOWN');
  }

  function setNotice(text, ms = 6000) {
    notice.textContent = text;
    clearTimeout(noticeTimer);
    if (text && ms > 0) noticeTimer = setTimeout(() => { notice.textContent = ''; }, ms);
  }

  function destroy() {
    clearTimeout(noticeTimer);
    document.removeEventListener('pointerdown', onPointer);
    document.removeEventListener('keydown', onKey);
    el.remove();
  }

  return { el, slots, update, setNotice, closePopovers, resetAlarms, destroy };
}
