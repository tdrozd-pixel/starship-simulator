// Common console header (DOM): position name, MET, link badge with loss and latency, staleness chip
// with popover, alarm banner with ACK buttons and a notice slot. DOM-bound; all text comes from the
// pure headerModel.js and alarmModel.js. Console-specific items go into the returned slots.
//
// createHeader(container, {position, apids: [[apid, name]...], send: (jsonText) => void})
//   -> {el, slots: {start, center, end}, update({view, connState}), setNotice(text, ms), closePopovers(), destroy()}
// view is groundModel.view(...): {alarms, link, met}. send is called with the ack messages built by
// alarmModel (typically ws client send).
import { h, textCell } from './widgets.js';
import { headerModel } from './headerModel.js';
import { orderAlarms, bannerModel, buildAckMessage, buildAckAllMessage } from './alarmModel.js';

export function createHeader(container, opts) {
  const apids = opts.apids;
  const el = h('header', 'console-header');
  el.id = 'bar';
  const slots = { start: h('div', 'hdr-slot hdr-start'), center: h('div', 'hdr-slot hdr-center'), end: h('div', 'hdr-slot hdr-end') };

  const pos = h('div', 'pos', opts.position || '');
  const met = h('div', 'met', 'T+--:--.-');
  const notice = h('span', 'notice');
  notice.setAttribute('role', 'status');

  const banner = h('div', 'alarm-slot');
  banner.setAttribute('aria-live', 'polite');
  const bannerText = h('span', 'alarm-text');
  const ackBtn = h('button', 'ack-btn', 'ACK');
  const ackAllBtn = h('button', 'ack-btn', 'ACK ALL');
  banner.append(bannerText, ackBtn, ackAllBtn);
  let ackId = null;
  ackBtn.addEventListener('click', () => { if (ackId !== null && opts.send) opts.send(buildAckMessage(ackId)); });
  ackAllBtn.addEventListener('click', () => { if (opts.send) opts.send(buildAckAllMessage()); });

  const link = h('div', 'link');
  const badge = h('span', 'badge amber', 'CONNECTING');
  const lossB = h('b', '', '--'), latB = h('b', '', '--');
  const loss = h('span'), lat = h('span');
  loss.append('LOSS ', lossB, '%');
  lat.append('LAT ', latB, ' ms');
  link.append(badge, loss, lat);

  const anchor = h('div', 'pop-anchor');
  const staleBtn = h('button', 'chip', 'TLM --');
  staleBtn.setAttribute('aria-haspopup', 'true');
  staleBtn.setAttribute('aria-expanded', 'false');
  staleBtn.title = 'Packet staleness';
  const stalePop = h('div', 'pop');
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
  function closePopovers() { stalePop.hidden = true; staleBtn.setAttribute('aria-expanded', 'false'); }
  function paintRows() {
    lastRows.forEach((r, i) => {
      const e = staleRowEls[i];
      e.set(r.text + (r.state === 'ok' ? '' : r.ageText === '--' ? '' : ' ' + r.ageText));
      e.state.className = r.state;
    });
  }
  staleBtn.addEventListener('click', () => {
    const open = stalePop.hidden;
    stalePop.hidden = !open;
    staleBtn.setAttribute('aria-expanded', String(open));
    if (open) paintRows();
  });
  const onPointer = (e) => { if (!e.target.closest || !e.target.closest('.pop-anchor')) closePopovers(); };
  const onKey = (e) => { if (e.key === 'Escape') closePopovers(); };
  document.addEventListener('pointerdown', onPointer);
  document.addEventListener('keydown', onKey);

  el.append(pos, met, slots.start, slots.center, notice, banner, link, slots.end, anchor);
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

    const b = bannerModel(orderAlarms(view.alarms || []));
    ackId = b.ackId;
    setBanner(b.text);
    if (b.level !== lastLevel || b.flashing !== lastFlash) {
      banner.className = 'alarm-slot ' + b.level + (b.flashing ? ' flashing' : '');
      lastLevel = b.level; lastFlash = b.flashing;
    }
    ackBtn.hidden = b.ackId === null;
    ackAllBtn.hidden = b.counts.unacked < 2;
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

  return { el, slots, update, setNotice, closePopovers, destroy };
}
