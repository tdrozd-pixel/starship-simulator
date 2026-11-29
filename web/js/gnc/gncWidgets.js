// GNC-only widgets, registered with the console kit's widget library (console/widgets.js). DOM-bound.
// Importing this module registers them. ctx adds to the kit's: map (createMapView), timeline
// (createModeTimeline), apids ([[apid, name]...]) and rates ({apid: packets per second}).
import { registerWidget, h, textCell, panel } from '../console/widgets.js';
import { drawTimeline } from '../console/timeline.js';
import { APID, NUM_ENGINES, NUM_POWER_ENGINES, POWER_ENGINE_LABELS, RAD2DEG } from './gncPackets.js';
import { fmtSigned, modeName, MODE_COLORS } from './gncModel.js';
import { drawGimbalBox } from './gimbalView.js';
import { drawAttitude } from './attitudeView.js';
import { drawCorridor, TRAIL_SECONDS } from './corridorView.js';

export function drawModeTimeline(canvas, segs, met) { drawTimeline(canvas, segs, met, MODE_COLORS, modeName); }

function gimbalText(cmd, meas) {
  const f = (r) => fmtSigned(r * RAD2DEG, 2);
  const c = cmd ? 'CMD  P ' + f(cmd.pitch) + ' Y ' + f(cmd.yaw) : 'CMD  --';
  const m = meas ? 'MEAS P ' + f(meas.pitch) + ' Y ' + f(meas.yaw) : 'MEAS --';
  const t = cmd ? 'THR  ' + (cmd.on ? (cmd.throttle * 100).toFixed(0) + ' %' : 'OFF') : 'THR  --';
  return c + '<br>' + (meas && !meas.valid ? '<span class="bad">' + m + ' INVALID</span>' : m) + '<br>' + t;
}

registerWidget('map', (spec, ctx) => {
  const canvas = h('canvas');
  canvas.className = 'map';
  const slot = h('div', 'map-slot');
  slot.append(canvas);
  const kids = [slot];
  if (spec.note) kids.push(h('div', 'note', spec.note));
  let n = 1;
  return {
    el: panel(spec.title, ...kids),
    update(model, canvases) {
      if (!canvases || (++n & 1)) return; // the map redraws at half the canvas rate (2.5 Hz): its trail only grows slowly
      const gnc = ctx.store.latest[APID.GNC], nav = ctx.store.latest[APID.NAV];
      ctx.map.draw(canvas, model.frame, ctx.store.latest[APID.CONFIG] || null,
        gnc ? { east: gnc.eastSetpoint, north: gnc.northSetpoint } : null, nav ? { east: nav.east, north: nav.north } : null, ctx.store.latest[APID.CATCH_CONFIG] || null);
    },
  };
});

// Catch approach corridor (canvas). Redraws at 5 Hz from the stored catch_status history.
registerWidget('corridor', (spec, ctx) => {
  const canvas = h('canvas');
  canvas.className = 'corridor';
  const trail = { n: 0, along: null, lateral: null, height: null, limit: null };
  const names = ['catch_status.alongRemaining', 'catch_status.lateralError', 'catch_status.pinHeightAboveSeat', 'catch_status.lateralLimit'];
  let n = 1;
  return {
    el: panel(spec.title, canvas, h('div', 'note', 'The Ship descends from left to right. Amber: funnel (flight software gate). Green dashed: catch window.')),
    update(model, canvases) {
      if (!canvases || (++n & 1)) return;
      const st = ctx.store.latest[APID.CATCH_STATUS] || null;
      if (st) {
        const w = ctx.store.series(names, ctx.store.latestTime[APID.CATCH_STATUS] - TRAIL_SECONDS);
        trail.n = w[0].length; trail.along = w[1]; trail.lateral = w[2]; trail.height = w[3]; trail.limit = w[4];
      }
      drawCorridor(canvas, st, ctx.store.latest[APID.CATCH_CONFIG] || null, st ? trail : null);
    },
  };
});

registerWidget('gimbals', (spec, ctx) => {
  const grid = h('div', 'gimbals');
  const boxes = [];
  for (let i = 0; i < NUM_ENGINES; i++) {
    const box = h('div', 'gbox');
    const canvas = h('canvas');
    const val = h('div', 'gval');
    box.append(h('div', 'gname', 'ENGINE ' + (i + 1)), canvas, val);
    grid.append(box);
    boxes.push({ canvas, val, last: '' });
  }
  const legend = h('div', 'note');
  legend.innerHTML = '<span class="key dot"></span> measured <span class="key ring"></span> commanded <span class="amber-t">amber: feedback invalid</span>';
  return {
    el: panel(spec.title, grid, legend),
    update(model, canvases) {
      const gnc = ctx.store.latest[APID.GNC], fb = ctx.store.latest[APID.FEEDBACK];
      for (let i = 0; i < NUM_ENGINES; i++) {
        const cmd = gnc ? gnc.engines[i] : null, meas = fb ? fb.engines[i] : null, b = boxes[i];
        if (canvases) drawGimbalBox(b.canvas, cmd, meas);
        const html = gimbalText(cmd, meas);
        if (b.last !== html) { b.val.innerHTML = html; b.last = html; }
      }
    },
  };
});

// Power settings of all six engines from engine_status (model.engines): state lamp, commanded
// power, actual throttle and sensor validity. RVac columns read OFF throughout the hop.
registerWidget('powerTable', (spec) => {
  const t = h('table', 'kv');
  const head = h('tr');
  head.append(h('th'), ...POWER_ENGINE_LABELS.map((x) => h('th', '', x)));
  t.append(head);
  const defs = [['STATE', 'state'], ['COMMAND [%]', 'command'], ['THROTTLE ACTUAL [%]', 'throttle'], ['SENSOR', 'valid']];
  const rows = defs.map(([label, key]) => {
    const tr = h('tr');
    tr.append(h('td', '', label));
    const cells = [];
    for (let i = 0; i < NUM_POWER_ENGINES; i++) {
      const lamp = key === 'state' || key === 'valid' ? h('span', 'lamp', '--') : null;
      const td = h('td', '', lamp ? '' : '--');
      if (lamp) td.append(lamp);
      cells.push({ td, lamp, set: textCell(lamp || td), lastCls: '' });
      tr.append(td);
    }
    t.append(tr);
    return { key, cells };
  });
  const note = h('div', 'note', 'SL1 to SL3 sea-level (gimbaled), RV1 to RV3 Raptor Vacuum (fixed). RVacs are not used in the hop, so they stay OFF.');
  return {
    el: panel(spec.title, t, note),
    update(model) {
      for (const r of rows) {
        for (let i = 0; i < NUM_POWER_ENGINES; i++) {
          const e = model.engines[i], c = r.cells[i];
          c.set(e[r.key]);
          if (c.lamp) {
            const cls = r.key === 'state' ? (e.tone === 'off' ? '' : ' on ' + e.tone) : (e.invalid ? ' on red' : e.valid === '--' ? '' : ' on');
            if (cls !== c.lastCls) { c.lamp.className = 'lamp' + cls; c.lastCls = cls; }
          }
        }
      }
    },
  };
});

registerWidget('attitude', (spec) => {
  const canvas = h('canvas');
  canvas.className = 'attitude';
  return { el: panel(spec.title, canvas), update(model, canvases) { if (canvases) drawAttitude(canvas, model.att); } };
});

registerWidget('timeline', (spec, ctx) => {
  const box = h('div', 'tl');
  const canvas = h('canvas');
  box.append(canvas);
  let lastSegs = -1;
  return {
    el: panel(spec.title, box),
    update(model, canvases) {
      if (canvases || ctx.timeline.segs.length !== lastSegs) { lastSegs = ctx.timeline.segs.length; drawModeTimeline(canvas, ctx.timeline.segs, ctx.store.met); }
    },
  };
});

// Per-packet table. RECEIVED, LOST, LOSS % and STATE are the ground service's (model.linkView), which
// counts at the downlink output; CONSOLE GAPS are sequence gaps seen by this browser, which also
// include frames its own socket queue dropped. Without a ground service both come from this browser.
registerWidget('diagnostics', (spec, ctx) => {
  const t = h('table', 'kv diag');
  const head = h('tr');
  head.append(...['PACKET', 'APID', 'RATE /s', 'RECEIVED', 'LOST', 'LOSS %', 'CONSOLE GAPS', 'STATE'].map((x) => h('th', '', x)));
  t.append(head);
  const rows = ctx.apids.map(([apid, name]) => {
    const tr = h('tr');
    const cells = [name, '0x' + Number(apid).toString(16).toUpperCase(), '--', '--', '--', '--', '--', '--'].map((x) => h('td', '', x));
    tr.append(...cells);
    t.append(tr);
    return { apid, name, sets: cells.slice(2).map(textCell) };
  });
  const source = h('div', 'note');
  const setSource = textCell(source);
  return {
    el: panel(spec.title, t, source),
    update(model) {
      const view = model.linkView;
      for (const r of rows) {
        const g = view.apids[r.apid];
        const local = ctx.store.counts[r.apid];
        const rate = ctx.rates[r.apid];
        const seen = g && (g.received || g.lost);
        r.sets[0](Number.isFinite(rate) ? rate.toFixed(1) : '--');
        r.sets[1](seen ? String(g.received) : '--');
        r.sets[2](seen ? String(g.lost) : '--');
        r.sets[3](seen ? (100 * g.lost / (g.received + g.lost)).toFixed(1) : '--');
        r.sets[4](local ? String(local.lost) : '--');
        const st = model.stale[r.name];
        r.sets[5](st === 'ok' ? 'OK' : st === 'stale' ? 'STALE' : 'NO DATA');
      }
      setSource(view.source === 'server' ? 'Counts and states: ground service.' : 'Counts and states: this browser only (no ground service data).');
    },
  };
});
