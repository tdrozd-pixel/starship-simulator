// Widget library of the console kit: renders declarative screen specs. DOM-bound.
// buildScreen creates the DOM of one screen; update() refreshes its text (and, when asked, canvases)
// only, so a screen that is not shown costs nothing. Console-specific widgets (maps, gimbals...) are
// added with registerWidget(type, builder).
//
// ctx given to builders: {store, charts, params, dictionary}
//   params: createParamFormatter(...) result ({formatParam, paramUnit, lampOn})
//   dictionary: createDictionary(...) result (parseParam for lamps)
//   charts: createChartSet(...) result (chart widget only)
//   plus anything the console puts there for its own widgets.
// A builder is (spec, ctx) => {el, update?(model, canvases), mount?(), destroy?()}.
import { measure } from './canvasUtil.js';

export function h(tag, cls, text) {
  const el = document.createElement(tag);
  if (cls) el.className = cls;
  if (text !== undefined) el.textContent = text;
  return el;
}

// Text node holder that writes only when the string changes.
export function textCell(el) {
  let last = null;
  return (s) => { if (s !== last) { el.textContent = s; last = s; } };
}

export function panel(title, ...children) {
  const el = h('section', 'panel');
  if (title) el.append(h('h2', '', title.toUpperCase()));
  el.append(...children);
  return el;
}

const BUILDERS = {
  readouts(spec, ctx) {
    const el = h('div', 'big-row' + (spec.small ? ' small' : ''));
    const cells = spec.items.map((it) => {
      const box = h('div', 'big');
      const val = h('span', 'val', '--');
      box.append(h('span', 'lbl', it.label), val, h('span', 'unit', ctx.params.paramUnit(it)));
      el.append(box);
      return { it, set: textCell(val) };
    });
    return { el, update(model) { for (const c of cells) c.set(ctx.params.formatParam(c.it, ctx.store, model)); } };
  },

  lamps(spec, ctx) {
    const box = h('div', 'lamps');
    const lamps = spec.items.map((it) => {
      const e = h('span', 'lamp' + (it.tone ? ' ' + it.tone : ''), it.label);
      box.append(e);
      return { e, p: ctx.dictionary.parseParam(it.param) };
    });
    return {
      el: spec.title ? panel(spec.title, box) : box,
      update(model) { for (const l of lamps) l.e.classList.toggle('on', ctx.params.lampOn(l.p, ctx.store, model)); },
    };
  },

  table(spec, ctx) {
    const t = h('table', 'kv');
    if (spec.head) {
      const tr = h('tr');
      tr.append(h('th'), ...spec.head.map((x) => h('th', '', x)));
      t.append(tr);
    }
    const rows = spec.rows.map((r) => {
      const tr = h('tr');
      tr.append(h('td', '', r.label));
      const cells = spec.head ? r.cells.map(() => h('td', '', '--')) : [h('td', '', '--')];
      tr.append(...cells);
      for (let i = r.cells.length; spec.head && i < spec.head.length; i++) tr.append(h('td', '', '--')); // short rows: blank cells
      t.append(tr);
      const unit = r.unit !== undefined ? r.unit : (spec.head ? '' : ctx.params.paramUnit(r.cells[0]));
      return { r, unit, sets: cells.map(textCell) };
    });
    return {
      el: spec.title ? panel(spec.title, t) : t,
      update(model) {
        for (const row of rows) {
          const vals = row.r.cells.map((c) => ctx.params.formatParam(c, ctx.store, model));
          if (spec.head) row.sets.forEach((set, i) => set(vals[i]));
          else row.sets[0](vals.join(row.r.sep || '') + (row.unit ? ' ' + row.unit : ''));
        }
      },
    };
  },

  note(spec) { return { el: h('div', 'note', spec.text) }; },

  chart(spec, ctx) {
    const cell = h('div', 'chart-cell');
    return { el: cell, mount() { ctx.charts.add(cell, spec); } };
  },

  stack(spec, ctx) {
    const el = h('div', 'stack');
    const kids = spec.children.map((c) => build(c, ctx));
    for (const k of kids) el.append(k.el);
    return compose(el, kids);
  },

  // Collapsible detail, closed by default; its contents are updated only while open.
  details(spec, ctx) {
    const el = h('details', 'more');
    el.append(h('summary', '', spec.title));
    const kids = spec.children.map((c) => build(c, ctx));
    for (const k of kids) el.append(k.el);
    const inner = compose(el, kids);
    let lastModel = null;
    el.addEventListener('toggle', () => { if (el.open && lastModel) inner.update(lastModel, true); });
    return { ...inner, update(model, canvases) { lastModel = model; if (el.open) inner.update(model, canvases); } };
  },
};

// Add (or replace) a widget type.
export function registerWidget(type, builder) { BUILDERS[type] = builder; }
export function widgetTypes() { return Object.keys(BUILDERS); }

export function build(spec, ctx) {
  const b = BUILDERS[spec.type];
  if (!b) throw new Error('unknown widget type: ' + spec.type);
  return b(spec, ctx);
}

// Combine child widgets: update, mount and destroy are forwarded to every child.
export function compose(el, kids) {
  return {
    el,
    update(model, canvases) { for (const k of kids) if (k.update) k.update(model, canvases); },
    mount() { for (const k of kids) if (k.mount) k.mount(); },
    destroy() { for (const k of kids) if (k.destroy) k.destroy(); },
  };
}

// Build the DOM of a screen ({id, rows: [[widgetSpec...]...]}) into parent and return
// {update(model, canvases), destroy()}. Charts are created after insertion so they see their final width.
export function buildScreen(screen, ctx, parent) {
  const root = h('div', 'screen');
  root.dataset.screen = screen.id;
  const all = [];
  for (const rowSpec of screen.rows) {
    const rowEl = h('div', 'row');
    rowEl.style.gridTemplateColumns = rowSpec.map((w) => 'minmax(0,' + (w.w || 1) + 'fr)').join(' ');
    for (const w of rowSpec) { const k = build(w, ctx); rowEl.append(k.el); all.push(k); }
    root.append(rowEl);
  }
  parent.append(root);
  for (const c of root.querySelectorAll('canvas')) measure(c); // one layout read per build
  for (const k of all) if (k.mount) k.mount();
  const runtime = compose(root, all);
  return {
    update: runtime.update,
    destroy() { runtime.destroy(); if (ctx.charts) ctx.charts.destroy(); root.remove(); },
  };
}
