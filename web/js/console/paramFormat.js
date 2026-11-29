// Number and parameter formatting for console widgets. Pure module (no DOM).
// Binds widget specs ({param, dp?, signed?, fmt?, bool?}) to display text through a dictionary
// (dictionary.js) and console hooks for derived values and special formats.
export const DASH = '--';
export function fmt(v, dp) { return Number.isFinite(v) ? v.toFixed(dp) : DASH; }
export function signed(v, dp) { const s = v.toFixed(dp); return v >= 0 ? '+' + s : s; }
export function fmtSigned(v, dp) { return Number.isFinite(v) ? signed(v, dp) : DASH; }
export const RAD2DEG = 180 / Math.PI;

// Display unit mapping: the dictionary unit with rad and rad/s shown in degrees and fractions in percent.
const UNIT_MAP = { rad: 'deg', 'rad/s': 'deg/s', fraction: '%', 'm/s^2': 'm/s2' };

// hooks (all optional):
//   derivedText(model, p) -> string|undefined   text of a derived parameter descriptor
//   derivedLamp(model, p) -> boolean            state of a derived lamp
//   formats: { name: (rawValue) => string }     special formats selected by spec.fmt (e.g. lat, lon)
export function createParamFormatter(dict, hooks = {}) {
  const formats = hooks.formats || {};

  function paramUnit(spec) {
    if (spec.unit !== undefined) return spec.unit;
    if (spec.fmt) return ''; // formatted text carries its own suffix
    const p = dict.parseParam(spec.param);
    if (!p) return '';
    if (p.derived) return p.unit;
    const u = p.def.unit || '';
    return UNIT_MAP[u] || u;
  }

  function formatParam(spec, store, model) {
    const p = dict.parseParam(spec.param);
    if (!p) return DASH;
    if (p.derived) {
      const t = hooks.derivedText ? hooks.derivedText(model, p) : undefined;
      return t === undefined ? DASH : t;
    }
    const v = dict.resolveParam(store, p);
    if (v === undefined) return DASH;
    if (p.bit || typeof v === 'boolean') {
      const b = spec.bool || ['YES', 'NO'];
      return v ? b[0] : b[1];
    }
    if (p.def.enum) return dict.enumLabel(p.def.enum, v);
    if (spec.fmt && formats[spec.fmt]) return formats[spec.fmt](v);
    let x = v;
    const u = p.def.unit;
    if (u === 'rad' || u === 'rad/s') x = v * RAD2DEG;
    else if (u === 'fraction') x = v * 100;
    const integer = /^[iu](8|16|32)$/.test(p.def.type);
    const dp = spec.dp !== undefined ? spec.dp : integer ? 0 : 2;
    return spec.signed ? fmtSigned(x, dp) : fmt(x, dp);
  }

  // Lamp state of a parameter descriptor: derived through the hook, otherwise truthiness of the stored value.
  function lampOn(p, store, model) {
    if (p.derived) return !!(hooks.derivedLamp && hooks.derivedLamp(model, p));
    return !!dict.resolveParam(store, p);
  }

  return { paramUnit, formatParam, lampOn };
}
