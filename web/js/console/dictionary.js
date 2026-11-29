// Dictionary access for a console: APID names, enum labels and parameter paths. Pure module (no DOM).
//
// The generated tables (telemetry.generated.js, from telemetry/dictionary.json) and the console's
// derived-quantity registry are INJECTED, so this module imports nothing and runs under node.
//
// Injected `tables` (the exports of telemetry.generated.js):
//   PACKETS:  { [packetName]: { name, apid, fields: [Field] } }
//   ENUMS:    { [enumName]: [{ value, name, label }] }
//   RECORDS:  { [recordName]: { fields: [Field] } }
//   DECODERS: { [apid]: (DataView) => object }      USER_LENGTH: { [apid]: bytes }
//   Field = { name, type ('u8'..'f64' | 'pad' | 'record:<name>'), unit?, count?, enum?, bits?: [{name}] }
// Optional options:
//   apidNames: { [apid]: shortName }   console names for the APID list (default: upper-case packet name)
//   derived:   { units: { [name]: unit }, indexed: { [name]: count } }
//     the console's computed quantities ("derived.tilt"); `indexed` names carry one value per index
//     ("derived.thrCmd[1]", valid for index < count).
//
// Parameter paths:
//   "navigation.altitude"                      scalar field of a packet
//   "navigation.angularRate[0]"                array element
//   "guidance_control.engines[1].pitch"        record field of an array element
//   "fsw_status.flags.enginesOn"               flag bit
//   "derived.tilt"                             console computed (not a dictionary field)

const PATH_RE = /^([a-z_]+)\.([A-Za-z]+)(?:\[(\d+)\])?(?:\.([A-Za-z]+))?$/;

// Array indexed by enum value (values may have gaps, e.g. a retired mode) of the enum labels.
export function labelsByValue(list) {
  const a = [];
  for (const e of list) a[e.value] = e.label;
  return a;
}

// Alarm limit of a flat parameter path ("navigation.gnssUpdateAge",
// "actuator_feedback.engines[1].pitch"), or null when the path has none. tables: PARAMS and LIMITS.
export function limitFor(tables, path) {
  const p = (tables.PARAMS || []).find((x) => x.path === path);
  return p && p.limitIndex >= 0 ? tables.LIMITS[p.limitIndex] : null;
}

// Level of one value against a limit: 0 nominal, 1 caution (outside yellow), 2 warning (outside red).
// The boundary rule is the ground service's (strictly outside; booleans and enums by state mask;
// ignore values are nominal). This is the instantaneous value only: persistence, hysteresis and mode
// gating belong to the ground service alarms.
export function limitLevel(limit, value) {
  if (!limit) return 0;
  const v = Number(value);
  if (Number.isNaN(v) || limit.ignore.includes(v)) return 0;
  const outside = (lo, hi) => (lo !== null && v < lo) || (hi !== null && v > hi);
  const hit = (mask) => mask !== 0 && v >= 0 && v <= 31 && ((mask >>> v) & 1) === 1;
  if (outside(limit.redLo, limit.redHi) || hit(limit.redStates)) return 2;
  return outside(limit.yellowLo, limit.yellowHi) || hit(limit.yellowStates) ? 1 : 0;
}

export function createDictionary(tables, options = {}) {
  const { PACKETS, ENUMS, RECORDS = {}, DECODERS = {}, USER_LENGTH = {} } = tables;
  const derived = options.derived || { units: {}, indexed: {} };
  const derivedUnits = derived.units || {};
  const derivedIndexed = derived.indexed || {};

  const apidNames = {};
  const nameToApid = {};
  for (const [name, p] of Object.entries(PACKETS)) {
    const short = (options.apidNames && options.apidNames[p.apid]) || name.toUpperCase();
    apidNames[p.apid] = short;
    nameToApid[short] = p.apid;
  }

  const enumLabelArrays = {};
  function enumLabels(enumName) {
    if (!ENUMS[enumName]) return [];
    return enumLabelArrays[enumName] || (enumLabelArrays[enumName] = labelsByValue(ENUMS[enumName]));
  }
  // Label of an enum value, or the number as text when the value is not in the table.
  function enumLabel(enumName, value) {
    const l = enumLabels(enumName)[value];
    return l === undefined ? String(value) : l;
  }

  const parsed = new Map();
  function parseUncached(path) {
    const m = PATH_RE.exec(path);
    if (!m) return null;
    const [, pk, name, idxText, sub] = m;
    const index = idxText === undefined ? null : Number(idxText);
    if (pk === 'derived') {
      if (!(name in derivedUnits) || sub) return null;
      const count = derivedIndexed[name];
      const okIndex = count !== undefined ? index !== null && index < count : index === null;
      return okIndex ? { path, derived: true, key: name, index, unit: derivedUnits[name] } : null;
    }
    const packet = PACKETS[pk];
    const field = packet && packet.fields.find((f) => f.name === name);
    if (!field || field.type === 'pad') return null;
    const base = { path, derived: false, apid: packet.apid, field, name, index, sub, bit: false, def: field };
    if (field.bits) return index === null && field.bits.some((b) => b.name === sub) ? { ...base, bit: true } : null;
    if (field.type.startsWith('record:')) {
      const rec = RECORDS[field.type.slice(7)];
      const sf = rec && rec.fields.find((f) => f.name === sub && f.type !== 'pad');
      return sf && index !== null && index < field.count ? { ...base, def: sf } : null;
    }
    if (field.count) return index !== null && index < field.count && !sub ? base : null;
    return index === null && !sub ? base : null;
  }

  // Descriptor of a path, or null when it does not exist in the dictionary or derived registry.
  function parseParam(path) {
    if (parsed.has(path)) return parsed.get(path);
    const r = parseUncached(path);
    parsed.set(path, r);
    return r;
  }

  // Raw decoded value from the store (store.latest[apid]), or undefined when that packet has not arrived
  // or the descriptor is derived.
  function resolveParam(store, p) {
    if (p.derived) return undefined;
    const d = store.latest[p.apid];
    if (!d) return undefined;
    if (p.bit) return d[p.sub];
    let v = d[p.name];
    if (p.index !== null) v = v[p.index];
    if (p.sub) v = v[p.sub];
    return v;
  }

  // Decode user data (a DataView). Null for an unknown APID or a wrong length.
  function decodePayload(apid, dv) {
    const d = DECODERS[apid];
    if (!d || dv.byteLength !== USER_LENGTH[apid]) return null;
    return d(dv);
  }

  return {
    tables,
    version: tables.DICTIONARY_VERSION,
    apidNames, // { apid: shortName }
    apidName: (apid) => apidNames[apid] || ('0x' + Number(apid).toString(16).toUpperCase()),
    apidByName: (short) => nameToApid[short],
    apids: () => Object.keys(apidNames).map(Number),
    enumLabels, enumLabel,
    limitFor: (path) => limitFor(tables, path),
    parseParam, isValidParam: (path) => parseParam(path) !== null, resolveParam, decodePayload,
  };
}
