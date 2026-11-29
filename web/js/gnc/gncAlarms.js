// GNC text for ground service alarms. Pure module. The server sends a generated title, the raw value
// in dictionary units and a limit text; this console names the equipment (SL1, RV2, packet short
// names), shows angles in degrees and enum values by label. Keys are stable
// ("<packet>.<param path>", "link.<apid>", "link.all", "link.loss"); unknown keys keep the server text.
import { alarmValueText } from '../console/alarmModel.js';
import { RAD2DEG } from '../console/paramFormat.js';
import { APID_NAMES, POWER_ENGINE_LABELS } from './gncPackets.js';
import { parseParam, dictionary } from './gncDictionary.js';

const AXES = ['X', 'Y', 'Z'];
const TITLES = {
  'fsw_status.propellant': () => 'Propellant reserve low',
  'fsw_status.flags.navValid': () => 'Navigation not valid',
  'navigation.positionSigmaEast': () => 'Position sigma east',
  'navigation.positionSigmaNorth': () => 'Position sigma north',
  'navigation.gnssUpdateAge': () => 'GNSS update age',
  'navigation.altimeterUpdateAge': () => 'Altimeter update age',
  'navigation.angularRate[i]': (i) => 'Body rate ' + AXES[i],
  'guidance_control.attitudeError[i]': (i) => 'Attitude error ' + AXES[i],
  'guidance_control.engines[i].throttle': (i) => POWER_ENGINE_LABELS[i] + ' throttle command saturated',
  'actuator_feedback.engines[i].pitch': (i) => POWER_ENGINE_LABELS[i] + ' gimbal pitch',
  'actuator_feedback.engines[i].yaw': (i) => POWER_ENGINE_LABELS[i] + ' gimbal yaw',
  'actuator_feedback.engines[i].valid': (i) => POWER_ENGINE_LABELS[i] + ' gimbal sensor invalid',
  'engine_status.engines[i].state': (i) => POWER_ENGINE_LABELS[i] + ' engine state',
  'engine_status.engines[i].valid': (i) => POWER_ENGINE_LABELS[i] + ' engine sensor invalid',
  'gnss.fixType': () => 'GNSS fix',
  'gnss.satellitesUsed': () => 'GNSS satellites used',
  'gnss.horizontalSigma': () => 'GNSS horizontal sigma',
  'gnss.verticalSigma': () => 'GNSS vertical sigma',
  'catch_status.flags.aborted': () => 'CATCH ABORTED',
};

function titleFor(a) {
  const key = String(a.key);
  if (key === 'link.all') return 'ALL TELEMETRY STALE, nothing is being received';
  if (key === 'link.loss') return 'Downlink packet loss';
  if (key.startsWith('link.')) {
    const name = APID_NAMES[Number(key.slice(5))];
    return name ? name + ' telemetry stale' : a.title;
  }
  const m = /\[(\d+)\]/.exec(key);
  const fn = TITLES[key.replace(/\[\d+\]/, '[i]')];
  return fn ? fn(m ? Number(m[1]) : null) : a.title;
}

// Degrees with enough decimals to tell a value from the limit it violated.
const deg = (rad) => String(Number((rad * RAD2DEG).toFixed(2)));

const percent = (fraction) => String(Number((fraction * 100).toFixed(1)));

// Dictionary unit -> [convert, display unit].
const DISPLAY = { rad: [deg, ' deg'], 'rad/s': [deg, ' deg/s'], fraction: [percent, ' %'] };

// The server limit text ("> 0.2356 rad", "state = 3", "state in {0, 1}", "state = false") in console
// units and labels.
function limitText(limit, p) {
  if (!limit || !p) return limit || '';
  const m = /^([<>]) (-?[0-9.eE+-]+) (rad|rad\/s|fraction)$/.exec(limit);
  if (m) return m[1] + ' ' + DISPLAY[m[3]][0](Number(m[2])) + DISPLAY[m[3]][1];
  if (p.def.enum && limit.startsWith('state ')) return limit.replace(/\d+/g, (v) => dictionary.enumLabel(p.def.enum, Number(v)));
  return limit;
}

export function describeAlarm(a) {
  const p = String(a.key).startsWith('link.') ? null : parseParam(String(a.key));
  let value = alarmValueText(a);
  if (p && !p.derived && a.value !== null && a.value !== undefined) {
    if (p.def.enum) value = dictionary.enumLabel(p.def.enum, a.value);
    else if (typeof a.value === 'boolean') value = ''; // the title and the limit say it
    else if (DISPLAY[p.def.unit]) value = DISPLAY[p.def.unit][0](a.value) + DISPLAY[p.def.unit][1];
  }
  // The value is the one that caused the latest transition: for a returned alarm that is the value
  // back inside the limit, so it must not read as the violating one.
  if (a.state === 'rtn_unack' && value) value = 'back at ' + value;
  // The link.all title already says what its limit text ("every received APID stale") says.
  const limit = a.key === 'link.all' ? '' : p && !p.derived ? limitText(a.limit, p) : (a.limit || '');
  return { title: titleFor(a), value, limit };
}
