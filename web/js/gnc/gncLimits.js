// The dictionary alarm limits the GNC lamps use. Pure module. The numbers live only in
// telemetry/dictionary.json (their sources are in docs/telemetry/gnc_packets.md, "Alarm limits").
// Lamps show the instantaneous value against these limits; persistence, hysteresis, mode gating and
// acknowledgement belong to the ground service alarms in the header banner.
// Every engine and axis of a group shares one limit entry, so engine 0 stands for all.
import * as TABLES from '../console/telemetry.generated.js';
import { limitFor } from '../console/dictionary.js';

function required(path) {
  const l = limitFor(TABLES, path);
  if (!l) throw new Error('the telemetry dictionary has no limit for ' + path);
  return l;
}

export const LIM = {
  gnssAge: required('navigation.gnssUpdateAge'), // [s]
  altAge: required('navigation.altimeterUpdateAge'), // [s]
  gimbalPitch: required('actuator_feedback.engines[0].pitch'), // [rad], per axis
  gimbalYaw: required('actuator_feedback.engines[0].yaw'), // [rad], per axis
  throttle: required('guidance_control.engines[0].throttle'), // [fraction], commanded
};
