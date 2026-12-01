// Numbers the 3D scene derives from a scene sample or from fixed visual settings: sun direction, sun
// shadow fit, plume inputs and the plume's light. Visual only, nothing here feeds physics.
// Pure module: no three, no DOM. Every function depends only on its arguments (no history, no clock).
import { enuToThree } from './frames.js';

const DEG = Math.PI / 180;

// Unit vector toward the sun in three.js coordinates. Azimuth is clockwise from north, as on a compass.
export function sunDirectionThree(azimuthDeg, elevationDeg, out) {
  const az = azimuthDeg * DEG, el = elevationDeg * DEG;
  return enuToThree(Math.cos(el) * Math.sin(az), Math.cos(el) * Math.cos(az), Math.sin(el), out);
}

// Static air pressure over sea level standard, US76 troposphere (good to 11 km; the hop stays under 1 km).
// altitude: [m] above mean sea level.
export function ambientPressureRatio(altitude) {
  const h = Math.min(11000, Math.max(-500, altitude));
  return Math.pow(1 - 2.25577e-5 * h, 5.25588);
}

// Distance along the exhaust axis from a nozzle exit to the ground plane [m]; Infinity when the axis
// does not point down. height: exit above the ground [m]; downward: -z component of the unit axis.
export function groundDistanceAlongAxis(height, downward) {
  if (!(downward > 1e-6)) return Infinity;
  return Math.max(0, height) / downward;
}

// Sum of the actual throttles of the engines that are producing thrust [engines at full flow].
export function runningThrust(engineThrottle, engineRun) {
  let sum = 0;
  for (let i = 0; i < engineThrottle.length; i++) {
    if (engineRun[i] && engineThrottle[i] > 0.001) sum += Math.min(1, engineThrottle[i]);
  }
  return sum;
}

// Height of the plume's light in the vehicle's local frame [m above the base, along the axis]:
// `preferred` below the nozzles, but never below the ground. baseHeight: vehicle base above ground [m].
export function plumeLightLocalHeight(baseHeight, preferred, groundClearance) {
  return Math.min(0.2, Math.max(-preferred, groundClearance - baseHeight));
}

function normalize3(v) {
  const n = Math.hypot(v[0], v[1], v[2]) || 1;
  v[0] /= n; v[1] /= n; v[2] /= n;
  return v;
}

// Snaps a shadow box centre to whole shadow map texels in the plane across the sun direction, so shadow
// edges do not crawl as the box follows the vehicle. All vectors are three.js coordinates; sunDir is unit.
export function snapShadowCenter(center, sunDir, texel, out) {
  // Basis across the light. The sun is never straight up here, but keep a fallback.
  const ref = Math.abs(sunDir[1]) < 0.999 ? [0, 1, 0] : [1, 0, 0];
  const right = normalize3([
    ref[1] * sunDir[2] - ref[2] * sunDir[1],
    ref[2] * sunDir[0] - ref[0] * sunDir[2],
    ref[0] * sunDir[1] - ref[1] * sunDir[0]]);
  const up = [
    sunDir[1] * right[2] - sunDir[2] * right[1],
    sunDir[2] * right[0] - sunDir[0] * right[2],
    sunDir[0] * right[1] - sunDir[1] * right[0]];
  const u = center[0] * right[0] + center[1] * right[1] + center[2] * right[2];
  const v = center[0] * up[0] + center[1] * up[1] + center[2] * up[2];
  const du = Math.round(u / texel) * texel - u;
  const dv = Math.round(v / texel) * texel - v;
  for (let i = 0; i < 3; i++) out[i] = center[i] + du * right[i] + dv * up[i];
  return out;
}
