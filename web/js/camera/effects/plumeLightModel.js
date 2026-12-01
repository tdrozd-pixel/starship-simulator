// Where the light of the plumes sits and how strong it is. Pure module: no three, no DOM.
// The plume cluster is approximated by two small sources on the line below the running engines: one just
// below the nozzle exits (bells, skirt interior, engine bay) and one down the plume shining downward
// (pad and ground).
// Positions are in the vehicle Object3D frame (frames.js): origin on the centerline at the vehicle base,
// +Y toward the nose, X = body x, Z = -body y. All strengths, colours and depths are visual estimates,
// not radiometry.
import { createShape, plumeShape } from './plumeShape.js';
import { flicker } from './seeding.js';
import { ENGINE_COUNT, isSeaLevel, enginePositionBody } from '../../engineLayout.js';
import { bodyDirToThreeLocal } from '../../frames.js';

export const PLUME_LIGHT = Object.freeze({
  exitHeight: 0.37, // [m] sea level nozzle exit plane above the base in ship.glb
  exitRadiusSl: 0.65, // [m] estimate, as VISUAL.nozzleExitRadiusSl
  exitRadiusVac: 1.2, // [m] estimate, as VISUAL.nozzleExitRadiusRvac
  // [cd, in the scene's light units] per sea level engine at full throttle at sea level
  upperIntensity: 7,
  lowerIntensity: 55,
  upperDepth: 1.8, // [m] below the nozzle exits
  upperLift: 1.0, // [m] closest approach of the upper source to the ground
  lowerDepthFraction: 0.3, // of the visible plume length
  lowerLift: 4.5, // [m] closest approach to the ground (closer burns a hot spot and only grazes the pad)
  upperRange: 11, // [m] three.js cut-off distance: reaches the bay dome, not up the hull
  lowerRange: 160, // [m]
  lowerPenumbra: 0.35, // soft edge of the downward hemisphere
  flicker: 0.04, // relative brightness variation
});

const source = () => ({ x: 0, y: 0, z: 0, intensity: 0, r: 0, g: 0, b: 0 });

// Output of plumeLightState, plus its scratch space (so updates do not allocate).
export function createPlumeLightState(exitHeight = PLUME_LIGHT.exitHeight) {
  return {
    exitHeight, upper: { ...source(), y: exitHeight }, lower: { ...source(), y: exitHeight },
    shape: createShape(), position: [0, 0, 0], local: [0, 0, 0],
  };
}

function colour(out, r, g, b) { out.r = r; out.g = g; out.b = b; }

// throttles: per engine actual fraction of rated flow, sim engine order (0..2 sea level, 3..5 vacuum);
// running: array of flags or a bit mask (engineRunMask); groundDistance: [m] from the nozzle exit down
// the plume axis, Infinity if none. Positions keep their last value while nothing runs.
export function plumeLightState(out, throttles, running, time, ambientPressureRatio = 1, groundDistance = Infinity) {
  const P = PLUME_LIGHT;
  const mask = typeof running === 'number';
  let total = 0, x = 0, z = 0, length = 0, afterburn = 0;
  for (let i = 0; i < ENGINE_COUNT && i < throttles.length; i++) {
    const on = mask ? (running >> i) & 1 : running[i];
    const throttle = throttles[i];
    if (!on || !(throttle > 0.001)) continue;
    const sl = isSeaLevel(i);
    const radius = sl ? P.exitRadiusSl : P.exitRadiusVac;
    plumeShape(out.shape, radius, !sl, throttle, ambientPressureRatio);
    // Same surface brightness at every size, so total emission follows the nozzle area.
    const weight = out.shape.intensity * (radius / P.exitRadiusSl) * (radius / P.exitRadiusSl);
    enginePositionBody(i, out.position);
    bodyDirToThreeLocal(out.position[0], out.position[1], out.position[2], out.local);
    total += weight;
    x += weight * out.local[0];
    z += weight * out.local[2];
    length += weight * out.shape.length;
    afterburn += weight * out.shape.afterburn;
  }
  if (!(total > 0)) {
    out.upper.intensity = 0;
    out.lower.intensity = 0;
    return out;
  }
  x /= total;
  z /= total;
  length /= total;
  afterburn /= total;

  const ground = Number.isFinite(groundDistance) ? Math.max(groundDistance, 0) : Infinity;
  // A depth below zero puts the source above the exit plane: at touchdown the flame fills the bay.
  const upperDepth = Math.min(P.upperDepth, ground - P.upperLift);
  const lowerDepth = Math.min(P.lowerDepthFraction * length, ground - P.lowerLift);
  const t = Number.isFinite(time) ? time : 0;

  const upper = out.upper, lower = out.lower;
  upper.x = x; upper.y = out.exitHeight - upperDepth; upper.z = z;
  lower.x = x; lower.y = out.exitHeight - lowerDepth; lower.z = z;
  upper.intensity = P.upperIntensity * total * (1 + P.flicker * flicker(t, 23, 101));
  lower.intensity = P.lowerIntensity * total * (1 + P.flicker * flicker(t, 23, 211));
  // Violet near the exits; the burning tail adds orange-pink further down. Linear colour.
  colour(upper, 0.52, 0.47, 1.0);
  const warm = 0.7 * Math.min(Math.max(afterburn, 0), 1);
  colour(lower, 0.62 + 0.38 * warm, 0.5 + 0.06 * warm, 1.0 - 0.55 * warm);
  return out;
}
