// How the GLB vehicle models bind to the sim. Pure module: no three, no DOM.
// The GLBs come from tools/models/export_starship.py. Their axes already match the vehicle Object3D
// (X = body x, Y = body z, Z = -body y; see frames.js), with the origin on the centerline at the base.

import { ENGINE_COUNT, SL_COUNT } from './engineLayout.js';

export const SHIP_MODEL_URL = 'assets/models/ship.glb';
export const BOOSTER_MODEL_URL = 'assets/models/booster.glb';

// Where the static booster preview stands, sim ENU [m]: west of the pad, away from the tower (east). Visual choice.
export const BOOSTER_PREVIEW_ENU = Object.freeze([-80, 0, 0]);

// GLB node of sim engine i: 0..2 sea level (gimbaled), 3..5 Raptor Vacuum (fixed).
export function engineNodeName(i) {
  return i < SL_COUNT ? 'engine_SL' + (i + 1) : 'engine_RV' + (i - SL_COUNT + 1);
}

// Empty at the nozzle exit, child of the engine node.
export function plumeNodeName(i) { return 'fx_plume_' + engineNodeName(i); }

const DEG = Math.PI / 180;

// The four Ship flaps in stream order (flapAngle[i]): 0 fwd L, 1 fwd R, 2 aft L, 3 aft R; L is body +y.
// The sim's fold angle delta [rad] is 0 fully extended in the body y-z plane and positive toward the
// leeward side (body -x); every hinge is modelled parallel to body z.
// The GLB flap nodes have a translation (the pivot) and no rotation, so the hinge is named here:
// `axis` is the hinge direction in the model frame (X = body x, Y = body z, Z = -body y), so +Y is
// body +z. A right-handed turn about +axis increases delta, which makes the two sides mirror images.
// `restAngle` [rad] is delta of the mesh as exported: the fold of each flap's mid surface (bisector of
// its two skins, projected on the body x-y plane), measured from the ship.glb vertices. The source
// model is third party (see assets/models/LICENSE.txt), so these are not SpaceX data. Re-measure after
// a re-export (run_unit_node.mjs checks them against the GLB). The forward flaps also lean with the
// nose taper (skin normals about 9 deg toward +z); that lean stays in the drawn mesh.
const flap = (node, side, restDeg) =>
  Object.freeze({ node, side, axis: Object.freeze([0, side, 0]), restAngle: restDeg * DEG });
export const SHIP_FLAPS = Object.freeze([
  flap('flap_fwd_L', 1, 34.6),
  flap('flap_fwd_R', -1, 34.6),
  flap('flap_aft_L', 1, 4.7),
  flap('flap_aft_R', -1, 4.7),
]);
export const FLAP_COUNT = SHIP_FLAPS.length;

// Rotation of flap i's node for fold angle delta [rad] when its mesh was built at fold angle
// restAngle [rad]. Writes a quaternion in three's Quaternion.set(x, y, z, w) order.
export function flapNodeQuat(i, delta, restAngle, out) {
  const axis = SHIP_FLAPS[i].axis;
  const half = 0.5 * (delta - restAngle);
  const s = Math.sin(half);
  out[0] = axis[0] * s; out[1] = axis[1] * s; out[2] = axis[2] * s; out[3] = Math.cos(half);
  return out;
}

// Names the ship model must contain to replace the procedural Ship. Returns the missing ones.
export function missingShipNodes(hasNode) {
  const required = ['hull'];
  for (let i = 0; i < ENGINE_COUNT; i++) required.push(engineNodeName(i), plumeNodeName(i));
  for (const f of SHIP_FLAPS) required.push(f.node);
  return required.filter((name) => !hasNode(name));
}

// URL options: ?model=off keeps the procedural Ship, ?booster=pad shows the static booster preview
// (and is the only case in which booster.glb is downloaded).
export function modelOptions(search) {
  const params = new URLSearchParams(search);
  return { ship: params.get('model') !== 'off', boosterPad: params.get('booster') === 'pad' };
}
