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

// Names the ship model must contain to replace the procedural Ship. Returns the missing ones.
export function missingShipNodes(hasNode) {
  const required = ['hull'];
  for (let i = 0; i < ENGINE_COUNT; i++) required.push(engineNodeName(i), plumeNodeName(i));
  return required.filter((name) => !hasNode(name));
}

// URL options: ?model=off keeps the procedural Ship, ?booster=pad shows the static booster preview
// (and is the only case in which booster.glb is downloaded).
export function modelOptions(search) {
  const params = new URLSearchParams(search);
  return { ship: params.get('model') !== 'off', boosterPad: params.get('booster') === 'pad' };
}
