// The light the plumes cast on the engine bells, the skirt interior and the ground. Optional companion of
// plumes.js; one per vehicle. Only light: nothing here draws glow, smoke or reflections.
//
// Parent `object` to the vehicle Object3D (vehicleView root, frames.js) with an identity transform: the
// origin is on the centerline at the vehicle base, +Y toward the nose, X = body x, Z = -body y.
// The two lights stay in the scene at intensity 0 when the engines are off, so lit materials never
// recompile. Do not set `visible = false` on the object or an ancestor while rendering: three.js then
// drops the lights from the light count and recompiles every lit material.
//
// No shadows (a shadowed point source costs six more scene draws per camera). three.js therefore lights
// through walls, which is limited by construction: the strong, far reaching source is a spot light that
// shines only into the hemisphere below it, so it cannot touch anything higher than itself, and the weak
// source that has to shine up into the engine bay has a short range. The outer hull faces away from both.
// What can still be lit although it should be hidden: small downward facing details and fairings on the
// outside of the lowest part of the skirt, and nothing is shaded by the nozzles.
// The same inputs always give the same light. update() takes the same time, ambient pressure ratio and
// ground distance as the plumes.
import * as THREE from 'three';
import { PLUME_LIGHT, createPlumeLightState, plumeLightState } from './plumeLightModel.js';

export function createPlumeLight({ exitHeight = PLUME_LIGHT.exitHeight } = {}) {
  const state = createPlumeLightState(exitHeight);
  const object = new THREE.Group();
  object.name = 'plumeLight';
  const upper = new THREE.PointLight(0xffffff, 0, PLUME_LIGHT.upperRange, 2);
  const lower = new THREE.SpotLight(0xffffff, 0, PLUME_LIGHT.lowerRange, Math.PI / 2, PLUME_LIGHT.lowerPenumbra, 2);
  upper.position.y = exitHeight;
  lower.position.y = exitHeight;
  lower.target.position.y = exitHeight - 1; // aims along vehicle -Y
  object.add(upper, lower, lower.target);

  function apply(light, from) {
    light.intensity = from.intensity;
    if (from.intensity <= 0) return;
    light.position.set(from.x, from.y, from.z);
    light.color.setRGB(from.r, from.g, from.b); // linear working space
    if (light.target) light.target.position.set(from.x, from.y - 1, from.z);
  }

  // throttles, running: all six engines (see plumeLightState); time: [s] frame capture time.
  function update({ throttles, running, time = 0, ambientPressureRatio = 1, groundDistance = Infinity }) {
    plumeLightState(state, throttles, running, time, ambientPressureRatio, groundDistance);
    apply(upper, state.upper);
    apply(lower, state.lower);
  }

  function dispose() {
    object.removeFromParent();
    upper.dispose();
    lower.dispose();
  }

  return { object, update, dispose };
}
