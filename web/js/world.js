// The 3D scene shared by the outside view and the simulated cameras: sky and light, ground and pad,
// tower and vehicle. apply(sample) poses everything that moves from one scene sample and keeps no
// history; prepareView() points the sun shadow map and the haze at what one camera is about to draw.
//
// Scene sample: pos (vehicle base, ENU [m]), quat (w, x, y, z), engineThrottle[6],
// engineGimbalPitch[3], engineGimbalYaw[3] [rad], engineRun[6], armAngle[2] [rad], flapAngle[4] [rad],
// and time (or simTime) [s, sim time].
import * as THREE from 'three';
import { VISUAL } from './visualParams.js';
import { enuToThree } from './frames.js';
import { sunDirectionThree, snapShadowCenter } from './sceneMath.js';
import { hazeUniforms } from './materialPatches.js';
import { buildScene } from './sceneBuilder.js';
import { applyEnvironment } from './environment.js';
import { addGroundImagery } from './groundImagery.js';
import { createVehicleView } from './vehicleView.js';
import { createTowerView } from './towerView.js';
import { SHIP_MODEL_URL } from './modelRig.js';
import { loadModel } from './modelLoader.js';

// Output settings of a renderer that draws this scene. A sensor pass reads the same settings.
export function configureRenderer(renderer) {
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = VISUAL.exposure;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
}

// options:
//   createPlume    plume factory (see vehicleView.js); cones without it
//   pinsWithModel  draw the sim's catch pins on the GLB Ship
//   pole           add the outside view's scale pole
//   shadows        sun shadows (default true)
//   groundDetail   fine ground texture and extra imagery filtering for cameras near or grazing the ground
//                  (default true). The outside view turns it off: from its distance it hardly shows, and it
//                  is a large part of the frame cost on a weak GPU.
//   baseUrl        prefix of data/ and assets/ for pages outside the web root
export function createWorld(renderer, options = {}) {
  configureRenderer(renderer);
  const baseUrl = options.baseUrl ?? '';
  const detail = options.groundDetail !== false;
  const scene = buildScene({ pole: options.pole, anisotropy: renderer.capabilities.getMaxAnisotropy(), detail });
  applyEnvironment(renderer, scene);
  const vehicle = createVehicleView({ createPlume: options.createPlume, pinsWithModel: options.pinsWithModel });
  scene.add(vehicle.root);
  const tower = createTowerView();
  scene.add(tower.root);

  const sun = scene.userData.sun;
  sun.castShadow = options.shadows !== false;
  const sunDir = sunDirectionThree(VISUAL.sunAzimuthDeg, VISUAL.sunElevationDeg, [0, 0, 0]);
  const center = [0, 0, 0], snapped = [0, 0, 0];

  // focus: {center: ENU [m], radius: [m]}, the sphere the shadow map must resolve.
  function prepareView(camera, focus) {
    enuToThree(focus.center[0], focus.center[1], focus.center[2], center);
    const radius = focus.radius;
    const texel = 2 * radius / sun.shadow.mapSize.x;
    snapShadowCenter(center, sunDir, texel, snapped);
    sun.target.position.set(snapped[0], snapped[1], snapped[2]);
    sun.position.set(snapped[0] + sunDir[0] * VISUAL.shadowDepth, snapped[1] + sunDir[1] * VISUAL.shadowDepth,
      snapped[2] + sunDir[2] * VISUAL.shadowDepth);
    sun.target.updateMatrixWorld();
    const box = sun.shadow.camera;
    if (box.right !== radius) {
      box.left = box.bottom = -radius;
      box.right = box.top = radius;
      box.updateProjectionMatrix();
    }
    sun.shadow.normalBias = 1.2 * texel; // [m] against self shadow acne
    hazeUniforms.uHazeFadeStart.value = camera.far * VISUAL.hazeFadeStart;
    hazeUniforms.uHazeFadeEnd.value = camera.far * VISUAL.hazeFadeEnd;
  }

  function apply(sample) {
    vehicle.apply(sample);
    tower.apply(sample);
  }

  // hello: the truth or camera stream hello (uses hello.tower).
  function setHello(hello) {
    tower.build(hello.tower);
    vehicle.setTower(hello.tower);
  }

  // Resolves when the GLB Ship has replaced the procedural one.
  function loadShipModel() {
    return loadModel(baseUrl + SHIP_MODEL_URL).then((model) => { vehicle.useModel(model); });
  }

  // Resolves to the imagery manifest, or null when none has been fetched.
  function loadGroundImagery() {
    return addGroundImagery(scene, renderer, scene.userData.placeholders, baseUrl, { detail });
  }

  return { scene, vehicle, tower, apply, setHello, prepareView, loadShipModel, loadGroundImagery };
}
