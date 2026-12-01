// The static scene: sun, ground, pad apron and (optionally) the outside view's scale pole.
// Placeholder site. TODO(phase 0, item 6): replace with real site geometry (Starbase pad, tower, terrain).
//
// The ground is several flat layers at the same height. They are drawn first, back to front, without
// writing depth, so they cannot z-fight at any range (a camera with a 0.05 m near plane has only about
// 1 cm of depth resolution at 100 m). An invisible plane just below then writes the ground's depth, so
// nothing under the ground shows through.
import * as THREE from 'three';
import { VISUAL } from './visualParams.js';
import { enuToThree } from './frames.js';
import { addHaze, addGroundGrain, addSkyFill } from './materialPatches.js';
import { createPadApron } from './padSurface.js';

// Draw order of the ground layers (all before the default 0).
export const GROUND_ORDER = Object.freeze({ base: -20, imagery: -12, apron: -8, depth: -5 });

export function makeGroundLayer(mesh, order, grain, scrub = 0) {
  mesh.material.depthWrite = false;
  mesh.renderOrder = order;
  mesh.receiveShadow = true;
  addSkyFill(mesh.material);
  if (grain) addGroundGrain(mesh.material, grain, scrub);
  addHaze(mesh.material);
  return mesh;
}

function makeLabel(text) {
  const c = document.createElement('canvas');
  c.width = 128; c.height = 48;
  const g = c.getContext('2d');
  g.fillStyle = 'rgba(0,0,0,0.55)';
  g.fillRect(0, 0, 128, 48);
  g.fillStyle = '#fff';
  g.font = 'bold 28px monospace';
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.fillText(text, 64, 26);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  const spr = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false }));
  spr.scale.set(8, 3, 1);
  spr.renderOrder = 10;
  return spr;
}

// A height scale for the outside view. It does not exist at the site, so camera views leave it out.
function buildPole(scene) {
  const e = [0, 0, 0];
  const pole = new THREE.Group();
  enuToThree(VISUAL.poleOffsetEast, 0, 0, e);
  pole.position.set(e[0], e[1], e[2]);
  const mat = new THREE.MeshStandardMaterial({ color: 0xe0e0e0, roughness: 0.8 });
  const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.3, 0.3, VISUAL.poleHeight, 12), mat);
  shaft.position.y = VISUAL.poleHeight / 2;
  shaft.castShadow = true;
  pole.add(shaft);
  const tickMat = new THREE.MeshStandardMaterial({ color: 0xb82828, roughness: 0.8 });
  for (let h = VISUAL.tickSpacing; h <= VISUAL.poleHeight + 1e-6; h += VISUAL.tickSpacing) {
    const major = Math.abs(h / 50 - Math.round(h / 50)) < 1e-9;
    const len = major ? 5 : 2.5;
    const tick = new THREE.Mesh(new THREE.BoxGeometry(len, 0.3, 0.3), tickMat);
    tick.position.set(len / 2, h, 0);
    pole.add(tick);
    if (major || h === VISUAL.tickSpacing) {
      const lab = makeLabel(h + ' m');
      lab.position.set(len + 4.5, h, 0);
      pole.add(lab);
    }
  }
  scene.add(pole);
}

// options.pole: add the scale pole. options.anisotropy: texture filtering of the apron.
// options.detail: fine ground detail (default true).
// The sun is scene.userData.sun; world.js points it and fits its shadow box for each view.
export function buildScene(options = {}) {
  const detail = options.detail !== false;
  const grain = (kind) => (detail ? VISUAL.groundGrain[kind] : 0);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x87b6e8); // until applyEnvironment() replaces it with the sky

  const sun = new THREE.DirectionalLight(VISUAL.sunColor, VISUAL.sunIntensity);
  sun.shadow.mapSize.set(VISUAL.shadowMapSize, VISUAL.shadowMapSize);
  sun.shadow.camera.near = 1;
  sun.shadow.camera.far = 2 * VISUAL.shadowDepth;
  sun.shadow.bias = -0.00004;
  scene.add(sun, sun.target);
  scene.userData.sun = sun;

  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(4000, 4000),
    new THREE.MeshLambertMaterial({ color: VISUAL.soilColor }));
  ground.rotation.x = -Math.PI / 2;
  scene.add(makeGroundLayer(ground, GROUND_ORDER.base, grain('soil'), VISUAL.groundScrub));
  scene.userData.placeholders = { ground }; // groundImagery.js restyles this when imagery exists

  scene.add(makeGroundLayer(createPadApron(options.anisotropy ?? 4), GROUND_ORDER.apron, grain('concrete')));

  const depthCap = new THREE.Mesh(
    new THREE.PlaneGeometry(4000 * VISUAL.seaScale, 4000 * VISUAL.seaScale),
    new THREE.MeshBasicMaterial({ colorWrite: false }));
  depthCap.rotation.x = -Math.PI / 2;
  depthCap.position.y = -0.05;
  depthCap.renderOrder = GROUND_ORDER.depth;
  scene.add(depthCap);

  if (options.pole) buildPole(scene);
  return scene;
}
