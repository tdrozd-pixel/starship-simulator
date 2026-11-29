// Drapes the aerial imagery fetched by tools/earth/fetch_ground.py on the ground around the landing target.
// Visual only. Without web/data/ground/ (not in git) the flat placeholder ground stays.
import * as THREE from 'three';
import { VISUAL } from './visualParams.js';

const FOLDER = 'data/ground/';

// The layers lie in the same plane. They are drawn first, back to front, without writing depth, so they
// cannot z-fight at long range and everything else draws on top.
function layerMesh(texture, halfWidth, order) {
  const material = new THREE.MeshBasicMaterial({ map: texture, depthWrite: false, fog: true });
  // The service returns black outside its coverage (open water): drop those pixels.
  material.onBeforeCompile = (shader) => {
    shader.fragmentShader = shader.fragmentShader.replace('#include <map_fragment>',
      '#include <map_fragment>\n  if (max(max(diffuseColor.r, diffuseColor.g), diffuseColor.b) < 0.004) discard;');
  };
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(2 * halfWidth, 2 * halfWidth), material);
  mesh.rotation.x = -Math.PI / 2; // image top = north (three -Z), image right = east (+X)
  mesh.renderOrder = order;
  return mesh;
}

// Resolves to the manifest once the layers are in the scene, or null when no imagery has been fetched.
export async function addGroundImagery(scene, renderer, placeholders) {
  const response = await fetch(FOLDER + 'ground.json');
  if (!response.ok) return null;
  const manifest = await response.json();
  const loader = new THREE.TextureLoader();
  // Widest first, so the detailed layers draw over it.
  const layers = [...manifest.layers].sort((a, b) => b.halfWidth - a.halfWidth);
  const textures = await Promise.all(layers.map((layer) => loader.loadAsync(FOLDER + layer.file)));
  layers.forEach((layer, i) => {
    textures[i].colorSpace = THREE.SRGBColorSpace;
    textures[i].anisotropy = renderer.capabilities.getMaxAnisotropy();
    scene.add(layerMesh(textures[i], layer.halfWidth, -10 + i));
  });
  // The flat ground becomes the sea beyond the imagery; the debug grid goes.
  placeholders.ground.material.color.set(VISUAL.seaColor);
  placeholders.ground.material.depthWrite = false;
  placeholders.ground.renderOrder = -20;
  placeholders.ground.scale.setScalar(VISUAL.seaScale);
  placeholders.grid.visible = false;
  scene.fog.near = VISUAL.imageryFogNear;
  scene.fog.far = VISUAL.imageryFogFar;
  return manifest;
}
