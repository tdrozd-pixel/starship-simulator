// Drapes the aerial imagery fetched by tools/earth/fetch_ground.py on the ground around the landing target.
// Visual only. Without web/data/ground/ (not in git) the flat placeholder ground stays.
import * as THREE from 'three';
import { VISUAL } from './visualParams.js';
import { makeGroundLayer, GROUND_ORDER } from './sceneBuilder.js';
import { patchMaterial } from './materialPatches.js';

const FOLDER = 'data/ground/';

// Replaces three's map lookup for the imagery layers:
// - With detail on, beyond what the GPU's anisotropic filter reaches (a low camera looking far, or a long
//   lens near the horizon, where a pixel is a hundred times longer than it is wide) four filtered samples
//   are spread along the pixel's long axis, so the picture keeps its detail across the view instead of
//   blurring.
// - The service returns black outside its coverage (open water): those pixels are dropped.
// - The photographs carry the haze of their own flight, which the scene's haze would add to again, so
//   contrast and colour are restored a little (style, visualParams.js).
const SUPERSAMPLED_LOOKUP = `
  vec2 imageryDx = dFdx(vMapUv), imageryDy = dFdy(vMapUv);
  float lengthX = length(imageryDx), lengthY = length(imageryDy);
  vec2 major = lengthX > lengthY ? imageryDx : imageryDy;
  vec2 minor = lengthX > lengthY ? imageryDy : imageryDx;
  vec4 sampledDiffuseColor;
  if (max(lengthX, lengthY) > ${VISUAL.imagerySupersampleRatio.toFixed(1)} * min(lengthX, lengthY)) {
    vec2 along = major * 0.25;
    sampledDiffuseColor = 0.25 * (textureGrad(map, vMapUv - 1.5 * along, along, minor)
      + textureGrad(map, vMapUv - 0.5 * along, along, minor) + textureGrad(map, vMapUv + 0.5 * along, along, minor)
      + textureGrad(map, vMapUv + 1.5 * along, along, minor));
  } else {
    sampledDiffuseColor = textureGrad(map, vMapUv, imageryDx, imageryDy);
  }`;
const PLAIN_LOOKUP = `
  vec4 sampledDiffuseColor = texture2D(map, vMapUv);`;
const IMAGERY_TONE = `
  if (max(max(sampledDiffuseColor.r, sampledDiffuseColor.g), sampledDiffuseColor.b) < 0.004) discard;
  {
    float lum = dot(sampledDiffuseColor.rgb, vec3(0.2126, 0.7152, 0.0722));
    vec3 tone = max(vec3(0.0), mix(vec3(lum), sampledDiffuseColor.rgb, ${VISUAL.imagerySaturation.toFixed(2)}));
    sampledDiffuseColor.rgb = tone * pow(max(lum, 1e-4) / ${VISUAL.imageryContrastPivot.toFixed(2)}, ${(VISUAL.imageryContrast - 1).toFixed(2)});
  }
  diffuseColor *= sampledDiffuseColor;`;

function layerMesh(texture, halfWidth, order, detail) {
  const material = new THREE.MeshLambertMaterial({ map: texture });
  material.color.setScalar(VISUAL.imageryGain);
  patchMaterial(material, detail ? 'imagery-detail' : 'imagery', (shader) => {
    shader.fragmentShader = shader.fragmentShader.replace('#include <map_fragment>',
      (detail ? SUPERSAMPLED_LOOKUP : PLAIN_LOOKUP) + IMAGERY_TONE);
  });
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(2 * halfWidth, 2 * halfWidth), material);
  mesh.rotation.x = -Math.PI / 2; // image top = north (three -Z), image right = east (+X)
  return makeGroundLayer(mesh, order, detail ? VISUAL.groundGrain.imagery : 0, VISUAL.groundScrub);
}

// Resolves to the manifest once the layers are in the scene, or null when no imagery has been fetched.
// options.detail: as createWorld's groundDetail (default true).
export async function addGroundImagery(scene, renderer, placeholders, baseUrl = '', options = {}) {
  const detail = options.detail !== false;
  const response = await fetch(baseUrl + FOLDER + 'ground.json');
  if (!response.ok) return null;
  const manifest = await response.json();
  const loader = new THREE.TextureLoader();
  // Widest first, so the detailed layers draw over it.
  const layers = [...manifest.layers].sort((a, b) => b.halfWidth - a.halfWidth);
  const textures = await Promise.all(layers.map((layer) => loader.loadAsync(baseUrl + FOLDER + layer.file)));
  layers.forEach((layer, i) => {
    textures[i].colorSpace = THREE.SRGBColorSpace;
    textures[i].anisotropy = renderer.capabilities.getMaxAnisotropy();
    scene.add(layerMesh(textures[i], layer.halfWidth, GROUND_ORDER.imagery + i, detail));
  });
  // The flat ground becomes the sea beyond the imagery. It gets a new material without the soil detail:
  // water has none, and this plane lies under everything else.
  const sea = placeholders.ground;
  sea.material.dispose();
  sea.material = new THREE.MeshLambertMaterial({ color: VISUAL.seaColor });
  makeGroundLayer(sea, GROUND_ORDER.base, 0);
  sea.scale.setScalar(VISUAL.seaScale);
  return manifest;
}
