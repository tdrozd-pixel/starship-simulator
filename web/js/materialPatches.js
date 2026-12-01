// Shader additions to three's built-in lit materials: aerial haze and the skylight occlusion inside the
// aft skirt. Visual only.
// Haze is mixed in linear light before tone mapping (three's own fog is applied after it), so the scene
// looks the same drawn directly or through a post-processing pass that renders to an HDR target.
import * as THREE from 'three';
import { VISUAL } from './visualParams.js';
import { sunDirectionThree } from './sceneMath.js';
import { groundDetail } from './groundDetail.js';

// Shared by every hazed material; world.js sets the fade distances for each view before drawing it.
export const hazeUniforms = {
  uHazeColor: { value: new THREE.Color().setRGB(...VISUAL.skyHorizon, THREE.LinearSRGBColorSpace) },
  uHazeDensity: { value: VISUAL.hazeExtinction },
  uHazeFadeStart: { value: VISUAL.far * VISUAL.hazeFadeStart },
  uHazeFadeEnd: { value: VISUAL.far * VISUAL.hazeFadeEnd },
};

// Adds a named shader patch to a material. Several patches can be stacked; the program cache key lists
// their names, so materials with different patches never share a compiled program.
export function patchMaterial(material, name, patch) {
  let patches = material.userData.patches;
  if (!patches) {
    patches = material.userData.patches = [];
    material.onBeforeCompile = (shader, renderer) => {
      for (const p of patches) p.patch(shader, renderer);
    };
    material.customProgramCacheKey = () => patches.map((p) => p.name).join('+');
  }
  if (patches.some((p) => p.name === name)) return material;
  patches.push({ name, patch });
  material.needsUpdate = true;
  return material;
}

export function addHaze(material) {
  return patchMaterial(material, 'haze', (shader) => {
    Object.assign(shader.uniforms, hazeUniforms);
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying float vHazeDistance;')
      .replace('#include <project_vertex>', '#include <project_vertex>\nvHazeDistance = length(mvPosition.xyz);');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', `#include <common>
uniform vec3 uHazeColor; uniform float uHazeDensity; uniform float uHazeFadeStart; uniform float uHazeFadeEnd;
varying float vHazeDistance;`)
      .replace('#include <opaque_fragment>', `{
  float haze = 1.0 - exp(-uHazeDensity * vHazeDistance);
  haze = max(haze, smoothstep(uHazeFadeStart, uHazeFadeEnd, vHazeDistance));
  outgoingLight = mix(outgoingLight, uHazeColor, haze);
}
#include <opaque_fragment>`);
  });
}

// The environment light has no occlusion of its own, so without this the inside of the open aft skirt
// would be lit like open sky. uniforms.uWorldToVehicle: inverse of the vehicle's world matrix
// (vehicle local Y is the vehicle axis). Applies to standard materials only.
export function addSkirtOcclusion(material, uniforms) {
  return patchMaterial(material, 'skirt', (shader) => {
    Object.assign(shader.uniforms, uniforms, {
      uSkirt: { value: new THREE.Vector3(VISUAL.skirtRadius, VISUAL.skirtDepth, VISUAL.skirtSkyVisibility) },
    });
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nuniform mat4 uWorldToVehicle; varying vec3 vVehiclePos;')
      .replace('#include <project_vertex>', `#include <project_vertex>
vVehiclePos = (uWorldToVehicle * modelMatrix * vec4(transformed, 1.0)).xyz;`);
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', '#include <common>\nuniform vec3 uSkirt; varying vec3 vVehiclePos;')
      .replace('#include <aomap_fragment>', `#include <aomap_fragment>
{
  float radius = length(vVehiclePos.xz);
  // Inside the skirt: within the skin radius, or the inner side of the skin itself.
  float inside = gl_FrontFacing ? 1.0 - smoothstep(uSkirt.x - 0.1, uSkirt.x, radius) : 1.0;
  inside *= 1.0 - smoothstep(uSkirt.y + 1.0, uSkirt.y + 2.5, vVehiclePos.y);
  float depth = smoothstep(-0.5, uSkirt.y, vVehiclePos.y);
  float visibility = mix(1.0, mix(1.0, uSkirt.z, depth), inside);
  reflectedLight.indirectDiffuse *= visibility;
  reflectedLight.indirectSpecular *= visibility;
}`);
  });
}

// Flat ground uses the cheap Lambert material: several ground layers overlap, so their cost counts. A
// level surface receives the same skylight everywhere, which this adds as one constant.
export function addSkyFill(material) {
  return patchMaterial(material, 'skyfill', (shader) => {
    shader.uniforms.uSkyFill = {
      value: new THREE.Color().setRGB(...VISUAL.groundSkyFill, THREE.LinearSRGBColorSpace),
    };
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', '#include <common>\nuniform vec3 uSkyFill;')
      .replace('#include <aomap_fragment>', `#include <aomap_fragment>
reflectedLight.indirectDiffuse += diffuseColor.rgb * uSkyFill;`);
  });
}

// The shared detail texture (groundDetail.js), built on first use.
let detail = null;
function detailTexture() {
  if (detail) return detail;
  const sun = sunDirectionThree(VISUAL.sunAzimuthDeg, VISUAL.sunElevationDeg, [0, 0, 0]);
  const flat = Math.hypot(sun[0], sun[2]) || 1;
  const built = groundDetail(sun[0] / flat, sun[2] / flat); // texture u, v are world x, z
  const texture = new THREE.DataTexture(built.data, built.size, built.size, THREE.RGBAFormat, THREE.UnsignedByteType);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.magFilter = THREE.LinearFilter;
  texture.minFilter = THREE.LinearMipmapLinearFilter;
  texture.generateMipmaps = true;
  texture.anisotropy = VISUAL.groundDetailAnisotropy; // three.js limits it to what the GPU offers
  texture.needsUpdate = true;
  detail = { texture, scrubMean: built.scrubMean };
  return detail;
}

// Fine ground detail in world coordinates, so ground near a low camera is not a smooth blur of the aerial
// imagery: grain, stones lit from the sun's side and, with `scrub` above 0, darker patches of low
// vegetation where the ground below them is soil (not pale concrete or road). Two scales of one texture,
// the larger one turned so the repeat does not show. Both average to no change, so distant ground keeps
// the imagery's colour. Visual only, repeatable.
export function addGroundGrain(material, strength, scrub = 0) {
  const map = detailTexture();
  const own = { uGrain: { value: strength }, uScrub: { value: scrub } };
  return patchMaterial(material, 'grain', (shader) => {
    Object.assign(shader.uniforms, own, {
      uDetail: { value: map.texture }, uScrubMean: { value: map.scrubMean },
    });
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying vec2 vGroundXZ;')
      .replace('#include <project_vertex>', `#include <project_vertex>
vGroundXZ = (modelMatrix * vec4(transformed, 1.0)).xz;`);
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', `#include <common>
uniform sampler2D uDetail; uniform float uGrain; uniform float uScrub; uniform float uScrubMean;
varying vec2 vGroundXZ;`)
      .replace('#include <color_fragment>', `#include <color_fragment>
{
  vec4 near = texture2D(uDetail, vGroundXZ / ${VISUAL.groundDetailTile.toFixed(1)});
  vec4 wide = texture2D(uDetail, mat2(0.80, 0.60, -0.60, 0.80) * vGroundXZ / ${VISUAL.groundPatchTile.toFixed(1)} + vec2(0.37, 0.61));
  vec3 bare = diffuseColor.rgb;
  float grain = (near.r - 0.5) + (near.b - 0.5) + 0.5 * (near.a - 0.5)
              + 0.55 * (wide.r - 0.5) + 0.8 * (wide.a - 0.5);
  diffuseColor.rgb *= max(0.0, 1.0 + uGrain * 1.5 * grain);
  // Scrub grows on soil, most where the imagery is already green, and not on pale concrete or road.
  float green = clamp(0.4 + 14.0 * (bare.g - 0.5 * (bare.r + bare.b)), 0.0, 1.0);
  float soil = 1.0 - smoothstep(0.22, 0.4, dot(bare, vec3(0.2126, 0.7152, 0.0722)));
  float patches = (near.g - uScrubMean) + 0.6 * (wide.g - uScrubMean);
  diffuseColor.rgb *= max(vec3(0.0), 1.0 - uScrub * soil * (0.35 + 0.65 * green) * patches * vec3(1.0, 0.8, 1.1));
}`);
  });
}
