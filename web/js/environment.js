// Sky and image based lighting. One procedural clear sky is rendered once into a cube map for the
// background and prefiltered once for the light that every lit material receives (skylight from above,
// ground bounce from below, and something for the stainless skin to reflect). Visual only.
// No clouds: the sim has no weather that would produce them.
import * as THREE from 'three';
import { VISUAL } from './visualParams.js';
import { sunDirectionThree } from './sceneMath.js';

const VERTEX = `
varying vec3 vDir;
void main() { vDir = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`;

// Three's Y is up. `lowerMix` selects what lies below the horizon: 1 the sunlit ground (for the light the
// scene receives), 0 the horizon haze (for the background, where the ground geometry covers it and only
// the far clip gap shows).
const FRAGMENT = `
uniform vec3 zenith; uniform vec3 horizon; uniform vec3 ground; uniform vec3 sunDir;
uniform float lowerMix; uniform float discRadiance;
varying vec3 vDir;
void main() {
  vec3 d = normalize(vDir);
  float up = clamp(d.y, 0.0, 1.0);
  vec3 sky = mix(horizon, zenith, pow(up, 0.45));
  float sun = max(dot(d, sunDir), 0.0);
  // Aureole: forward scattering brightens the sky around the sun.
  sky += vec3(1.0, 0.92, 0.80) * (0.22 * pow(sun, 8.0) + 0.55 * pow(sun, 180.0));
  // The disc is about 0.27 deg in radius; its radiance is limited, since the direct sunlight is a separate light.
  sky += vec3(1.0, 0.96, 0.90) * discRadiance * smoothstep(0.999980, 0.999992, sun);
  vec3 below = horizon;
  if (d.y < 0.0) {
    float t = clamp(-d.y * 9.0, 0.0, 1.0);
    vec3 earth = mix(horizon * 0.62, ground, t);
    below = mix(horizon, earth, lowerMix * smoothstep(0.0, 0.03, -d.y));
  }
  gl_FragColor = vec4(d.y >= 0.0 ? sky : below, 1.0);
}`;

function linear(rgb) { return new THREE.Color().setRGB(rgb[0], rgb[1], rgb[2], THREE.LinearSRGBColorSpace); }

export function applyEnvironment(renderer, scene) {
  const sunDir = sunDirectionThree(VISUAL.sunAzimuthDeg, VISUAL.sunElevationDeg, [0, 0, 0]);
  const sky = new THREE.Scene();
  const geometry = new THREE.SphereGeometry(10, 64, 32);
  const material = new THREE.ShaderMaterial({
    side: THREE.BackSide,
    vertexShader: VERTEX,
    fragmentShader: FRAGMENT,
    uniforms: {
      zenith: { value: linear(VISUAL.skyZenith) },
      horizon: { value: linear(VISUAL.skyHorizon) },
      ground: { value: linear(VISUAL.groundBounce) },
      sunDir: { value: new THREE.Vector3(...sunDir) },
      lowerMix: { value: 1.0 },
      discRadiance: { value: 6.0 }, // kept low for the light probe: the sun's light comes from the sun lamp
    },
  });
  sky.add(new THREE.Mesh(geometry, material));
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(sky, 0.0).texture;
  pmrem.dispose();

  material.uniforms.lowerMix.value = 0.0;
  material.uniforms.discRadiance.value = 30.0;
  const cube = new THREE.WebGLCubeRenderTarget(1024, { type: THREE.HalfFloatType });
  const cubeCamera = new THREE.CubeCamera(1, 20, cube);
  cubeCamera.update(renderer, sky);
  scene.background = cube.texture;

  geometry.dispose();
  material.dispose();
}
