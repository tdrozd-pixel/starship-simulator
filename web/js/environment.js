// Image-based lighting for the metal vehicle: a procedural sky and ground, prefiltered once at startup.
// Without something to reflect, a metallic material renders flat and dark. Visual only.
import * as THREE from 'three';
import { VISUAL } from './visualParams.js';

const VERTEX = `
varying vec3 vDir;
void main() { vDir = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }`;

// Three's Y is up. Bright horizon, blue zenith, dull ground, and a sun disc matching the scene's light.
const FRAGMENT = `
uniform vec3 zenith; uniform vec3 horizon; uniform vec3 ground; uniform vec3 sunDir;
varying vec3 vDir;
void main() {
  vec3 d = normalize(vDir);
  vec3 sky = mix(horizon, zenith, pow(clamp(d.y, 0.0, 1.0), 0.55));
  vec3 floorColor = mix(horizon * 0.55, ground, clamp(-d.y * 6.0, 0.0, 1.0));
  vec3 color = d.y >= 0.0 ? sky : floorColor;
  // Sharp features give the stainless skin something to show as reflections: a bright haze band on the
  // horizon, a dark tree line just under it, and uneven brightness around the compass (cloud banks).
  float azimuth = atan(d.z, d.x);
  float clouds = smoothstep(-0.2, 1.0, sin(azimuth * 2.0 + 1.3)); // broad only: fine detail reads as stripes
  color += vec3(0.5) * clouds * smoothstep(0.02, 0.12, d.y) * (1.0 - smoothstep(0.25, 0.6, d.y));
  color += vec3(0.8) * exp(-pow((d.y - 0.015) * 55.0, 2.0));
  color *= 1.0 - 0.45 * exp(-pow((d.y + 0.035) * 45.0, 2.0));
  float sun = max(dot(d, sunDir), 0.0);
  color += vec3(1.0, 0.95, 0.85) * (pow(sun, 600.0) * 12.0 + pow(sun, 12.0) * 0.25);
  gl_FragColor = vec4(color, 1.0);
}`;

export function applyEnvironment(renderer, scene) {
  const sky = new THREE.Scene();
  const geometry = new THREE.SphereGeometry(10, 64, 32);
  const material = new THREE.ShaderMaterial({
    side: THREE.BackSide,
    vertexShader: VERTEX,
    fragmentShader: FRAGMENT,
    uniforms: {
      zenith: { value: new THREE.Color(0x2a559a) },
      horizon: { value: new THREE.Color(0xdce8f2) },
      ground: { value: new THREE.Color(0x7a664c) }, // close to the scene's ground
      sunDir: { value: new THREE.Vector3(...VISUAL.sunDirection).normalize() },
    },
  });
  sky.add(new THREE.Mesh(geometry, material));
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(sky, 0.0).texture; // affects PBR materials only (the vehicle models)
  pmrem.dispose();
  geometry.dispose();
  material.dispose();
}
