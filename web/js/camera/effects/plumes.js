// One Raptor exhaust plume for three.js. The look and its limits are described in plumeShaders.js, the
// numbers in plumeShape.js. Not simulated and so not drawn: dust, smoke, deluge, condensation, and any
// light the plume casts on other objects.
//
// The group origin is the nozzle exit centre and the exhaust runs along local -Y. Do not scale the
// group or its parents (a rigid transform only). Each plume is one draw call, two near the ground.
// Pass the capture time of the frame as `time` so a frozen feed stays still.
import * as THREE from 'three';
import {
  PLUME_MODEL, clamp, createShape, plumeShape, createImpingement, groundImpingement, createBound, boundVolume,
} from './plumeShape.js';
import { flicker, scrollPhase, noiseVolume, plumeSeed } from './seeding.js';
import { JET_VERTEX, JET_FRAGMENT, WALL_VERTEX, WALL_FRAGMENT, MARCH_LIMIT } from './plumeShaders.js';

const NOISE_SIZE = 32;
const SEGMENTS = 24;
const CIRCUMSCRIBE = 1 / Math.cos(Math.PI / SEGMENTS); // the polygon must enclose the round volume

// Geometry and noise are shared by every plume and freed with the last one.
let shared = null, users = 0;

function acquireShared() {
  if (!shared) {
    const noise = new THREE.Data3DTexture(noiseVolume(NOISE_SIZE, 1234), NOISE_SIZE, NOISE_SIZE, NOISE_SIZE);
    noise.format = THREE.RedFormat;
    noise.type = THREE.UnsignedByteType;
    noise.minFilter = noise.magFilter = THREE.LinearFilter;
    noise.wrapS = noise.wrapT = noise.wrapR = THREE.RepeatWrapping;
    noise.unpackAlignment = 1;
    noise.needsUpdate = true;
    const jet = new THREE.CylinderGeometry(CIRCUMSCRIBE, CIRCUMSCRIBE, 1, SEGMENTS, 1, false);
    jet.translate(0, -0.5, 0);
    jet.computeBoundingSphere();
    const wall = new THREE.CylinderGeometry(CIRCUMSCRIBE, CIRCUMSCRIBE, 1, SEGMENTS, 1, false);
    wall.translate(0, 0.5, 0);
    // The vertex shader tilts the disk onto the ground plane, so cull with a sphere around any tilt.
    wall.boundingSphere = new THREE.Sphere(new THREE.Vector3(), 1.6);
    shared = { noise, jet, wall };
  }
  users++;
  return shared;
}

function releaseShared() {
  if (--users > 0 || !shared) return;
  shared.noise.dispose();
  shared.jet.dispose();
  shared.wall.dispose();
  shared = null;
}

function makeMaterial(vertexShader, fragmentShader, uniforms) {
  return new THREE.ShaderMaterial({
    vertexShader, fragmentShader, uniforms,
    transparent: true, depthWrite: false, depthTest: true, fog: false,
    side: THREE.DoubleSide, forceSinglePass: true,
    blending: THREE.CustomBlending, blendEquation: THREE.AddEquation,
    blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor,
  });
}

// seed (optional integer, such as the engine index) sets this plume's turbulence and flicker. Give one
// when the mount cannot tell the plumes apart (every group at the same place in its own parent). Without
// it they come from the group's x and z in its parent.
export function createPlume({ exitRadius, vacuum = false, seed }) {
  const res = acquireShared();
  const own = Number.isInteger(seed) ? plumeSeed(seed) : null;
  const shape = createShape();
  const hit = createImpingement();
  const bound = createBound();

  const common = {
    uNoise: { value: res.noise }, uExitRadius: { value: exitRadius }, uMaxSteps: { value: MARCH_LIMIT },
    uPixelAngle: { value: 0.001 }, uInside: { value: 0 }, uFlicker: { value: 0 },
    uScrollA: { value: 0 }, uScrollB: { value: 0 }, uNoiseOffset: { value: new THREE.Vector2() },
    uGround: { value: new THREE.Vector4(0, 1, 0, 0) }, uImpact: { value: 0 }, uImpactRadius: { value: 1 },
    uIntensity: { value: 0 }, uAfterburn: { value: 0 },
  };
  // The two materials have their own camera uniforms and share the rest by reference.
  const jetUniforms = {
    ...common,
    uInside: { value: 0 },
    uLength: { value: 1 }, uBoundTop: { value: 1 }, uBoundEnd: { value: 1 }, uBoundMax: { value: 1 },
    uCamLocal: { value: new THREE.Vector3() },
    uNearRadius: { value: exitRadius }, uFarRadius: { value: exitRadius }, uExpansionTan: { value: 0 },
    uShearSpread: { value: PLUME_MODEL.shearSpread }, uCellLength: { value: 1 }, uDiamond: { value: 0 },
    uPlumeLength: { value: 1 }, uVacuum: { value: 0 },
  };
  const wallUniforms = {
    ...common,
    uInside: { value: 0 },
    uSpreadRadius: { value: 1 }, uWallHeight: { value: 1 }, uCamRel: { value: new THREE.Vector3() },
  };

  const jetMaterial = makeMaterial(JET_VERTEX, JET_FRAGMENT, jetUniforms);
  const wallMaterial = makeMaterial(WALL_VERTEX, WALL_FRAGMENT, wallUniforms);
  const object = new THREE.Group();
  object.name = 'plume';
  object.visible = false;
  const jet = new THREE.Mesh(res.jet, jetMaterial);
  const wall = new THREE.Mesh(res.wall, wallMaterial);
  wall.visible = false;
  object.add(jet, wall);

  let groundDistance = Infinity;

  // Scratch for onBeforeRender (no allocation per frame).
  const inverse = new THREE.Matrix4();
  const camLocal = new THREE.Vector3();
  const normal = new THREE.Vector3();
  const viewport = new THREE.Vector4();

  // Uniforms that depend on the camera and on where the group is now; runs once per camera draw.
  function prepareCamera(renderer, camera, material, uniforms) {
    inverse.copy(object.matrixWorld).invert();
    camLocal.setFromMatrixPosition(camera.matrixWorld).applyMatrix4(inverse);
    renderer.getCurrentViewport(viewport);
    const pixelAngle = camera.isPerspectiveCamera
      ? 2 * Math.tan(camera.fov * Math.PI / 360) / (camera.zoom * Math.max(1, viewport.w))
      : 0.001;
    uniforms.uPixelAngle.value = pixelAngle;
    const distance = Math.max(camLocal.length(), exitRadius);
    const exitPixels = exitRadius / (distance * pixelAngle);
    uniforms.uMaxSteps.value = clamp(Math.round(16 + 2 * exitPixels), 16, MARCH_LIMIT);

    // Ground plane: horizontal in the world, through the point `groundDistance` down the plume axis.
    normal.set(0, 1, 0).transformDirection(inverse);
    // A plume pointing level or upward has no sensible axis distance: fall back to a square-on plane.
    if (normal.y < 0.2) normal.set(0, 1, 0);
    const reach = Number.isFinite(groundDistance) ? groundDistance : 1e6;
    common.uGround.value.set(normal.x, normal.y, normal.z, normal.y * reach);
    material.uniformsNeedUpdate = true;
  }

  jet.onBeforeRender = (renderer, scene, camera) => {
    prepareCamera(renderer, camera, jetMaterial, jetUniforms);
    jetUniforms.uCamLocal.value.copy(camLocal);
    const s = -camLocal.y, len = jetUniforms.uLength.value, margin = 0.3 + 2 * camera.near;
    const radius = jetUniforms.uBoundTop.value
      + (jetUniforms.uBoundEnd.value - jetUniforms.uBoundTop.value) * clamp(s / len, 0, 1);
    const inside = s > -margin && s < len + margin && Math.hypot(camLocal.x, camLocal.z) < radius * CIRCUMSCRIBE + margin;
    jetUniforms.uInside.value = inside ? 1 : 0;
  };

  wall.onBeforeRender = (renderer, scene, camera) => {
    prepareCamera(renderer, camera, wallMaterial, wallUniforms);
    const rel = wallUniforms.uCamRel.value;
    rel.set(camLocal.x, camLocal.y + groundDistance, camLocal.z);
    const g = common.uGround.value;
    const height = rel.x * g.x + rel.y * g.y + rel.z * g.z;
    const radial = Math.sqrt(Math.max(0, rel.lengthSq() - height * height));
    const margin = 0.3 + 2 * camera.near;
    const inside = height > -margin && height < wallUniforms.uWallHeight.value + margin
      && radial < wallUniforms.uSpreadRadius.value * CIRCUMSCRIBE + margin;
    wallUniforms.uInside.value = inside ? 1 : 0;
  };

  // throttle: actual fraction of rated flow. time: [s] frame capture time. ambientPressureRatio:
  // ambient / sea level. groundDistance: [m] down the axis to the ground, Infinity or omitted if none.
  function update({ throttle, running, time = 0, ambientPressureRatio = 1, groundDistance: ground = Infinity }) {
    const on = !!running && throttle > 0.001;
    object.visible = on;
    if (!on) return;
    plumeShape(shape, exitRadius, vacuum, throttle, ambientPressureRatio);
    groundDistance = Number.isFinite(ground) ? Math.max(ground, 0.05) : Infinity;
    groundImpingement(hit, shape, groundDistance);

    jetUniforms.uNearRadius.value = shape.nearRadius;
    jetUniforms.uFarRadius.value = shape.farRadius;
    jetUniforms.uExpansionTan.value = shape.expansionTan;
    jetUniforms.uCellLength.value = shape.cellLength;
    jetUniforms.uDiamond.value = shape.diamondStrength;
    jetUniforms.uPlumeLength.value = shape.length;
    jetUniforms.uVacuum.value = shape.vacuumness;
    common.uIntensity.value = shape.intensity;
    common.uAfterburn.value = shape.afterburn;
    common.uImpact.value = hit.strength;
    common.uImpactRadius.value = hit.strength > 0 ? hit.impactRadius : 1;

    boundVolume(bound, shape, hit, groundDistance);
    jetUniforms.uLength.value = bound.length;
    jetUniforms.uBoundTop.value = bound.topRadius;
    jetUniforms.uBoundEnd.value = bound.endRadius;
    const boundMax = Math.max(bound.topRadius, bound.endRadius);
    jetUniforms.uBoundMax.value = boundMax;
    jet.scale.set(boundMax, bound.length, boundMax);

    // Turbulence and flicker come from the frame time and the seed (or mount position), so neighbours differ.
    const px = object.position.x, pz = object.position.z;
    const salt = own ? own.salt : Math.round(px * 100) * 73856093 ^ Math.round(pz * 100) * 19349663;
    common.uFlicker.value = flicker(time, 23, salt);
    common.uScrollA.value = scrollPhase(time, 7.31, 1);
    common.uScrollB.value = scrollPhase(time, 13.77, 1);
    if (own) common.uNoiseOffset.value.set(own.offsetU, own.offsetV);
    else common.uNoiseOffset.value.set((px * 0.137) % 1, (pz * 0.173) % 1);

    wall.visible = hit.strength > 0.02;
    if (wall.visible) {
      wallUniforms.uSpreadRadius.value = hit.spreadRadius;
      wallUniforms.uWallHeight.value = hit.height;
      wall.position.set(0, -groundDistance, 0);
      wall.scale.setScalar(hit.spreadRadius);
    }
  }

  let disposed = false;
  function dispose() {
    if (disposed) return;
    disposed = true;
    object.removeFromParent();
    jetMaterial.dispose();
    wallMaterial.dispose();
    releaseShared();
  }

  return { object, update, dispose };
}
