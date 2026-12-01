// Vehicle visual, not the physics shape: a Ship-sized cylinder (fallback) until useModel() swaps in the GLB.
// Draws six engines (3 SL, 3 RVac, engineLayout.js) from the ACTUAL per-engine actuator positions
// in the snapshot (throttle, gimbal, running), never commanded ones. The four flaps turn by the
// snapshot's ACTUAL fold angles (modelRig.js names each hinge axis and rest angle).
import * as THREE from 'three';
import { VISUAL } from './visualParams.js';
import { ENGINE_COUNT, isSeaLevel, enginePositionBody } from './engineLayout.js';
import {
  engineNodeName, plumeNodeName, missingShipNodes, SHIP_FLAPS, FLAP_COUNT, flapNodeQuat,
} from './modelRig.js';
import { enuToThree, bodyQuatToThree, bodyDirToThreeLocal, exhaustDirBody } from './frames.js';
import { addHaze, addSkirtOcclusion } from './materialPatches.js';
import { ambientPressureRatio, groundDistanceAlongAxis, runningThrust, plumeLightLocalHeight } from './sceneMath.js';
import { PLUME_LIGHT } from './camera/effects/plumeLightModel.js';

// Marks every mesh under `object` as casting and receiving sun shadows and hazes its material.
// skirt: uniforms of the aft skirt skylight occlusion (standard materials only). Meshes with vertex
// colours (the model's bay_* nodes) already carry baked ambient occlusion and are not darkened again.
function litMeshes(object, skirt) {
  object.traverse((o) => {
    if (!o.isMesh) return;
    o.castShadow = true;
    o.receiveShadow = true;
    if (skirt && o.material.isMeshStandardMaterial && !o.geometry.attributes.color) {
      addSkirtOcclusion(o.material, skirt);
    }
    addHaze(o.material);
  });
}

const standard = (color, roughness, metalness) => new THREE.MeshStandardMaterial({ color, roughness, metalness });

// options.createPlume: optional plume factory createPlume({exitRadius, vacuum, seed}) returning
//   {object, update({throttle, running, time, ambientPressureRatio, groundDistance})}; the object's origin
//   is the nozzle exit and its exhaust runs along local -Y. seed is the engine index. Without it the
//   plumes are plain cones.
// options.pinsWithModel: draw the sim's catch pins even when the GLB Ship is shown.
export function createVehicleView(options = {}) {
  const R = VISUAL.shipDiameter / 2;
  const H = VISUAL.shipHeight;
  const root = new THREE.Group(); // origin = cylinder base on the centerline
  // Everything drawn hangs below `visual`; hide() hides that and never `root`. The plume light sits on
  // `root` and must stay visible: three.js recompiles every lit material when the light count changes.
  const visual = new THREE.Group();
  visual.visible = false;
  root.add(visual);

  const body = new THREE.Mesh(
    new THREE.CylinderGeometry(R, R, H, 32),
    standard(0xc8ccd0, 0.45, 0.6));
  body.position.y = H / 2;
  visual.add(body);

  // Dark stripe so roll is visible.
  const stripe = new THREE.Mesh(
    new THREE.BoxGeometry(1.2, H * 0.9, 0.2),
    standard(0x202428, 0.7, 0.1));
  stripe.position.set(0, H / 2, R + 0.05);
  visual.add(stripe);

  // Flaps: { node, rest } per flap in stream order; node turns about its origin (the hinge).
  // Fallback plates are built extended (rest 0) with the hinge on the cylinder at body +/- y.
  const flapMat = standard(0x202428, 0.7, 0.1);
  const flaps = [];
  const hinge = [0, 0, 0];
  for (let i = 0; i < FLAP_COUNT; i++) {
    const pair = i >> 1; // 0 forward, 1 aft
    const side = SHIP_FLAPS[i].side;
    const span = VISUAL.fallbackFlapSpan[pair];
    const geo = new THREE.BoxGeometry(VISUAL.fallbackFlapThickness, VISUAL.fallbackFlapChord[pair], span);
    bodyDirToThreeLocal(0, side * span / 2, 0, hinge);
    geo.translate(hinge[0], hinge[1], hinge[2]);
    const node = new THREE.Group();
    bodyDirToThreeLocal(0, side * R, VISUAL.fallbackFlapCenterHeight[pair], hinge);
    node.position.set(hinge[0], hinge[1], hinge[2]);
    node.add(new THREE.Mesh(geo, flapMat));
    visual.add(node);
    flaps.push({ node, rest: 0 });
  }

  // Six engines: 0..2 sea-level (gimbaled), 3..5 Raptor Vacuum (fixed). Layout from engineLayout.js.
  // Geometries and materials are shared or built once; apply() only sets transforms and opacities.
  const nozzleMat = standard(0x555b60, 0.45, 0.7);
  const rvacNozzleMat = standard(0x2a2e32, 0.55, 0.5); // dark: never fired in the hop
  const mountMat = standard(0x30363b, 0.6, 0.5);
  const slNozzleGeo = new THREE.CylinderGeometry(0.3, VISUAL.nozzleExitRadiusSl, 0.9, 24);
  slNozzleGeo.translate(0, -0.4, 0);
  const rvacNozzleGeo = new THREE.CylinderGeometry(0.45, VISUAL.nozzleExitRadiusRvac, 1.5, 24);
  rvacNozzleGeo.translate(0, -0.7, 0);
  const slMountGeo = new THREE.TorusGeometry(VISUAL.nozzleExitRadiusSl + 0.07, 0.1, 8, 24);
  slMountGeo.rotateX(Math.PI / 2);
  slMountGeo.translate(0, -0.05, 0);
  const rvacMountGeo = new THREE.TorusGeometry(VISUAL.nozzleExitRadiusRvac + 0.07, 0.12, 8, 24);
  rvacMountGeo.rotateX(Math.PI / 2);
  rvacMountGeo.translate(0, -0.05, 0);

  // Plume: unit-radius cone spanning y 0..-1, wide end at the engine; scaled per engine.
  const coneGeo = new THREE.ConeGeometry(1, 1, 24, 1, true);
  coneGeo.rotateX(Math.PI);
  coneGeo.translate(0, -0.5, 0);
  const innerGeo = new THREE.ConeGeometry(0.5, 0.7, 24, 1, true);
  innerGeo.rotateX(Math.PI);
  innerGeo.translate(0, -0.35, 0);
  const plumeMat = (color) => new THREE.MeshBasicMaterial({
    color, transparent: true, depthWrite: false, blending: THREE.AdditiveBlending, side: THREE.DoubleSide,
    toneMapped: false }); // style colours, meant to be seen as written

  const engines = [];
  const pos = [0, 0, 0], loc = [0, 0, 0];
  for (let i = 0; i < ENGINE_COUNT; i++) {
    const sl = isSeaLevel(i);
    enginePositionBody(i, pos);
    bodyDirToThreeLocal(pos[0], pos[1], pos[2], loc); // a position on the base plane maps like a direction
    // The mount ring is fixed to the hull; the pivot (nozzle and plume) rotates with the gimbal.
    const mount = new THREE.Mesh(sl ? slMountGeo : rvacMountGeo, mountMat);
    mount.position.set(loc[0], loc[1], loc[2]);
    visual.add(mount);
    const nozzle = new THREE.Mesh(sl ? slNozzleGeo : rvacNozzleGeo, sl ? nozzleMat : rvacNozzleMat);
    const pivot = new THREE.Group();
    pivot.position.set(loc[0], loc[1], loc[2]);
    pivot.add(nozzle);
    // Either the injected plume (origin at the nozzle exit) or the fallback cones (origin at the engine).
    let plume = null, outerMat = null, innerMat = null, fx = null;
    const exitY = sl ? -0.85 : -1.45; // [m] procedural nozzle exit below its pivot
    if (options.createPlume) {
      fx = options.createPlume({
        exitRadius: sl ? VISUAL.nozzleExitRadiusSl : VISUAL.nozzleExitRadiusRvac, vacuum: !sl, seed: i });
      fx.object.position.set(0, exitY, 0);
      pivot.add(fx.object);
    } else {
      plume = new THREE.Group();
      outerMat = plumeMat(0xffb060);
      innerMat = plumeMat(0xfff0c0);
      plume.add(new THREE.Mesh(coneGeo, outerMat), new THREE.Mesh(innerGeo, innerMat));
      plume.visible = false;
      pivot.add(plume);
    }
    visual.add(pivot);
    engines.push({ pivot, plume, fx, exitY, nozzle, mount, outerMat, innerMat,
      radius: sl ? VISUAL.plumeRadiusSl : VISUAL.plumeRadiusRvac });
  }

  // Shadows and haze for the hull and engines; the plumes (additive, unlit) take neither.
  for (const o of [body, stripe, ...flaps.map((f) => f.node), ...engines.flatMap((e) => [e.nozzle, e.mount])]) {
    litMeshes(o, null);
  }

  // The outside view's plume light: one light for all the running plumes, lighting the pad, the tower and
  // the inside of the skirt. It casts no shadow; surfaces facing away from it stay dark, which keeps the
  // outer skin unlit. usePlumeLight() replaces it, so the scene is never lit twice.
  const plumeLight = new THREE.PointLight(VISUAL.plumeLightColor, 0, VISUAL.plumeLightRange, 2);
  root.add(plumeLight);
  let lightFactory = null, effectLight = null;
  const lightInput = { throttles: null, running: null, time: 0, ambientPressureRatio: 1, groundDistance: Infinity };
  const lightExit = new THREE.Vector3(), lightAxis = new THREE.Vector3();
  const skirtUniforms = { uWorldToVehicle: { value: new THREE.Matrix4() } };

  // Catch pins: cylinders along body +/- y (pin 0 at +y, pin 1 at -y) at pinHeight above the base,
  // pinOffset from the axis. Built once from hello.tower (setTower); static, no per-frame work.
  const pinMat = addHaze(standard(0xd8a020, 0.5, 0.4));
  let pinGroup = null, pinGeo = null, modelShown = false, effectLightExitHeight = 0;
  // The effects plume light (camera/effects/plumeLight.js) places its sources relative to the nozzle exit
  // plane, which the procedural Ship has at its base.
  function mountEffectLight() {
    if (effectLight) effectLight.dispose();
    effectLight = lightFactory(modelShown ? {} : { exitHeight: 0 });
    effectLightExitHeight = modelShown ? PLUME_LIGHT.exitHeight : 0;
    root.add(effectLight.object);
  }

  // Replaces the built-in plume light by createPlumeLight(options) of the effects, once per vehicle (later
  // calls do nothing). Call it before the first render: it changes the scene's set of lights.
  function usePlumeLight(createPlumeLight) {
    if (lightFactory) return;
    lightFactory = createPlumeLight;
    plumeLight.removeFromParent();
    plumeLight.dispose();
    mountEffectLight();
  }

  function setTower(tower) {
    if (pinGroup) { visual.remove(pinGroup); pinGeo.dispose(); pinGroup = null; }
    if (!tower) return;
    const len = Math.max(0.6, tower.pinOffset - R); // outboard of the hull, [m]
    pinGeo = new THREE.CylinderGeometry(VISUAL.pinRadius, VISUAL.pinRadius, len, 12);
    pinGroup = new THREE.Group();
    pinGroup.visible = options.pinsWithModel || !modelShown;
    const c = [0, 0, 0];
    for (const side of [1, -1]) {
      const m = new THREE.Mesh(pinGeo, pinMat);
      bodyDirToThreeLocal(0, side * (tower.pinOffset - len / 2), 0, c); // body +/- y: pin centre
      m.position.set(c[0], tower.pinHeight, c[2]);
      bodyDirToThreeLocal(0, side, 0, c); // cylinder axis (+Y) turned onto the pin direction
      m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(c[0], c[1], c[2]));
      m.castShadow = m.receiveShadow = true;
      pinGroup.add(m);
    }
    visual.add(pinGroup);
  }

  // Replaces the procedural hull and nozzles with the GLB Ship (nodes per modelRig.js). Each engine's mesh
  // moves into its gimbal pivot, which goes to the model's pivot, and the plume drops to the nozzle exit.
  // Gimbal angles still come from the stream in apply(). The model has its own flush catch fittings, so the
  // drawn pin cylinders (the sim's catch points, hypothetical) are hidden unless pinsWithModel is set.
  function useModel(model) {
    const missing = missingShipNodes((name) => !!model.getObjectByName(name));
    if (missing.length) throw new Error('ship model is missing nodes: ' + missing.join(', '));
    const parts = [];
    for (let i = 0; i < ENGINE_COUNT; i++) {
      parts.push({ node: model.getObjectByName(engineNodeName(i)), exit: model.getObjectByName(plumeNodeName(i)) });
    }
    for (let i = 0; i < ENGINE_COUNT; i++) {
      const e = engines[i];
      const { node, exit } = parts[i];
      e.pivot.position.copy(node.position);
      e.exitY = exit.position.y;
      (e.fx ? e.fx.object : e.plume).position.set(0, e.fx ? e.exitY : 0, 0);
      if (e.plume) e.plume.position.set(0, e.exitY, 0);
      node.position.set(0, 0, 0);
      e.pivot.remove(e.nozzle);
      e.pivot.add(node);
      visual.remove(e.mount);
    }
    const flapNodes = SHIP_FLAPS.map((f) => model.getObjectByName(f.node));
    for (let i = 0; i < FLAP_COUNT; i++) {
      visual.remove(flaps[i].node);
      flaps[i].node = flapNodes[i]; // stays in the model; its origin is the hinge pivot
      flaps[i].rest = SHIP_FLAPS[i].restAngle;
    }
    visual.remove(body, stripe);
    modelShown = true;
    if (pinGroup) pinGroup.visible = !!options.pinsWithModel;
    litMeshes(model, skirtUniforms); // before the model's nodes are re-parented below root
    for (const { node } of parts) litMeshes(node, skirtUniforms); // moved out of the model above
    visual.add(model);
    // The same kinds and number of lights as before, so no material recompiles.
    if (lightFactory) mountEffectLight();
  }

  const p3 = [0, 0, 0], q4 = [0, 0, 0, 0], eb = [0, 0, 0], dl = [0, 0, 0];
  const dir = new THREE.Vector3();
  const down = new THREE.Vector3(0, -1, 0);
  const exit = new THREE.Vector3(), axis = new THREE.Vector3();

  // Feeds an injected plume. Everything comes from the sample, never from the browser clock.
  function updatePlume(e, throttle, running, time) {
    exit.set(0, e.exitY, 0).applyQuaternion(e.pivot.quaternion).add(e.pivot.position)
      .applyQuaternion(root.quaternion).add(root.position); // nozzle exit in the world (three Y is up)
    axis.set(0, -1, 0).applyQuaternion(e.pivot.quaternion).applyQuaternion(root.quaternion);
    e.fx.update({
      throttle, running, time,
      ambientPressureRatio: ambientPressureRatio(exit.y + VISUAL.siteAltitude),
      groundDistance: groundDistanceAlongAxis(exit.y, -axis.y),
    });
  }

  // The effects light, from this sample alone: where the exit plane is, which way the plume points and
  // how far it is to the ground along it.
  function updateEffectLight(s) {
    lightExit.set(0, effectLightExitHeight, 0).applyQuaternion(root.quaternion).add(root.position);
    lightAxis.set(0, -1, 0).applyQuaternion(root.quaternion);
    lightInput.throttles = s.engineThrottle;
    lightInput.running = s.engineRun;
    lightInput.time = s.time ?? s.simTime ?? 0;
    lightInput.ambientPressureRatio = ambientPressureRatio(lightExit.y + VISUAL.siteAltitude);
    lightInput.groundDistance = groundDistanceAlongAxis(lightExit.y, -lightAxis.y);
    effectLight.update(lightInput);
  }

  function apply(s) {
    visual.visible = true;
    enuToThree(s.pos[0], s.pos[1], s.pos[2], p3);
    root.position.set(p3[0], p3[1], p3[2]);
    bodyQuatToThree(s.quat[0], s.quat[1], s.quat[2], s.quat[3], q4);
    root.quaternion.set(q4[0], q4[1], q4[2], q4[3]);

    for (let i = 0; i < FLAP_COUNT; i++) {
      flapNodeQuat(i, s.flapAngle[i], flaps[i].rest, q4);
      flaps[i].node.quaternion.set(q4[0], q4[1], q4[2], q4[3]);
    }

    for (let i = 0; i < ENGINE_COUNT; i++) {
      const e = engines[i];
      if (isSeaLevel(i)) {
        // Actual per-engine gimbal angles; the plume rides in the pivot so it follows the nozzle.
        exhaustDirBody(s.engineGimbalPitch[i], s.engineGimbalYaw[i], eb);
        bodyDirToThreeLocal(eb[0], eb[1], eb[2], dl);
        dir.set(dl[0], dl[1], dl[2]).normalize();
        e.pivot.quaternion.setFromUnitVectors(down, dir);
      }
      const thr = s.engineThrottle[i];
      const on = s.engineRun[i] && thr > 0.001;
      if (e.fx) { updatePlume(e, thr, s.engineRun[i], s.time ?? s.simTime ?? 0); continue; }
      e.plume.visible = on;
      if (!on) continue;
      const t = Math.min(1, thr);
      e.plume.scale.set(e.radius, VISUAL.plumeMaxLength * (0.2 + 0.8 * t), e.radius);
      const op = VISUAL.plumeMinOpacity + (VISUAL.plumeMaxOpacity - VISUAL.plumeMinOpacity) * t;
      e.outerMat.opacity = op * 0.6;
      e.innerMat.opacity = op;
    }
    if (effectLight) {
      updateEffectLight(s);
    } else {
      plumeLight.intensity = VISUAL.plumeLightPerEngine * runningThrust(s.engineThrottle, s.engineRun);
      plumeLight.position.y = plumeLightLocalHeight(s.pos[2], VISUAL.plumeLightBelow, VISUAL.plumeLightClearance);
    }
    root.updateMatrixWorld();
    skirtUniforms.uWorldToVehicle.value.copy(root.matrixWorld).invert();
  }

  const dark = { throttles: [], running: 0, time: 0 };
  function hide() {
    visual.visible = false;
    if (effectLight) effectLight.update(dark);
    else plumeLight.intensity = 0;
  }
  return { root, apply, hide, setTower, useModel, usePlumeLight };
}
