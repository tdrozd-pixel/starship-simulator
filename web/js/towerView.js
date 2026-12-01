// Catch tower visual: a static lattice mast plus two truss arms that rotate about their hinges by the
// ACTUAL arm angles from the snapshot. All sizes that the sim collides with come from hello.tower: the
// mast stays inside its square footprint and height, and each arm inside its box (armLength by
// 2 * armHalfWidth by armThickness, top surface at railHeight). The truss members, the cradle pad size,
// the hinge hardware and the beam that carries the hinges are VISUAL ESTIMATES the sim knows nothing of.
// Built once from hello.tower; apply() only sets arm rotations (no allocation). Pure arm math lives in
// towerGeometry.js; frames via frames.js.
import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { enuToThree, enuHeadingToThreeYaw } from './frames.js';
import { hingePosition, armHeading, cradleDistance } from './towerGeometry.js';
import { addHaze } from './materialPatches.js';

const CRADLE_HALF_LENGTH = 1.5; // [m] estimate (TowerParams cradleHalfLength)
const CRADLE_HALF_WIDTH = 0.8; // [m] estimate (TowerParams cradleHalfWidth)
const LEG = 0.9; // [m] mast corner column width, visual estimate
const BRACE = 0.28; // [m] mast bracing width, visual estimate
const CHORD = 0.3; // [m] arm chord width, visual estimate
const WEB = 0.16; // [m] arm web member width, visual estimate
const DECK = 0.22; // [m] arm top plate thickness, visual estimate

const yAxis = new THREE.Vector3(0, 1, 0);

// Box geometry between two points (a square beam of side `width`).
function beam(parts, a, b, width) {
  const from = new THREE.Vector3(...a), to = new THREE.Vector3(...b);
  const d = to.clone().sub(from);
  const length = d.length();
  const g = new THREE.BoxGeometry(width, length, width);
  g.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(yAxis, d.divideScalar(length)));
  g.translate((from.x + to.x) / 2, (from.y + to.y) / 2, (from.z + to.z) / 2);
  parts.push(g);
}

function box(parts, sx, sy, sz, x, y, z) {
  const g = new THREE.BoxGeometry(sx, sy, sz);
  g.translate(x, y, z);
  parts.push(g);
}

// Square lattice mast, local origin at the ground centre.
function mastGeometry(t) {
  const parts = [];
  const h = t.mastHeight, c = t.mastHalfWidth - LEG / 2;
  const corners = [[-c, -c], [c, -c], [c, c], [-c, c]];
  for (const [x, z] of corners) box(parts, LEG, h, LEG, x, h / 2, z);
  const bays = Math.max(1, Math.round(h / (1.35 * t.mastHalfWidth)));
  const bay = h / bays;
  for (let i = 0; i <= bays; i++) {
    const y = Math.min(h - BRACE / 2, Math.max(BRACE / 2, i * bay));
    for (let k = 0; k < 4; k++) {
      const [x0, z0] = corners[k], [x1, z1] = corners[(k + 1) % 4];
      beam(parts, [x0, y, z0], [x1, y, z1], BRACE * 1.3);
      if (i === bays) continue;
      // Cross bracing of each face.
      beam(parts, [x0, i * bay, z0], [x1, (i + 1) * bay, z1], BRACE);
      beam(parts, [x1, i * bay, z1], [x0, (i + 1) * bay, z0], BRACE);
    }
  }
  box(parts, 2 * t.mastHalfWidth, 0.4, 2 * t.mastHalfWidth, 0, h - 0.2, 0); // top platform
  return mergeGeometries(parts);
}

// One arm: hinge at the local origin, extending along +X, top surface at railHeight.
function armGeometries(t) {
  const frame = [], deck = [];
  const L = t.armLength, top = t.railHeight, bottom = t.railHeight - t.armThickness;
  const w = t.armHalfWidth - CHORD / 2;
  const yTop = top - DECK - CHORD / 2, yBottom = bottom + CHORD / 2;
  for (const z of [-w, w]) {
    beam(frame, [CHORD / 2, yTop, z], [L - CHORD / 2, yTop, z], CHORD);
    beam(frame, [CHORD / 2, yBottom, z], [L - CHORD / 2, yBottom, z], CHORD);
  }
  const bays = Math.max(1, Math.round(L / 2));
  const bay = (L - CHORD) / bays;
  for (let i = 0; i <= bays; i++) {
    const x = CHORD / 2 + i * bay;
    for (const z of [-w, w]) beam(frame, [x, yBottom, z], [x, yTop, z], WEB);
    beam(frame, [x, yBottom, -w], [x, yBottom, w], WEB);
    if (i === bays) continue;
    const up = i % 2 === 0;
    for (const z of [-w, w]) beam(frame, [x, up ? yBottom : yTop, z], [x + bay, up ? yTop : yBottom, z], WEB);
    beam(frame, [x, yBottom, up ? -w : w], [x + bay, yBottom, up ? w : -w], WEB);
  }
  box(deck, L, DECK, 2 * t.armHalfWidth, L / 2, top - DECK / 2, 0);
  return { frame: mergeGeometries(frame), deck: mergeGeometries(deck) };
}

// Cradle pad marking flush with the rail top: a light plate with dark end bars and a centre line, so the
// pin's place on the pad can be read from the cameras above it.
function cradleGeometries(t) {
  const x = cradleDistance(t), y = t.railHeight + 0.006;
  const halfWidth = Math.min(CRADLE_HALF_WIDTH, t.armHalfWidth);
  const pad = [], marks = [];
  box(pad, 2 * CRADLE_HALF_LENGTH, 0.012, 2 * halfWidth, x, y, 0);
  for (const dx of [-CRADLE_HALF_LENGTH, CRADLE_HALF_LENGTH]) box(marks, 0.16, 0.016, 2 * halfWidth, x + dx, y, 0);
  box(marks, 0.08, 0.016, 2 * halfWidth, x, y, 0); // where a centred pin sits
  box(marks, 2 * CRADLE_HALF_LENGTH, 0.016, 0.05, x, y, 0);
  return { pad: mergeGeometries(pad), marks: mergeGeometries(marks) };
}

const material = (color, roughness, metalness) => addHaze(new THREE.MeshStandardMaterial({ color, roughness, metalness }));

function mesh(geometry, mat) {
  const m = new THREE.Mesh(geometry, mat);
  m.castShadow = true;
  m.receiveShadow = true;
  return m;
}

export function createTowerView() {
  const root = new THREE.Group();
  root.visible = false;
  const mastMat = material(0x7d838a, 0.62, 0.55);
  const armMat = material(0x4a4f55, 0.6, 0.55);
  const deckMat = material(0x8a4630, 0.72, 0.25);
  const padMat = material(0xc9c4b4, 0.8, 0.1);
  const markMat = material(0x17181a, 0.8, 0.1);
  let tower = null;
  let geos = [];
  const arms = [];

  function build(t) {
    for (const g of geos) g.dispose();
    geos = [];
    arms.length = 0;
    root.clear();
    tower = t;
    if (!t) { root.visible = false; return; }
    const p = [0, 0, 0];
    const mastGeo = mastGeometry(t);
    // The mast is square, so its ENU axes need no orientation.
    const mast = mesh(mastGeo, mastMat);
    enuToThree(t.position[0], t.position[1], 0, p);
    mast.position.set(p[0], p[1], p[2]);
    root.add(mast);

    const arm = armGeometries(t);
    const cradle = cradleGeometries(t);
    const pivotGeo = new THREE.CylinderGeometry(0.55, 0.55, t.armThickness + 0.5, 20);
    pivotGeo.translate(0, t.railHeight - t.armThickness / 2 - 0.25, 0);
    geos.push(mastGeo, arm.frame, arm.deck, cradle.pad, cradle.marks, pivotGeo);
    const h = [0, 0];
    for (let k = 0; k < 2; k++) {
      const g = new THREE.Group();
      hingePosition(t, k, h);
      enuToThree(h[0], h[1], 0, p);
      g.position.set(p[0], p[1], p[2]);
      g.add(mesh(arm.frame, armMat), mesh(arm.deck, deckMat), mesh(cradle.pad, padMat), mesh(cradle.marks, markMat));
      root.add(g);
      arms.push(g);
      // The hinge pin does not turn with the arm.
      const pivot = mesh(pivotGeo, mastMat);
      pivot.position.set(p[0], p[1], p[2]);
      root.add(pivot);
    }

    // Beam from hinge to hinge across the mast face, below the arms' top, with a strut to each mast corner.
    const norm = Math.hypot(t.approachDir[0], t.approachDir[1]);
    const a = [t.approachDir[0] / norm, t.approachDir[1] / norm], b = [-a[1], a[0]];
    const at = (along, lateral, height) => enuToThree(
      t.position[0] + along * a[0] + lateral * b[0],
      t.position[1] + along * a[1] + lateral * b[1], height, [0, 0, 0]);
    const carriage = [];
    const yBeam = t.railHeight - t.armThickness - 0.35;
    const along = Math.max(t.hingeSetback - 0.5, t.mastHalfWidth + 0.35);
    beam(carriage, at(along, -t.hingeHalfSpacing, yBeam), at(along, t.hingeHalfSpacing, yBeam), 0.7);
    for (const s of [-1, 1]) {
      beam(carriage, at(along, s * t.hingeHalfSpacing, yBeam),
        at(t.mastHalfWidth - LEG / 2, s * (t.mastHalfWidth - LEG / 2), yBeam - 5), 0.4);
      beam(carriage, at(along, s * t.hingeHalfSpacing, yBeam),
        at(t.hingeSetback, s * t.hingeHalfSpacing, t.railHeight - t.armThickness / 2), 0.55);
    }
    const carriageGeo = mergeGeometries(carriage);
    geos.push(carriageGeo);
    root.add(mesh(carriageGeo, mastMat));
    root.visible = true;
  }

  function apply(s) {
    if (!tower) return;
    for (let k = 0; k < 2; k++) {
      arms[k].rotation.y = enuHeadingToThreeYaw(armHeading(tower, k, s.armAngle[k]));
    }
  }

  return { root, build, apply };
}
