// Unit tests of the model binding (pure). Run: node web/tests/unit_model.js
import {
  engineNodeName, plumeNodeName, missingShipNodes, modelOptions, SHIP_FLAPS, FLAP_COUNT, flapNodeQuat,
} from '../js/modelRig.js';
import { bodyDirToThreeLocal } from '../js/frames.js';
import { ENGINE_COUNT, ENGINE_LABELS } from '../js/engineLayout.js';

let failed = 0;
function check(ok, name) { if (!ok) { failed++; console.log('FAIL ' + name); } }

const names = Array.from({ length: ENGINE_COUNT }, (_, i) => engineNodeName(i));
check(names.join() === 'engine_SL1,engine_SL2,engine_SL3,engine_RV1,engine_RV2,engine_RV3', 'engine node names');
check(names.every((n, i) => n === 'engine_' + ENGINE_LABELS[i]), 'node names follow the engine labels');
check(plumeNodeName(3) === 'fx_plume_engine_RV1', 'plume node name');
check(missingShipNodes(() => true).length === 0, 'complete model');
check(missingShipNodes((n) => n !== 'flap_aft_R').join() === 'flap_aft_R', 'a missing flap node is reported');
check(missingShipNodes((n) => n !== 'hull' && n !== 'engine_SL2').join() === 'hull,engine_SL2', 'missing nodes listed');
check(modelOptions('').ship === true && modelOptions('').boosterPad === false, 'default: ship model, no booster');
check(modelOptions('?model=off').ship === false, 'model=off keeps the procedural ship');
check(modelOptions('?booster=pad&debug=1').boosterPad === true, 'booster=pad');
check(modelOptions('?booster=1').boosterPad === false, 'other booster values ignored');

// Flaps. Rotate vector v by quaternion (x, y, z, w), the order flapNodeQuat writes.
function rotate([qx, qy, qz, qw], [vx, vy, vz]) {
  const tx = 2 * (qy * vz - qz * vy), ty = 2 * (qz * vx - qx * vz), tz = 2 * (qx * vy - qy * vx);
  return [vx + qw * tx + (qy * tz - qz * ty), vy + qw * ty + (qz * tx - qx * tz), vz + qw * tz + (qx * ty - qy * tx)];
}
const near = (a, b) => a.every((v, i) => Math.abs(v - b[i]) < 1e-9);
const deg = Math.PI / 180;

check(FLAP_COUNT === 4 && SHIP_FLAPS.map((f) => f.node).join() === 'flap_fwd_L,flap_fwd_R,flap_aft_L,flap_aft_R',
  'flap node names in stream order');
check(SHIP_FLAPS.map((f) => f.side).join() === '1,-1,1,-1', 'L is body +y');
check(SHIP_FLAPS.every((f) => near(f.axis, bodyDirToThreeLocal(0, 0, f.side, [0, 0, 0]))),
  'hinge axes are body +z (L) and -z (R)');

// Outboard tip of flap i relative to its hinge in BODY coordinates, as drawn at fold angle delta. The
// mesh is at fold `rest`: the contract puts the tip at (-sin d, side cos d, 0); y up the hinge is kept.
function drawnTip(i, delta, rest) {
  const side = SHIP_FLAPS[i].side;
  const meshTip = bodyDirToThreeLocal(-3 * Math.sin(rest), side * 3 * Math.cos(rest), 0.7, [0, 0, 0]);
  const t = rotate(flapNodeQuat(i, delta, rest, [0, 0, 0, 0]), meshTip);
  return [t[0], -t[2], t[1]]; // model frame back to body
}
for (let i = 0; i < FLAP_COUNT; i++) {
  const { side, restAngle, node } = SHIP_FLAPS[i];
  for (const rest of [0, restAngle]) { // fallback plate and GLB mesh
    for (const d of [0, 20, 45, 65, 85]) {
      check(near(drawnTip(i, d * deg, rest), [-3 * Math.sin(d * deg), side * 3 * Math.cos(d * deg), 0.7]),
        node + ' tip at delta ' + d + ' deg, rest ' + rest.toFixed(3));
    }
    let x = Infinity;
    let monotonic = true;
    for (let d = 0; d <= 85; d += 5) {
      const tip = drawnTip(i, d * deg, rest);
      monotonic = monotonic && tip[0] < x && side * tip[1] > 0;
      x = tip[0];
    }
    check(monotonic, node + ' increasing delta moves the tip toward body -x, staying on its side');
  }
  check(near(flapNodeQuat(i, restAngle, restAngle, [0, 0, 0, 0]), [0, 0, 0, 1]), node + ' rest pose is the mesh pose');
}
for (const [l, r] of [[0, 1], [2, 3]]) {
  const a = drawnTip(l, 60 * deg, SHIP_FLAPS[l].restAngle), b = drawnTip(r, 60 * deg, SHIP_FLAPS[r].restAngle);
  check(near(a, [b[0], -b[1], b[2]]) && SHIP_FLAPS[l].restAngle === SHIP_FLAPS[r].restAngle, 'L and R are mirror images, pair ' + l / 2);
}

console.log(failed ? failed + ' model tests failed' : 'unit_model: all passed');
if (failed) throw new Error('unit_model failed');
