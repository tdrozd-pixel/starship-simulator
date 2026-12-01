// Unit tests of the camera pose math, the scene math and the camera lab's catalog fixture (pure).
// Run: node web/tests/unit_camera.js
import {
  validateCamera, validateCatalog, rotateByQuat, bodyPointToWorld, createPose, cameraPose, cameraPoseEnu,
  fitPicture, shadowFocus,
} from '../js/camera/pose.js';
import {
  sunDirectionThree, ambientPressureRatio, groundDistanceAlongAxis, runningThrust, plumeLightLocalHeight,
  snapShadowCenter,
} from '../js/sceneMath.js';
import { cradleDistance, armEnd, hingePosition } from '../js/towerGeometry.js';
import { enuToThree } from '../js/frames.js';
import { enginePositionBody } from '../js/engineLayout.js';
import { resolveCatalog } from '../camera-lab/labCatalog.js';
import { groundDetail, DETAIL_CHANNEL } from '../js/groundDetail.js';

let failed = 0, passed = 0;
function check(ok, name) { if (ok) passed++; else { failed++; console.log('FAIL ' + name); } }
function close(a, b, name, tol = 1e-9) { check(Math.abs(a - b) <= tol, name + ': got ' + a + ' expected ' + b); }
function closeArr(a, b, name, tol = 1e-9) { b.forEach((v, i) => close(a[i], v, name + '[' + i + ']', tol)); }

const fixtureUrl = new URL('../camera-lab/catalog.json', import.meta.url);
const fixture = fixtureUrl.protocol === 'file:'
  ? JSON.parse(await (await import('node:fs/promises')).readFile(fixtureUrl, 'utf8'))
  : await (await fetch(fixtureUrl)).json();

// hello.tower of a recorded catch run, and the pose the Ship was caught in.
const tower = {
  position: [60, 0], approachDir: [-1, 0], mastHalfWidth: 6, mastHeight: 145, hingeHalfSpacing: 8,
  hingeSetback: 6, armLength: 16, armHalfWidth: 1, armThickness: 1.5, railHeight: 75, armOpenAngle: 0.349066,
  armClosedAngle: 0.0834301, pinHeight: 38.6, pinOffset: 7,
};
const caught = { time: 41.5, pos: [42.1, -0.1, 36.65], quat: [1, 0, 0, 0], armAngle: [0.432, 0.432] };
const onPad = { time: 1, pos: [-30, -20, 0], quat: [1, 0, 0, 0], armAngle: [0, 0] };
const apogee = { time: 21, pos: [30, -4, 249], quat: [1, 0, 0, 0], armAngle: [0, 0] };

// ---- catalog fixture ----
const catalog = resolveCatalog(fixture, tower.pinHeight);
const byId = Object.fromEntries(catalog.map((c) => [c.id, c]));
check(validateCatalog(catalog) === null, 'lab catalog is valid: ' + validateCatalog(catalog));
check(catalog.map((c) => c.id).join() ===
  'engine_bay_a,engine_bay_b,aft_down,pin_left,pin_right,pad_wide,tower_top,tower_arm,tracker', 'camera ids');
check(catalog.every((c, i) => c.index === i && !('fromPinHeight' in c)), 'indices in order, protocol keys only');
close(byId.pin_left.position[2], tower.pinHeight + 5, 'pin camera sits 5 m above the pin');
close(byId.pin_right.target[2], tower.pinHeight, 'pin camera looks at the pin height');
close(resolveCatalog(fixture, 31)[3].position[2], 36, 'pin camera height follows the vehicle');
check(fixture.cameras[3].position[2] === 5, 'resolving leaves the fixture alone');
let threw = false;
try { resolveCatalog(fixture, undefined); } catch (e) { threw = true; }
check(threw, 'a missing pin height is an error, not 31 m');

// ---- validation ----
const good = byId.tower_top;
const view = good.target.map((v, i) => v - good.position[i]);
check(validateCamera({ ...good, up: view }) !== null, 'up parallel to the view is rejected');
check(validateCamera({ ...good, target: good.position }) !== null, 'target at the camera is rejected');
check(validateCamera({ ...good, mount: 'wing' }) !== null, 'unknown mount');
check(validateCamera({ ...good, far: good.near }) !== null, 'far must exceed near');
check(validateCamera({ ...byId.pin_left, track: true }) !== null, 'body mounts cannot track');
check(validateCatalog([good, { ...good }]) !== null, 'duplicate camera');
check(validateCatalog([]) !== null, 'empty catalog');

// ---- poses ----
const s = Math.SQRT1_2;
closeArr(rotateByQuat([s, 0, 0, s], [1, 0, 0], [0, 0, 0]), [0, 1, 0], '90 deg yaw turns body +x north');
closeArr(bodyPointToWorld({ pos: [1, 2, 3], quat: [s, s, 0, 0] }, [0, 0, 10], [0, 0, 0]), [1, -8, 3],
  'body point after a roll about x');
const pose = createPose();
cameraPose(byId.engine_bay_a, onPad, pose);
const expected = [0, 0, 0];
enuToThree(-30 + byId.engine_bay_a.position[0], -20 + byId.engine_bay_a.position[1], byId.engine_bay_a.position[2], expected);
closeArr(pose.position, expected, 'body camera position, upright');
closeArr(pose.up, [0, 1, 0], 'body up +z is three +Y');
cameraPose(byId.aft_down, { ...onPad, quat: [s, 0, 0, s] }, pose);
closeArr(pose.up, enuToThree(0, -1, 0, [0, 0, 0]), 'body up -x after a 90 deg yaw points south');
cameraPose(byId.tower_top, apogee, pose);
closeArr(pose.position, enuToThree(...byId.tower_top.position, [0, 0, 0]), 'static world camera ignores the vehicle');
cameraPose(byId.tracker, apogee, pose);
closeArr(pose.target, enuToThree(30, -4, 275, [0, 0, 0]), 'tracking camera aims at the body point');
const above = { ...byId.tracker, position: [30, -4, 900] };
cameraPoseEnu(above, apogee, pose);
closeArr(pose.up, [0, 1, 0], 'tracking straight down keeps a defined roll (north up)');

// No history and no mutation: the same arguments give the same pose, whatever was computed in between.
const sample = { ...caught };
const frozen = JSON.stringify([sample, byId.pin_left]);
const first = JSON.stringify(cameraPose(byId.pin_left, sample, createPose()));
cameraPose(byId.pin_left, apogee, pose);
cameraPose(byId.tracker, onPad, pose);
check(JSON.stringify(cameraPose(byId.pin_left, sample, pose)) === first, 'pose depends only on its arguments');
check(JSON.stringify([sample, byId.pin_left]) === frozen, 'inputs are not modified');

// ---- picture rectangle ----
const r = fitPicture({ x: 10, y: 20, width: 800, height: 600 }, 960, 540, {});
check(r.width === 800 && r.height === 450 && r.x === 10 && r.y === 95, 'letterbox in a tall tile');
const p = fitPicture({ x: 0, y: 0, width: 2000, height: 450 }, 960, 540, {});
check(p.width === 800 && p.height === 450 && p.x === 600 && p.y === 0, 'pillarbox in a wide tile');

// ---- framing: each camera keeps its subject in the picture ----
// Projects an ENU point; returns [x, y] in -1..1 picture coordinates, or null behind the camera.
function project(cam, sampleNow, point) {
  const e = cameraPoseEnu(cam, sampleNow, createPose());
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const unit = (a) => { const n = Math.hypot(...a); return a.map((v) => v / n); };
  const forward = unit(sub(e.target, e.position));
  const right = unit(cross(forward, e.up));
  const up = cross(right, forward);
  const d = sub(point, e.position);
  const depth = dot(d, forward);
  if (depth <= cam.near) return null;
  const t = Math.tan(cam.vfovDeg * Math.PI / 360);
  return [dot(d, right) / (depth * t * cam.width / cam.height), dot(d, up) / (depth * t)];
}
function inFrame(id, sampleNow, point, what, margin = 0.98) {
  const q = project(byId[id], sampleNow, point);
  check(q !== null && Math.abs(q[0]) <= margin && Math.abs(q[1]) <= margin,
    id + ' frames ' + what + ' ' + (q ? q.map((v) => v.toFixed(2)).join(',') : 'behind'));
}
const body = (sampleNow, point) => bodyPointToWorld(sampleNow, point, [0, 0, 0]);
for (const sampleNow of [onPad, apogee, caught]) {
  for (const id of ['pad_wide', 'tracker']) {
    inFrame(id, sampleNow, body(sampleNow, [0, 0, 0]), 'the vehicle base at t=' + sampleNow.time);
    inFrame(id, sampleNow, body(sampleNow, [0, 0, 52]), 'the nose at t=' + sampleNow.time);
  }
  for (const id of ['engine_bay_a', 'engine_bay_b']) {
    for (let i = 0; i < 3; i++) {
      const at = enginePositionBody(i, [0, 0, 0]);
      inFrame(id, sampleNow, body(sampleNow, [at[0], at[1], 0.9]), 'sea level bell ' + (i + 1));
    }
  }
}
// The catch: the cradle pads and the pins, from the cameras that watch them. Arm 0 is on +b (south here).
close(cradleDistance(tower), 12, 'cradle distance follows from the closed angle', 1e-4);
close(cradleDistance({ ...tower, armClosedAngle: 0 }), 12, 'cradle fallback is three quarters of the arm');
const pads = [0, 1].map((k) => {
  const h = hingePosition(tower, k, [0, 0]), tip = armEnd(tower, k, caught.armAngle[k], [0, 0]);
  const f = cradleDistance(tower) / tower.armLength;
  return [h[0] + f * (tip[0] - h[0]), h[1] + f * (tip[1] - h[1]), tower.railHeight];
});
close(pads[1][1], tower.pinOffset, 'closed north pad sits under the north pin', 0.01);
inFrame('pin_left', caught, pads[1], 'the north cradle pad at the catch', 0.8);
inFrame('pin_right', caught, pads[0], 'the south cradle pad at the catch', 0.8);
inFrame('pin_left', caught, body(caught, [0, tower.pinOffset, tower.pinHeight]), 'its pin', 0.8);
inFrame('pin_right', caught, body(caught, [0, -tower.pinOffset, tower.pinHeight]), 'its pin', 0.8);
for (const k of [0, 1]) inFrame('tower_top', caught, pads[k], 'cradle pad ' + k, 0.8);
inFrame('tower_arm', caught, pads[1], 'the north cradle pad', 0.8);
for (const psi of [0, 0.216, 0.432]) { // the near arm from open to closed
  const h = hingePosition(tower, 1, [0, 0]), tip = armEnd(tower, 1, psi, [0, 0]);
  const f = cradleDistance(tower) / tower.armLength;
  inFrame('tower_arm', onPad, [h[0] + f * (tip[0] - h[0]), h[1] + f * (tip[1] - h[1]), tower.railHeight],
    'the pad while closing, psi ' + psi);
}
inFrame('aft_down', caught, [caught.pos[0], caught.pos[1], 0], 'the ground below the vehicle');

// ---- shadow focus ----
const focus = { center: [0, 0, 0], radius: 0 };
shadowFocus(byId.engine_bay_a, onPad, focus);
closeArr(focus.center, [-30, -20, byId.engine_bay_a.target[2]], 'bay shadow box on the bay');
check(focus.radius > 10 && focus.radius < 25, 'bay shadow box is small: ' + focus.radius);
for (const cam of catalog) {
  shadowFocus(cam, caught, focus);
  check(focus.radius >= 10 && focus.radius <= 160, cam.id + ' shadow radius in range: ' + focus.radius);
}

// ---- scene math ----
closeArr(sunDirectionThree(90, 0, [0, 0, 0]), [1, 0, 0], 'sun in the east');
closeArr(sunDirectionThree(180, 0, [0, 0, 0]), [0, 0, 1], 'sun in the south is three +Z');
closeArr(sunDirectionThree(0, 90, [0, 0, 0]), [0, 1, 0], 'sun overhead');
close(ambientPressureRatio(0), 1, 'sea level pressure');
close(ambientPressureRatio(1000), 0.887, 'US76 at 1 km', 1e-3);
close(groundDistanceAlongAxis(10, 0.5), 20, 'slant distance to the ground');
check(groundDistanceAlongAxis(10, 0) === Infinity && groundDistanceAlongAxis(10, -1) === Infinity,
  'a level or upward exhaust never meets the ground');
close(groundDistanceAlongAxis(-0.2, 1), 0, 'an exit below ground is at the ground');
close(runningThrust([1, 0.5, 0.7, 0, 0, 0], [true, true, false, false, false, false]), 1.5,
  'only running engines light the scene');
close(plumeLightLocalHeight(0, 3, 0.6), 0.2, 'plume light stays above ground on the pad');
close(plumeLightLocalHeight(100, 3, 0.6), -3, 'plume light below the engines in flight');
const sun = sunDirectionThree(232, 40, [0, 0, 0]);
const a = snapShadowCenter([10.013, 40.2, -7.77], sun, 0.1, [0, 0, 0]);
closeArr(snapShadowCenter(a, sun, 0.1, [0, 0, 0]), a, 'snapping is stable');
check(Math.hypot(a[0] - 10.013, a[1] - 40.2, a[2] + 7.77) <= 0.1 * Math.SQRT1_2 + 1e-9, 'snap moves under a texel');
close((a[0] - 10.013) * sun[0] + (a[1] - 40.2) * sun[1] + (a[2] + 7.77) * sun[2], 0, 'snap stays across the light');

// ---- ground detail texture ----
{
  const size = 128;
  const d = groundDetail(-0.79, 0.61, size);
  check(d.data.length === 4 * size * size, 'ground detail is square RGBA');
  const again = groundDetail(-0.79, 0.61, size);
  check(d.data.every((v, i) => v === again.data[i]), 'the same ground on every client');
  const channel = (c) => Array.from({ length: size * size }, (_, i) => d.data[4 * i + c] / 255);
  const mean = (a) => a.reduce((x, y) => x + y, 0) / a.length;
  for (const c of [DETAIL_CHANNEL.GRAIN, DETAIL_CHANNEL.RELIEF, DETAIL_CHANNEL.MOTTLE]) {
    close(mean(channel(c)), 0.5, 'detail channel ' + c + ' leaves the mean albedo alone', 0.01);
  }
  close(mean(channel(DETAIL_CHANNEL.SCRUB)), d.scrubMean, 'scrub mean matches the mask', 1e-6);
  check(d.scrubMean > 0.1 && d.scrubMean < 0.4, 'scrub covers part of the ground');
  // Tileable: the step across the wrap is no bigger than a typical step inside.
  const grain = channel(DETAIL_CHANNEL.MOTTLE);
  let inside = 0, seam = 0;
  for (let y = 0; y < size; y++) {
    for (let x = 1; x < size; x++) inside += Math.abs(grain[y * size + x] - grain[y * size + x - 1]);
    seam += Math.abs(grain[y * size] - grain[y * size + size - 1]);
  }
  check(seam / size < 2 * inside / (size * (size - 1)), 'ground detail wraps without a seam');
}

console.log(failed ? failed + ' camera tests failed' : 'unit_camera: all passed (' + passed + ')');
if (failed) throw new Error('unit_camera failed');
