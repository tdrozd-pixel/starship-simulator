// Unit tests of the camera effects' pure math (plume shape, sensor model, seeding).
// Run: node web/tests/unit_camera_effects.js
import { readFileSync, readdirSync } from 'node:fs';
import * as S from '../js/camera/effects/plumeShape.js';
import * as M from '../js/camera/effects/sensorModel.js';
import * as R from '../js/camera/effects/seeding.js';
import { METER_FRAGMENT, DEVELOP_FRAGMENT } from '../js/camera/effects/sensorShaders.js';
import { PLUME_LIGHT, createPlumeLightState, plumeLightState } from '../js/camera/effects/plumeLightModel.js';
import { VISUAL } from '../js/visualParams.js';
import { enginePositionBody } from '../js/engineLayout.js';

let passed = 0, failed = 0;
function check(ok, name) { if (ok) passed++; else { failed++; console.log('FAIL ' + name); } }
const near = (a, b, tol, name) => check(Math.abs(a - b) <= tol, name + ' (' + a + ' vs ' + b + ')');

// ---- isentropic relations ----
for (const mach of [1.5, 3, 4.1, 5]) {
  near(S.machFromAreaRatio(S.areaRatioAtMach(mach)), mach, 1e-6, 'area ratio round trip ' + mach);
  near(S.machFromTotalPressureRatio(S.totalPressureRatio(mach)), mach, 1e-9, 'pressure ratio round trip ' + mach);
}
near(S.areaRatioAtMach(2, 1.4), 1.6875, 1e-3, 'textbook A/A* at Mach 2, gamma 1.4');
near(S.prandtlMeyer(2, 1.4) * 180 / Math.PI, 26.38, 0.01, 'textbook Prandtl-Meyer angle at Mach 2');

// ---- plume shape ----
const R0 = 0.65;
const shapeOf = (throttle, pa, vacuum = false, radius = R0) => S.plumeShape(S.createShape(), radius, vacuum, throttle, pa);
const full = shapeOf(1, 1), low = shapeOf(0.4, 1), high = shapeOf(1, 0.01), mid = shapeOf(1, 0.3);
check(full.pressureRatio > 0.7 && full.pressureRatio < 1.2, 'sea level nozzle is near matched at full throttle');
check(low.pressureRatio < 0.45, 'strongly over-expanded at 40% throttle');
check(low.nearRadius < full.nearRadius, 'the jet necks down more when over-expanded');
check(low.cellLength < full.cellLength && low.cellLength > 2 * R0, 'shorter shock cells at low throttle');
check(full.cellLength > 3 && full.cellLength < 10, 'full throttle cell length is a few exit diameters');
check(low.intensity < full.intensity && low.length < full.length, 'low throttle is dimmer and shorter');
check(full.diamondStrength > 0.5 && low.diamondStrength > 0.5 && high.diamondStrength === 0, 'diamonds at sea level only');
check(high.expansionTan > 0.2 && full.expansionTan < 0.05, 'the plume flares at altitude');
check(S.boundaryRadius(high, 15) > 2 * S.boundaryRadius(full, 15), 'much wider at altitude');
check(mid.farRadius > full.farRadius && high.farRadius > mid.farRadius, 'width grows as pressure falls');
check(high.length > full.length && high.intensity < full.intensity, 'longer and fainter at altitude');
check(high.afterburn < 0.05 && full.afterburn > 0.9, 'afterburning needs air');
check(shapeOf(1, 1, true, 1.2).pressureRatio < 0.4, 'a vacuum nozzle at sea level is over-expanded');
for (const pa of [0, 1e-6, 0.5, 1, 1.2]) {
  for (const thr of [0.001, 0.4, 1, 1.1]) {
    for (const vacuum of [false, true]) {
      const s = shapeOf(thr, pa, vacuum);
      check(Object.values(s).every(Number.isFinite) && s.length > 0 && s.cellLength > 0, 'finite shape ' + [thr, pa, vacuum]);
    }
  }
}
near(S.boundaryRadius(full, 0), R0, 1e-12, 'boundary starts at the nozzle lip');
near(shapeOf(1, 1, false, 1.3).length, 2 * full.length, 1e-9, 'lengths scale with the exit radius');
near(S.axialEnvelope(full, 0), 1, 1e-12, 'envelope is 1 at the exit');
near(S.axialEnvelope(full, full.length), 0, 1e-12, 'envelope is 0 at the end');
const reused = S.createShape();
check(S.plumeShape(reused, R0, false, 1, 1) === reused, 'fills the caller object (no allocation)');

// ---- ground ----
const hitAt = (shape, d) => S.groundImpingement(S.createImpingement(), shape, d);
check(hitAt(full, Infinity).strength === 0 && hitAt(full, full.length + 1).strength === 0, 'no ground in reach');
check(hitAt(full, 3).strength > hitAt(full, 12).strength && hitAt(full, 12).strength > 0, 'stronger when closer');
check(hitAt(full, 3).spreadRadius > hitAt(full, 3).impactRadius, 'the gas spreads beyond the impact');
check(hitAt(full, 0.05).height <= 0.31, 'wall jet stays under the nozzle at touchdown');

// ---- bounding volume ----
for (const [thr, pa, d] of [[1, 1, Infinity], [0.4, 1, 5], [1, 0, Infinity], [1, 0.3, 2], [1, 1, 0.05]]) {
  const shape = shapeOf(thr, pa), hit = hitAt(shape, d);
  const b = S.boundVolume(S.createBound(), shape, hit, d);
  let enclosed = true;
  for (let i = 0; i <= 100; i++) {
    const s = b.length * i / 100;
    const radius = b.topRadius + (b.endRadius - b.topRadius) * i / 100;
    if (radius < 1.35 * S.boundaryRadius(shape, s)) enclosed = false;
  }
  check(enclosed, 'volume encloses the plume ' + [thr, pa, d]);
  check(b.length <= shape.length + 1e-9 && b.length >= Math.min(d, shape.length) - 1e-9, 'volume length ' + [thr, pa, d]);
}

// ---- exposure ----
const E = M.EXPOSURE;
near(M.computeExposure(Math.log2(E.key), 0), 1, 1e-9, 'a scene at the key has exposure 1');
check(M.computeExposure(-3, 0) > M.computeExposure(-1, 0), 'darker scenes get more exposure');
check(M.computeExposure(-1.7, 0.3) < 0.5 * M.computeExposure(-1.7, 0), 'highlights filling the frame darken it');
check(M.computeExposure(-20, 0) === E.max && M.computeExposure(8, 1) === E.min, 'exposure is clamped');
for (let i = 0; i < 10; i++) check(M.computeExposure(-2, (i + 1) / 10) <= M.computeExposure(-2, i / 10), 'monotonic in highlights ' + i);
check(METER_FRAGMENT.includes(String(E.key)) && METER_FRAGMENT.includes(String(E.compensation))
  && METER_FRAGMENT.includes(String(E.weightFloor)), 'GLSL uses the JS constants');

// ---- metering ----
const frameOf = (parts) => parts.flatMap(([luminance, count]) => new Array(count).fill(luminance));
const metered = (parts) => Math.pow(2, M.meterLog2Luminance(frameOf(parts)));
const plainAverage = (parts) => {
  const all = frameOf(parts);
  return Math.pow(2, all.reduce((sum, v) => sum + Math.log2(v + 0.001), 0) / all.length);
};
near(metered([[0.25, 576]]), 0.251, 1e-6, 'a flat picture meters as its own value');
const shield = [[0.01, 230], [0.22, 346]]; // a dark heat shield across 40% of a daylight view
check(metered(shield) > 2 * plainAverage(shield) && metered(shield) > 0.15, 'dark foreground barely moves daylight metering');
check(M.computeExposure(M.meterLog2Luminance(frameOf(shield)), 0) < 1.3, 'daylight is not washed out behind a dark object');
check(M.computeExposure(M.meterLog2Luminance(frameOf([[0.03, 576]])), 0) === E.max, 'a dark bay adapts fully');
const bayInFlight = [[0.04, 430], [0.28, 146]]; // dark bay with sunlit ground through the skirt opening
const bayExposure = M.computeExposure(M.meterLog2Luminance(frameOf(bayInFlight)), 0);
check(bayExposure > 1.1 && bayExposure < E.max, 'a bay with ground in view adapts in part');
check(DEVELOP_FRAGMENT.includes(String(M.NOISE.shot)), 'noise constants reach the shader');

// ---- video size, lens, codec ----
const size = (w, h, pr) => M.videoSize({}, w, h, pr);
check(size(960, 540, 2).width === 960 && size(960, 540, 2).height === 540, 'HiDPI is capped at the camera height');
check(size(320, 180, 1).width === 320 && size(320, 180, 2).width === 640, 'small tiles follow device pixels');
check(size(333, 187, 1).width % 2 === 0 && size(333, 187, 1).height % 2 === 0, 'even sizes');
near(size(1920, 1000, 1).width / size(1920, 1000, 1).height, 1.92, 0.01, 'aspect kept');
check(size(1, 1, 1).width >= 16, 'never degenerate');
const wide = M.lensParams({}, 75), long = M.lensParams({}, 5);
check(wide.barrel > 0 && long.barrel === 0 && wide.vignette > long.vignette && long.vignette < 0.15, 'long lenses stay straight');
near(M.distortRadius(1, wide.barrel), 1, 1e-12, 'corners map to corners');
let previous = -1, inside = true;
for (let i = 0; i <= 20; i++) {
  const r = M.distortRadius(i / 20, wide.barrel);
  if (r <= previous || r > i / 20 + 1e-12) inside = false;
  previous = r;
}
check(inside, 'barrel distortion is monotonic and never samples outside the picture');
const clean = M.compressionParams({}, 1);
check(clean.coarseFraction === 0 && clean.displaceFraction === 0 && clean.smearFraction === 0, 'no block damage on a clean link');
check(clean.detailStep < 0.01 && clean.dcStep < 0.005, 'clean quantization is invisible');
let last = clean, monotonic = true;
for (let i = 19; i >= 0; i--) {
  const next = M.compressionParams({}, i / 20);
  for (const key of Object.keys(clean)) if (next[key] < last[key] - 1e-12) monotonic = false;
  last = next;
}
check(monotonic, 'damage only grows as quality drops');
check(last.coarseFraction > 0.3 && last.smearFraction > 0.1, 'a bad link is badly damaged');
check(M.compressionParams({}, NaN).coarseFraction === 0 && M.compressionParams({}, -3).dcStep === last.dcStep
  && M.compressionParams({}, 7).dcStep === clean.dcStep, 'quality input is sanitized');

// ---- seeding ----
const seeds = new Set();
for (let frame = 0; frame < 5000; frame++) for (let cam = 0; cam < 9; cam++) seeds.add(R.frameSeed(frame, cam));
check(seeds.size === 45000, 'frame seeds are distinct across frames and cameras');
check(R.frameSeed(123, 4) === R.frameSeed(123, 4) && R.frameSeed(0, 0) >= 0 && R.frameSeed(2 ** 32 - 1, 8) < 2 ** 32, 'repeatable u32');
let bounded = true, smooth = true;
for (let i = 0; i < 2000; i++) {
  const a = R.flicker(i * 0.001, 23, 5), b = R.flicker(i * 0.001 + 1e-6, 23, 5);
  if (Math.abs(a) > 1) bounded = false;
  if (Math.abs(a - b) > 1e-3) smooth = false;
  const p = R.scrollPhase(i * 977.3 - 500, 13.77, 1);
  if (!(p >= 0 && p < 1)) bounded = false;
}
check(bounded && smooth, 'flicker and scroll are bounded and continuous');
check(R.flicker(12.34, 23, 5) !== R.flicker(12.34, 23, 6), 'plumes flicker independently');
const volume = R.noiseVolume(16, 7);
check(volume.length === 4096 && volume.join() === R.noiseVolume(16, 7).join() && volume.join() !== R.noiseVolume(16, 8).join(), 'seeded noise volume');
near(volume.reduce((a, b) => a + b, 0) / volume.length, 127.5, 4, 'noise is centred');

// ---- per plume seeds ----
const engines = [0, 1, 2, 3, 4, 5].map((i) => R.plumeSeed(i));
for (const key of ['salt', 'offsetU', 'offsetV']) {
  check(new Set(engines.map((s) => s[key])).size === 6, 'six engines differ in ' + key);
}
check(JSON.stringify(R.plumeSeed(2)) === JSON.stringify(engines[2]), 'a seed is repeatable');
check(engines.every((s) => Number.isInteger(s.salt) && s.offsetU >= 0 && s.offsetU < 1 && s.offsetV >= 0 && s.offsetV < 1),
  'seed values are in range');
check(new Set(engines.map((s) => R.flicker(12.34, 23, s.salt))).size === 6, 'seeded engines flicker independently');

// ---- plume light ----
const hop = [1, 1, 1, 0, 0, 0], hopRun = [true, true, true, false, false, false];
const lightOf = (throttles = hop, running = hopRun, time = 2, pa = 1, ground = Infinity) =>
  plumeLightState(createPlumeLightState(), throttles, running, time, pa, ground);
const pick = (s) => JSON.stringify([s.upper, s.lower]);
const lit = lightOf();
check(lit.upper.intensity > 0 && lit.lower.intensity > lit.upper.intensity, 'engines running give light, mostly from down the plume');
check(PLUME_LIGHT.exitRadiusSl === VISUAL.nozzleExitRadiusSl && PLUME_LIGHT.exitRadiusVac === VISUAL.nozzleExitRadiusRvac, 'same nozzle radii as the view');
for (const off of [lightOf(hop, [false, false, false, false, false, false]), lightOf(hop, 0), lightOf([0, 0, 0, 0, 0, 0], 63)]) {
  check(off.upper.intensity === 0 && off.lower.intensity === 0, 'no light unless an engine runs with flow');
}
check(pick(lightOf(hop, 0b111)) === pick(lit), 'a run mask equals run flags');
check(pick(lightOf()) === pick(lit), 'same inputs give the same light');
near(Math.hypot(lit.upper.x, lit.upper.z), 0, 1e-9, 'the three sea level engines centre on the axis');
const single = lightOf([0, 1, 0, 0, 0, 0], 0b010), body = enginePositionBody(1, [0, 0, 0]);
near(single.upper.x, body[0], 1e-9, 'one engine: light under it, three x = body x');
near(single.upper.z, -body[1], 1e-9, 'one engine: three z = -body y');
near(lit.upper.intensity / single.upper.intensity, 3, 0.2, 'three engines give three times the light');
near(lit.upper.y, PLUME_LIGHT.exitHeight - PLUME_LIGHT.upperDepth, 1e-9, 'upper source below the exits');
check(lit.lower.y < lit.upper.y && lit.lower.y > -full.length, 'lower source down the plume');
const meanThrottle = (thr) => {
  let sum = 0;
  for (let i = 0; i < 400; i++) sum += lightOf([thr, thr, thr], 7, i * 0.0137).lower.intensity;
  return sum / 400;
};
check(meanThrottle(0.4) < 0.75 * meanThrottle(0.7) && meanThrottle(0.7) < meanThrottle(1), 'light follows actual throttle');
check(lightOf(hop, hopRun, 2, 0.01).lower.intensity < 0.6 * lit.lower.intensity, 'dimmer without air');
const nominal = PLUME_LIGHT.lowerIntensity * 3 * full.intensity;
let flickerOk = true;
for (let i = 0; i < 500; i++) {
  const v = lightOf(hop, 7, i * 0.04).lower.intensity / nominal;
  if (Math.abs(v - 1) > PLUME_LIGHT.flicker + 1e-9) flickerOk = false;
}
check(flickerOk, 'flicker stays within its band');
check(lightOf([0, 0, 0, 1, 0, 0], 0b001000, 2, 0.01).lower.intensity > 2 * lightOf([1, 0, 0, 0, 0, 0], 1, 2, 0.01).lower.intensity,
  'a vacuum nozzle gives more light than a sea level one');
for (const ground of [0, 0.37, 2, 5, 8, 40]) {
  const s = lightOf(hop, hopRun, 2, 1, ground);
  const above = (source) => ground - (PLUME_LIGHT.exitHeight - source.y);
  check(above(s.lower) >= Math.min(PLUME_LIGHT.lowerLift, above(lit.lower)) - 1e-9, 'lower source stays above the ground ' + ground);
  check(above(s.upper) >= Math.min(PLUME_LIGHT.upperLift, above(lit.upper)) - 1e-9, 'upper source stays above the ground ' + ground);
}
check(PLUME_LIGHT.upperRange < 15, 'the source that shines upward stays short range (leak limit)');
const state = createPlumeLightState(1.0), upperObject = state.upper, shapeObject = state.shape;
check(plumeLightState(state, hop, hopRun, 0, 1) === state && state.upper === upperObject && state.shape === shapeObject, 'updates reuse the state');
near(state.upper.y, 1.0 - PLUME_LIGHT.upperDepth, 1e-9, 'exit height option');
const kept = state.upper.y;
plumeLightState(state, hop, 0, 1, 1);
check(state.upper.y === kept && state.upper.intensity === 0, 'switching off only zeroes the intensity');
const odd = plumeLightState(createPlumeLightState(), new Float32Array(hop), 7, NaN, 0, 0);
check([odd.upper, odd.lower].every((l) => Object.values(l).every(Number.isFinite)), 'finite with typed arrays, bad time, vacuum, contact');

// ---- source rules ----
const dir = new URL('../js/camera/effects/', import.meta.url);
const files = readdirSync(dir).filter((f) => f.endsWith('.js') || f.endsWith('.html'));
for (const file of files) {
  const text = readFileSync(new URL(file, dir), 'utf8');
  check(!text.includes('—'), 'no em dash in ' + file);
  if (file === 'demo.html') continue; // the bench may time itself
  check(!/Math\.random|Date\.now|new Date|performance\.now/.test(text), 'no clock or Math.random in ' + file);
  if (!['plumes.js', 'sensorPass.js', 'plumeLight.js'].includes(file)) check(!/from\s+'three/.test(text), 'pure module ' + file);
}

console.log('unit_camera_effects: ' + passed + ' passed, ' + failed + ' failed');
if (failed) process.exitCode = 1;
