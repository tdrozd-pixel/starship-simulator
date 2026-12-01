// Plume shape math. Pure module: no three, no DOM.
// Isentropic nozzle relations give how the jet changes with throttle and ambient pressure (expansion,
// shock cell length). Everything marked "visual estimate" is tuned by eye and is not a prediction.
// Raptor chamber pressure and nozzle area ratios are public claims or estimates; SpaceX internal data is
// not public.

export const SEA_LEVEL_PRESSURE = 101325; // [Pa] standard atmosphere

export const PLUME_MODEL = Object.freeze({
  gamma: 1.2, // exhaust ratio of specific heats, estimate for fuel-rich methalox
  chamberPressureRated: 350e5, // [Pa] estimate from public claims for Raptor 3
  areaRatioSeaLevel: 34, // nozzle area ratio, estimate
  areaRatioVacuum: 80, // nozzle area ratio, estimate
  minAmbientRatio: 1e-3, // floor so the vacuum limit stays finite
  maxJetDiameterRatio: 4.0, // visual estimate: cap on the drawn fully expanded jet diameter / exit diameter
  maxExpansionAngle: 0.55, // [rad] visual estimate: cap on the drawn boundary half angle
  shearSpread: 0.045, // [m/m] visual estimate: shear layer growth of the boundary radius
  cellConstant: 1.306, // Prandtl-Pack first shock cell: L = 1.306 Dj sqrt(Mj^2 - 1), rule of thumb
  boundFactor: 1.55, // drawn volume radius / boundary radius (room for the soft edge and turbulence)
});

export function clamp(x, lo, hi) { return x < lo ? lo : x > hi ? hi : x; }

export function smoothstep(a, b, x) {
  const t = clamp((x - a) / (b - a), 0, 1);
  return t * t * (3 - 2 * t);
}

// A/A* of isentropic flow at Mach M.
export function areaRatioAtMach(M, g = PLUME_MODEL.gamma) {
  const term = (2 / (g + 1)) * (1 + 0.5 * (g - 1) * M * M);
  return Math.pow(term, (g + 1) / (2 * (g - 1))) / M;
}

// Supersonic branch of A/A* (bisection, fixed iteration count: deterministic).
export function machFromAreaRatio(ar, g = PLUME_MODEL.gamma) {
  if (ar <= 1) return 1;
  let lo = 1, hi = 30;
  for (let i = 0; i < 48; i++) {
    const mid = 0.5 * (lo + hi);
    if (areaRatioAtMach(mid, g) < ar) lo = mid; else hi = mid;
  }
  return 0.5 * (lo + hi);
}

// Total over static pressure p0/p at Mach M.
export function totalPressureRatio(M, g = PLUME_MODEL.gamma) {
  return Math.pow(1 + 0.5 * (g - 1) * M * M, g / (g - 1));
}

export function machFromTotalPressureRatio(p0OverP, g = PLUME_MODEL.gamma) {
  const t = Math.pow(Math.max(p0OverP, 1), (g - 1) / g) - 1;
  return Math.sqrt((2 / (g - 1)) * t);
}

export function prandtlMeyer(M, g = PLUME_MODEL.gamma) {
  const k = Math.sqrt((g + 1) / (g - 1));
  const m = Math.sqrt(Math.max(M * M - 1, 0));
  return k * Math.atan(m / k) - Math.atan(m);
}

const exitMachSl = machFromAreaRatio(PLUME_MODEL.areaRatioSeaLevel);
const exitMachVac = machFromAreaRatio(PLUME_MODEL.areaRatioVacuum);

export function createShape() {
  return {
    exitRadius: 0, exitMach: 0, jetMach: 0, exitPressure: 0, pressureRatio: 0,
    nearRadius: 0, farRadius: 0, expansionTan: 0, cellLength: 0, diamondStrength: 0,
    length: 0, intensity: 0, afterburn: 0, vacuumness: 0,
  };
}

// Fills `out` (from createShape()) without allocating.
//   exitRadius [m], vacuum: Raptor Vacuum nozzle, throttle: actual fraction of rated flow,
//   ambientRatio: ambient pressure / sea level pressure.
export function plumeShape(out, exitRadius, vacuum, throttle, ambientRatio) {
  const P = PLUME_MODEL;
  const thr = clamp(throttle, 0.05, 1.1);
  const pa = clamp(ambientRatio, 0, 1.2);
  const paF = Math.max(pa, P.minAmbientRatio);
  const Me = vacuum ? exitMachVac : exitMachSl;
  const pc = thr * P.chamberPressureRated; // chamber pressure scales with flow
  const pe = pc / totalPressureRatio(Me);
  const Mj = machFromTotalPressureRatio(pc / (paF * SEA_LEVEL_PRESSURE));
  const djTrue = Math.sqrt(areaRatioAtMach(Mj) / areaRatioAtMach(Me)); // Dj / De
  const dj = Math.min(djTrue, P.maxJetDiameterRatio);

  out.exitRadius = exitRadius;
  out.exitMach = Me;
  out.jetMach = Mj;
  out.exitPressure = pe;
  out.pressureRatio = pe / (paF * SEA_LEVEL_PRESSURE);

  // Over-expanded: the jet necks down to the fully expanded diameter. Under-expanded: it flares out.
  out.nearRadius = exitRadius * clamp(dj, 0.62, 1.0);
  out.farRadius = exitRadius * Math.max(dj, clamp(dj, 0.62, 1.0));
  const turn = Math.max(0, prandtlMeyer(Mj) - prandtlMeyer(Me));
  out.expansionTan = Math.tan(Math.min(turn * 0.75, P.maxExpansionAngle));

  out.cellLength = P.cellConstant * (2 * exitRadius * dj) * Math.sqrt(Math.max(Mj * Mj - 1, 0.01));

  // Diamonds need ambient pressure to form sharp compressions; they fade out going to altitude.
  const mismatch = Math.min(Math.abs(Math.log(out.pressureRatio)), 1.2);
  out.diamondStrength = (0.62 + 0.38 * mismatch / 1.2) * smoothstep(0.12, 0.6, pa);

  const vacuumness = 1 - smoothstep(0.02, 0.8, pa);
  out.vacuumness = vacuumness;
  // Visible length [m], visual estimate: about 10 exit diameters plus a Mach term at sea level.
  const dEq = 2 * exitRadius * Math.min(dj, 1.15);
  const lengthSl = dEq * (6.5 + 2.2 * Math.min(Mj, 4.5)) * (0.7 + 0.3 * thr);
  const lengthVac = 2 * exitRadius * 34 * (0.8 + 0.2 * thr);
  out.length = lengthSl + (lengthVac - lengthSl) * vacuumness;

  // Emission scale: mass flow (throttle) and, through afterburning with air, ambient pressure.
  out.intensity = (0.34 + 0.66 * thr * Math.sqrt(thr)) * (0.3 + 0.7 * Math.sqrt(clamp(pa, 0, 1)));
  out.afterburn = clamp(pa, 0, 1) * (0.65 + 0.35 * thr);
  return out;
}

// Mean jet boundary radius [m] at distance s [m] below the exit. Mirrored in plumeShaders.js.
export function boundaryRadius(shape, s) {
  const neck = smoothstep(0, 0.45 * shape.cellLength, s);
  let r = shape.exitRadius + (shape.nearRadius - shape.exitRadius) * neck;
  const grow = shape.farRadius - shape.nearRadius;
  if (grow > 1e-6) r += grow * (1 - Math.exp(-s * shape.expansionTan / grow));
  return r + PLUME_MODEL.shearSpread * s;
}

// Axial emission envelope in 0..1 at distance s. Mirrored in plumeShaders.js.
export function axialEnvelope(shape, s) {
  const x = s / shape.length;
  return Math.exp(-Math.pow(Math.max(x, 0) / 0.55, 1.6)) * (1 - smoothstep(0.72, 1.0, x));
}

// Where the plume meets the ground, `distance` [m] down the axis. strength 0 means it never gets there.
export function createImpingement() { return { strength: 0, impactRadius: 0, spreadRadius: 0, height: 0 }; }

export function groundImpingement(out, shape, distance) {
  if (!(distance < shape.length) || !(distance > -0.5)) {
    out.strength = 0; out.impactRadius = 0; out.spreadRadius = 0; out.height = 0;
    return out;
  }
  const d = Math.max(distance, 0);
  const x = d / shape.length;
  const reach = 1 - smoothstep(0.55, 1.0, x);
  out.strength = reach * (0.35 + 0.65 * axialEnvelope(shape, d));
  out.impactRadius = boundaryRadius(shape, d);
  out.spreadRadius = out.impactRadius + (shape.length - d) * 0.42; // visual estimate
  out.height = Math.min(1.6 * out.impactRadius, Math.max(d, 0.3)); // never above the nozzle exit
  return out;
}

// The frustum the plume is ray marched in: it encloses the boundary profile with room for the soft edge,
// the turbulence and the bulge at the ground, and ends a little past the ground (the shader clips
// exactly; the extra length covers a gimbaled axis).
export function createBound() { return { length: 0, topRadius: 0, endRadius: 0 }; }

export function boundVolume(out, shape, hit, groundDistance) {
  const length = hit.strength > 0
    ? Math.min(shape.length, Math.max(groundDistance, 0) + 0.6 * hit.impactRadius * (1 + hit.strength))
    : shape.length;
  const slope = (boundaryRadius(shape, length) - shape.exitRadius) / length;
  let top = shape.exitRadius;
  for (let i = 1; i <= 12; i++) {
    const s = length * (i / 12) * (i / 12); // denser near the exit, where the profile bends
    top = Math.max(top, boundaryRadius(shape, s) - slope * s);
  }
  out.length = length;
  out.topRadius = top * PLUME_MODEL.boundFactor;
  out.endRadius = (top + Math.max(slope, 0) * length) * PLUME_MODEL.boundFactor * (1 + 0.9 * hit.strength);
  return out;
}
