// GLSL of the plume: an emission-absorption ray march through an analytic, axisymmetric jet, plus a thin
// radial wall jet where it meets the ground. No three import (plain strings; three resolves the #include
// chunks). All colours, widths and radiances are visual estimates, tuned by eye in linear scene units
// (an ordinary sunlit surface is below 1).

// Largest number of march samples per pixel; the CPU lowers uMaxSteps for small plumes.
export const MARCH_LIMIT = 48;

// Shock cells seen end on. An axisymmetric lattice integrated along its own axis stacks every node on one
// spot, which draws as a flat round white ball. Three things prevent it, all visual estimates standing in
// for optics that are not modelled: the hot gas absorbs its own light (the radiance of the shock structure
// saturates at SHOCK_SOURCE_LIMIT), it is dimmed for lines of sight close to the axis, and the shock
// surfaces are rippled and mottled around the axis.
export const SHOCK_SOURCE_LIMIT = 1.6; // [scene linear radiance]
export const SHOCK_END_ON_GAIN = 0.5; // brightness of the shock structure looking straight along the axis

const MARCH_COMMON = /* glsl */`
uniform sampler3D uNoise;
uniform float uExitRadius;   // [m]
uniform float uMaxSteps;
uniform float uPixelAngle;   // [rad] angle of one pixel
uniform float uInside;       // 1 when the camera is inside this drawn volume
uniform float uFlicker;
uniform float uScrollA;      // noise phases in [0, 1)
uniform float uScrollB;
uniform vec2 uNoiseOffset;

float sq(float x) { return x * x; }

float noiseAt(vec3 c) { return texture(uNoise, c).r * 2.0 - 1.0; }

// Static per-pixel sample offset (hides step banding, identical on every redraw).
float pixelJitter() { return fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))); }

// Narrows [t0, t1] to the part of the ray where g0 + gd * t >= 0.
void clipHalfSpace(float g0, float gd, inout float t0, inout float t1) {
  if (abs(gd) < 1e-7) { if (g0 < 0.0) t1 = t0 - 1.0; return; }
  float t = -g0 / gd;
  if (gd > 0.0) t0 = max(t0, t); else t1 = min(t1, t);
}

// Narrows [t0, t1] to the inside of the cone of radius c0 + c1 * t around the y axis.
void clipCone(vec2 o, vec2 d, float c0, float c1, inout float t0, inout float t1) {
  float a = dot(d, d) - c1 * c1;
  float b = dot(o, d) - c0 * c1;
  float c = dot(o, o) - c0 * c0;
  if (abs(a) < 1e-6) { clipHalfSpace(-c, -2.0 * b, t0, t1); return; }
  float disc = b * b - a * c;
  if (disc < 0.0) { if (a > 0.0) t1 = t0 - 1.0; return; }
  float root = sqrt(disc);
  float lo = (-b - root) / a, hi = (-b + root) / a;
  if (lo > hi) { float tmp = lo; lo = hi; hi = tmp; }
  if (a > 0.0) { t0 = max(t0, lo); t1 = min(t1, hi); }
  else if (c1 > 0.0) t0 = max(t0, hi);
  else t1 = min(t1, lo);
}
`;

export const JET_VERTEX = /* glsl */`
#include <common>
#include <logdepthbuf_pars_vertex>
uniform float uLength;      // drawn length [m]
uniform float uBoundTop;    // volume radius at the exit [m]
uniform float uBoundEnd;    // volume radius at uLength [m]
uniform float uBoundMax;    // equals the mesh x and z scale [m]
varying vec3 vLocal;        // [m] in the plume group frame
void main() {
  float k = mix(uBoundTop, uBoundEnd, clamp(-position.y, 0.0, 1.0)) / uBoundMax;
  vec3 p = vec3(position.x * k, position.y, position.z * k);
  vLocal = p * vec3(uBoundMax, uLength, uBoundMax);
  gl_Position = projectionMatrix * modelViewMatrix * vec4(p, 1.0);
  #include <logdepthbuf_vertex>
}`;

export const JET_FRAGMENT = /* glsl */`
#include <common>
#include <logdepthbuf_pars_fragment>
uniform float uLength;
uniform float uBoundTop;
uniform float uBoundEnd;
uniform vec3 uCamLocal;
uniform float uNearRadius;
uniform float uFarRadius;
uniform float uExpansionTan;
uniform float uShearSpread;
uniform float uCellLength;
uniform float uDiamond;
uniform float uPlumeLength;  // visible length, not cut by the ground [m]
uniform float uIntensity;
uniform float uAfterburn;
uniform float uVacuum;
uniform vec4 uGround;        // xyz: unit normal in the group frame, w: offset (height = dot(n, p) + w)
uniform float uImpact;       // ground strength, 0 = no ground in reach
uniform float uImpactRadius; // [m]
varying vec3 vLocal;
${MARCH_COMMON}

float gEndOn = 0.0;      // 0 across the plume, 1 looking along its axis (set in main)
float gAxialStep = 0.0;  // [m] distance along the axis between two march samples

// Mean boundary radius at s; mirrors boundaryRadius() in plumeShape.js.
float boundary(float s) {
  float r = uExitRadius + (uNearRadius - uExitRadius) * smoothstep(0.0, 0.45 * uCellLength, s);
  float grow = uFarRadius - uNearRadius;
  if (grow > 1e-6) r += grow * (1.0 - exp(-s * uExpansionTan / grow));
  return r + uShearSpread * s;
}

// Emission (rgb, per metre) and extinction (a, per metre) at point p. fp: pixel footprint [m].
vec4 sampleJet(vec3 p, float fp) {
  float s = -p.y;
  if (s < 0.0) return vec4(0.0);
  float r = length(p.xz);
  float re = uExitRadius;
  float x = s / uPlumeLength;
  float envelope = exp(-pow(x / 0.55, 1.6)) * (1.0 - smoothstep(0.72, 1.0, x));
  float R = boundary(s);

  float height = dot(uGround.xyz, p) + uGround.w;
  float stagnation = 0.0;
  if (uImpact > 0.0) {
    stagnation = uImpact * exp(-max(height, 0.0) / (0.8 * uImpactRadius));
    R *= 1.0 + 0.9 * stagnation;
  }

  // Turbulence, stretched along the flow (the exhaust moves far during one exposure).
  vec2 across = p.xz / re;
  float n1 = noiseAt(vec3(across.x * 0.075, s / re * 0.016 - uScrollA, across.y * 0.075) + vec3(uNoiseOffset.x, 0.0, uNoiseOffset.y));
  float n2 = noiseAt(vec3(across.x * 0.19, s / re * 0.055 - uScrollB, across.y * 0.19) + vec3(uNoiseOffset.y, 0.37, uNoiseOffset.x));
  float turbulence = 0.65 * n1 + 0.35 * n2;
  float rough = 0.05 + 0.3 * smoothstep(0.04, 0.55, x); // smooth at the lip, ragged far down
  float q = r / (R * max(0.35, 1.0 + rough * turbulence));
  if (q > 1.65) return vec4(0.0);

  float soft = clamp(fp / R, 0.0, 0.6);
  float dilution = pow(re / max(R, re), mix(1.7, 1.35, uVacuum));
  float body = 1.0 - smoothstep(0.62 - soft, 1.12 + soft, q);
  float ring = exp(-sq((q - 0.93) / (0.17 + 0.16 * x + soft)));
  // Fine filaments in the shear layer, faded out where a pixel cannot resolve them.
  // They are keyed to the azimuth so that they survive integration along the line of sight.
  vec2 around = p.xz / max(r, 1e-3);
  float fine = noiseAt(vec3(around.x * 0.37, s / re * 0.012 - uScrollB, around.y * 0.37) + vec3(0.61, uNoiseOffset.x, uNoiseOffset.y));
  fine *= 1.0 - smoothstep(0.03, 0.14, fp / re);
  float flickerGain = 1.0 + 0.5 * rough * turbulence + 0.45 * fine * smoothstep(0.3, 0.9, q) + 0.035 * uFlicker;

  // Core gas: pale blue-violet at the exit, turning violet-pink as it mixes.
  vec3 coreColor = mix(vec3(0.24, 0.30, 1.0), vec3(0.62, 0.27, 0.72), smoothstep(0.03, 0.45, x));
  coreColor = mix(coreColor, vec3(0.20, 0.30, 0.85), uVacuum);
  vec3 emission = coreColor * (0.62 * body * envelope * dilution);
  // Shear layer: saturated blue-violet rim.
  emission += mix(vec3(0.10, 0.10, 1.0), vec3(0.45, 0.14, 0.7), smoothstep(0.1, 0.5, x))
            * (0.34 * ring * envelope * dilution * (1.0 + 1.1 * rough * n2));
  // Bright gas right below the lip.
  emission += vec3(0.75, 0.72, 1.0) * (0.9 * exp(-s / (1.1 * re)) * (1.0 - smoothstep(0.5, 1.05, q)));

  // Shock cells: oblique shocks converge to a bright node, which glows downstream and fades.
  vec3 shock = vec3(0.0);
  if (uDiamond > 0.001) {
    float v = s / uCellLength - 0.62; // node k sits at v = k
    float k = floor(v + 0.5);
    float d = v - k;                  // cells from the nearest node, -0.5..0.5
    float strength = uDiamond * exp(-max(k, 0.0) / 2.9) * (1.0 - smoothstep(0.52, 0.82, x)) * dilution;
    // Around the axis the surfaces are rippled, more in later cells, so no node is a true circle.
    vec2 spoke = p.xz / max(r, 1e-3);
    float ripple = noiseAt(vec3(spoke.x * 0.23, 0.21 * k + uScrollA, spoke.y * 0.23) + vec3(uNoiseOffset.y, 0.5, uNoiseOffset.x));
    float rn = r / R * (1.0 + 0.07 * turbulence * min(max(k, 0.0), 3.0) / 3.0
                        + (0.2 + 0.07 * clamp(k, 0.0, 3.0)) * ripple);
    // Features narrower than a pixel or than the march step are widened, keeping their total light.
    float blur = 0.5 * gAxialStep / uCellLength;
    float fa = max(fp / uCellLength, blur);
    float fr = fp / R;
    // Hot gas inside a cell is mottled; faded out where a pixel cannot resolve it.
    float mottle = noiseAt(vec3(across.x * 0.42, s / re * 0.09 - uScrollB, across.y * 0.42) + vec3(0.3, uNoiseOffset.x, uNoiseOffset.y));
    mottle = 1.0 + 0.75 * mottle * (1.0 - smoothstep(0.1, 0.45, fp / re));
    if (k >= 0.0) {
      // Filled diamond: widest just behind the node, pointed at both ends.
      float halfLength = d < 0.0 ? 0.17 : 0.36;
      float along = clamp(1.0 - abs(d) / (halfLength + fa), 0.0, 1.0);
      float width = 0.06 + 0.56 * along;
      float fill = 1.0 - smoothstep(width * 0.55, width + 0.03 + fr, rn);
      // The glow lies along the shock surfaces more than in the middle of the cell.
      float heat = fill * along * sqrt(along) * (d < 0.0 ? 0.8 : 1.0) * (0.45 + 0.75 * smoothstep(0.15, 0.85, rn / width));
      // The Mach disk: thin, brightest toward its edge, where the oblique shocks meet it.
      float edge = exp(-sq((rn - 0.21) / (0.065 + fr)));
      float disk = exp(-sq(d / (0.04 + fa))) * (1.0 - smoothstep(0.2, 0.31 + fr, rn)) * (0.5 + 0.85 * edge)
                 * (0.04 + fp / uCellLength) / (0.04 + fa);
      vec3 hot = mix(vec3(0.86, 0.40, 1.0), vec3(1.0, 0.76, 0.66), smoothstep(0.1, 0.75, heat));
      shock += (hot * (6.2 * heat) + vec3(1.0, 0.84, 0.76) * (5.0 * disk)) * (strength * mottle);
      body *= 1.0 + 0.3 * heat;
    }
    // Shock surfaces joining one node to the next (a diamond lattice seen from the side).
    float cone = 0.14 + 1.5 * abs(d);
    float line = exp(-sq((rn - cone) / (0.055 + fr))) * (1.0 - smoothstep(0.85, 1.05, rn));
    shock += vec3(0.58, 0.42, 1.0) * (1.15 * line * uDiamond * exp(-max(k, 0.0) / 3.0) * envelope * dilution);
    shock *= mix(1.0, ${SHOCK_END_ON_GAIN.toFixed(2)}, gEndOn);
    emission += shock;
  }

  // Fuel-rich exhaust burning in the air: ragged orange-pink mixing layer and tail.
  float burnZone = smoothstep(0.16, 0.55, x) * (1.0 - smoothstep(0.78, 1.0, x));
  float puffs = max(0.0, 0.55 + 1.5 * n1 + 0.7 * n2);
  float burnShape = exp(-sq((q - 0.75) / 0.42));
  emission += vec3(1.0, 0.33, 0.12) * (0.30 * uAfterburn * burnZone * burnShape * puffs * sqrt(dilution));

  emission *= flickerGain * uIntensity * (1.0 + 1.1 * stagnation);
  emission /= 2.0 * re; // scale free: the same brightness across any nozzle size
  float extinction = (0.19 * body + 0.06 * ring) * envelope * dilution * sqrt(max(uIntensity, 0.0)) / (2.0 * re);
  // The shock structure's own absorption, so that its radiance along any path saturates.
  extinction += dot(shock, vec3(0.2126, 0.7152, 0.0722)) * flickerGain * uIntensity
              / (2.0 * re * ${SHOCK_SOURCE_LIMIT.toFixed(2)});
  return vec4(emission, extinction);
}

void main() {
  // From outside draw only the near faces (so geometry in front hides the plume), from inside the far ones.
  if (!gl_FrontFacing && uInside < 0.5) discard;
  vec3 dir = normalize(vLocal - uCamLocal);
  // Restart the ray near the plume: at kilometre range the cone equation would lose float precision.
  float shift = max(0.0, dot(vec3(0.0, -0.5 * uLength, 0.0) - uCamLocal, dir) - (uLength + uBoundEnd));
  vec3 o = uCamLocal + dir * shift;
  float t0 = -shift, t1 = 1e5;
  clipHalfSpace(-o.y, -dir.y, t0, t1);
  clipHalfSpace(o.y + uLength, dir.y, t0, t1);
  float slope = (uBoundEnd - uBoundTop) / uLength;
  clipCone(o.xz, dir.xz, uBoundTop - slope * o.y, -slope * dir.y, t0, t1);
  if (uImpact > 0.0) clipHalfSpace(dot(uGround.xyz, o) + uGround.w, dot(uGround.xyz, dir), t0, t1);
  if (t1 <= t0) discard;

  float span = t1 - t0;
  float count = clamp(ceil(span / (0.22 * uExitRadius)), min(12.0, uMaxSteps), uMaxSteps);
  float dt = span / count;
  gEndOn = smoothstep(0.65, 0.98, abs(dir.y));
  gAxialStep = dt * abs(dir.y);
  float jitter = pixelJitter();
  vec3 color = vec3(0.0);
  float transmittance = 1.0;
  for (int i = 0; i < ${MARCH_LIMIT}; i++) {
    if (float(i) >= count || transmittance < 0.02) break;
    float t = t0 + (float(i) + jitter) * dt;
    vec4 m = sampleJet(o + dir * t, uPixelAngle * (t + shift));
    float absorbed = exp(-m.a * dt);
    // Exact integral of a constant emitting, absorbing segment.
    float weight = m.a * dt > 1e-4 ? (1.0 - absorbed) / m.a : dt;
    color += m.rgb * (transmittance * weight);
    transmittance *= absorbed;
  }
  gl_FragColor = vec4(color, 1.0 - transmittance); // premultiplied
  #include <logdepthbuf_fragment>
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

// Wall jet: a thin disk of gas spreading along the ground from the impact point. The mesh sits at the
// impact point; its own y axis is the ground normal.
export const WALL_VERTEX = /* glsl */`
#include <common>
#include <logdepthbuf_pars_vertex>
uniform vec4 uGround;
uniform float uSpreadRadius; // [m], equals the uniform mesh scale
uniform float uWallHeight;   // [m]
varying vec3 vDisk;          // [m] x, z along the ground, y height
varying vec3 vCamDisk;
uniform vec3 uCamRel;        // camera relative to the impact point, group frame [m]
void main() {
  vec3 n = uGround.xyz;
  vec3 t1 = normalize(cross(n, abs(n.z) < 0.9 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0)));
  vec3 t2 = cross(t1, n);
  vDisk = vec3(position.x * uSpreadRadius, position.y * uWallHeight, position.z * uSpreadRadius);
  vCamDisk = vec3(dot(uCamRel, t1), dot(uCamRel, n), dot(uCamRel, t2));
  vec3 local = t1 * vDisk.x + n * vDisk.y + t2 * vDisk.z;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(local / uSpreadRadius, 1.0);
  #include <logdepthbuf_vertex>
}`;

export const WALL_FRAGMENT = /* glsl */`
#include <common>
#include <logdepthbuf_pars_fragment>
uniform float uSpreadRadius;
uniform float uWallHeight;
uniform float uImpact;
uniform float uImpactRadius;
uniform float uIntensity;
uniform float uAfterburn;
varying vec3 vDisk;
varying vec3 vCamDisk;
${MARCH_COMMON}

vec4 sampleWall(vec3 p) {
  float h = p.y;
  float rho = length(p.xz);
  float ri = uImpactRadius;
  if (rho >= uSpreadRadius || h < 0.0) return vec4(0.0);
  vec2 around = p.xz / max(rho, 1e-3);
  // The front is ragged: some directions run further than others.
  float reach = 0.78 + 0.22 * noiseAt(vec3(around.x * 0.3, rho / uExitRadius * 0.01 - uScrollA, around.y * 0.3) + vec3(0.2, 0.8, 0.4)) * 1.6;
  float edge = 1.0 - smoothstep(0.4, 1.0, rho / (uSpreadRadius * clamp(reach, 0.55, 1.0)));
  if (edge <= 0.0) return vec4(0.0);
  float n1 = noiseAt(vec3(around.x * 0.21, rho / uExitRadius * 0.03 - uScrollA, around.y * 0.21) + vec3(uNoiseOffset.x, 0.5, uNoiseOffset.y));
  float n2 = noiseAt(vec3(around.x * 0.43, rho / uExitRadius * 0.09 - uScrollB, around.y * 0.43) + vec3(uNoiseOffset.y, 0.2, uNoiseOffset.x));
  float thickness = (0.22 * ri + 0.075 * max(rho - ri, 0.0)) * max(0.35, 1.0 + 0.7 * n1);
  float layer = exp(-h / thickness) * (1.0 - smoothstep(0.6, 1.0, h / uWallHeight));
  float flux = rho < ri ? 0.35 + 0.65 * rho / ri : pow(ri / rho, 1.25);
  float streaks = max(0.0, 0.75 + 1.5 * n1 + 1.0 * n2);
  vec3 tint = mix(vec3(0.55, 0.42, 1.0), vec3(1.0, 0.36, 0.13), smoothstep(1.0, 3.5, rho / ri) * uAfterburn);
  float amount = layer * flux * edge * streaks * uImpact * uIntensity * (1.0 + 0.035 * uFlicker);
  return vec4(tint * (1.15 * amount) / (2.0 * uExitRadius), 0.12 * amount / (2.0 * uExitRadius));
}

void main() {
  if (!gl_FrontFacing && uInside < 0.5) discard;
  vec3 dir = normalize(vDisk - vCamDisk);
  float shift = max(0.0, dot(-vCamDisk, dir) - 2.0 * (uSpreadRadius + uWallHeight));
  vec3 o = vCamDisk + dir * shift;
  float t0 = -shift, t1 = 1e5;
  clipHalfSpace(o.y, dir.y, t0, t1);
  clipHalfSpace(uWallHeight - o.y, -dir.y, t0, t1);
  clipCone(o.xz, dir.xz, uSpreadRadius, 0.0, t0, t1);
  if (t1 <= t0) discard;
  float span = t1 - t0;
  float count = clamp(ceil(span / (0.5 * uImpactRadius)), 8.0, max(8.0, 0.6 * uMaxSteps));
  float dt = span / count;
  float jitter = pixelJitter();
  vec3 color = vec3(0.0);
  float transmittance = 1.0;
  for (int i = 0; i < ${MARCH_LIMIT}; i++) {
    if (float(i) >= count || transmittance < 0.02) break;
    vec4 m = sampleWall(o + dir * (t0 + (float(i) + jitter) * dt));
    float absorbed = exp(-m.a * dt);
    float weight = m.a * dt > 1e-4 ? (1.0 - absorbed) / m.a : dt;
    color += m.rgb * (transmittance * weight);
    transmittance *= absorbed;
  }
  gl_FragColor = vec4(color, 1.0 - transmittance);
  #include <logdepthbuf_fragment>
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;
