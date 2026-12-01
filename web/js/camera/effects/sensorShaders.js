// GLSL of the camera sensor pass. No three import. Every pass is a full-screen triangle drawn with a
// raw shader, so three adds no tone mapping or colour conversion. Constants come from sensorModel.js.
import { EXPOSURE, NOISE, SENSOR } from './sensorModel.js';

const f = (x) => (Number.isInteger(x) ? x + '.0' : String(x));

const HEADER = /* glsl */`
precision highp float;
precision highp int;
precision highp sampler2D;
in vec2 vUv;
out vec4 outColor;
const vec3 LUMA = vec3(0.2126, 0.7152, 0.0722);
// NaN and infinity from any scene material must not spread through the bloom chain.
vec3 safe(vec3 c) { return clamp(mix(c, vec3(0.0), vec3(isnan(c.r), isnan(c.g), isnan(c.b))), 0.0, 500.0); }
`;

export const FULLSCREEN_VERTEX = /* glsl */`
in vec3 position;
out vec2 vUv;
void main() { vUv = position.xy * 0.5 + 0.5; gl_Position = vec4(position.xy, 0.0, 1.0); }`;

// 13-tap downsample. The first level weights by inverse brightness so single hot pixels do not flicker.
export const DOWNSAMPLE_FRAGMENT = HEADER + /* glsl */`
uniform sampler2D uSource;
uniform vec2 uTexel;
uniform float uFirst;
vec3 tap(float x, float y) { return safe(texture(uSource, vUv + uTexel * vec2(x, y)).rgb); }
vec4 group(vec3 a, vec3 b, vec3 c, vec3 d) {
  vec3 m = 0.25 * (a + b + c + d);
  float w = mix(1.0, 1.0 / (1.0 + 0.12 * dot(m, LUMA)), uFirst);
  return vec4(m * w, w);
}
void main() {
  vec3 a = tap(-2.0, 2.0), b = tap(0.0, 2.0), c = tap(2.0, 2.0);
  vec3 d = tap(-2.0, 0.0), e = tap(0.0, 0.0), g = tap(2.0, 0.0);
  vec3 h = tap(-2.0, -2.0), i = tap(0.0, -2.0), j = tap(2.0, -2.0);
  vec3 k = tap(-1.0, 1.0), l = tap(1.0, 1.0), m = tap(-1.0, -1.0), n = tap(1.0, -1.0);
  vec4 sum = group(k, l, m, n) * 0.5;
  sum += group(a, b, d, e) * 0.125 + group(b, c, e, g) * 0.125;
  sum += group(d, e, h, i) * 0.125 + group(e, g, i, j) * 0.125;
  outColor = vec4(sum.rgb / sum.a, 1.0);
}`;

// Tent upsample, blended additively onto the next finer level.
export const UPSAMPLE_FRAGMENT = HEADER + /* glsl */`
uniform sampler2D uSource;
uniform vec2 uTexel;
uniform float uWeight;
vec3 tap(float x, float y) { return texture(uSource, vUv + uTexel * vec2(x, y)).rgb; }
void main() {
  vec3 s = tap(0.0, 0.0) * 4.0;
  s += (tap(-1.0, 0.0) + tap(1.0, 0.0) + tap(0.0, -1.0) + tap(0.0, 1.0)) * 2.0;
  s += tap(-1.0, -1.0) + tap(1.0, -1.0) + tap(-1.0, 1.0) + tap(1.0, 1.0);
  outColor = vec4(s * (uWeight / 16.0), 1.0);
}`;

// Meters the whole frame into one texel: the exposure multiplier. Mirrors meterLog2Luminance() and
// computeExposure().
export const METER_FRAGMENT = HEADER + /* glsl */`
uniform sampler2D uSource;
void main() {
  float logSum = 0.0, weights = 0.0, highlights = 0.0;
  for (int y = 0; y < 18; y++) {
    for (int x = 0; x < 32; x++) {
      float lum = dot(texture(uSource, (vec2(x, y) + 0.5) / vec2(32.0, 18.0)).rgb, LUMA);
      float weight = lum + ${f(EXPOSURE.weightFloor)};
      logSum += weight * log2(lum + 0.001);
      weights += weight;
      highlights += smoothstep(${f(EXPOSURE.highlightLow)}, ${f(EXPOSURE.highlightHigh)}, lum);
    }
  }
  float average = exp2(logSum / weights);
  float base = pow(${f(EXPOSURE.key)} / max(average, 0.0001), ${f(EXPOSURE.compensation)});
  float exposure = base / (1.0 + ${f(EXPOSURE.highlightStrength)} * highlights / 576.0);
  outColor = vec4(clamp(exposure, ${f(EXPOSURE.min)}, ${f(EXPOSURE.max)}), 0.0, 0.0, 1.0);
}`;

const HASH = /* glsl */`
uint pcg(uint v) {
  uint s = v * 747796405u + 2891336453u;
  uint w = ((s >> ((s >> 28u) + 4u)) ^ s) * 277803737u;
  return (w >> 22u) ^ w;
}
float hash(ivec2 p, uint salt) {
  return float(pcg(uint(p.x) + pcg(uint(p.y) + pcg(salt))) >> 8u) / 16777216.0;
}
`;

// Lens, exposure, sensor noise and tone curve: linear scene to the encoded camera picture.
export const DEVELOP_FRAGMENT = HEADER + HASH + /* glsl */`
uniform sampler2D uScene;
uniform sampler2D uBloom;
uniform sampler2D uExposure;
uniform vec2 uSize;        // video size [px]
uniform float uBarrel;
uniform float uVignette;
uniform float uChroma;
uniform float uBaseExposure;
uniform float uAces;
uniform uint uSeed;

// Same fit as three.js ACESFilmicToneMapping, so the picture matches a renderer that uses it.
vec3 aces(vec3 c) {
  const mat3 inM = mat3(0.59719, 0.07600, 0.02840, 0.35458, 0.90834, 0.13383, 0.04823, 0.01566, 0.83777);
  const mat3 outM = mat3(1.60475, -0.10208, -0.00327, -0.53108, 1.10813, -0.07276, -0.07367, -0.00605, 1.07602);
  c = inM * (c / 0.6);
  vec3 a = c * (c + 0.0245786) - 0.000090537;
  vec3 b = c * (0.983729 * c + 0.4329510) + 0.238081;
  return clamp(outM * (a / b), 0.0, 1.0);
}
// For scenes authored without tone mapping: unchanged up to the knee, then a soft shoulder that also
// bleaches bright colours toward white like a clipping sensor.
vec3 shoulder(vec3 c) {
  const float knee = 0.72;
  float peak = max(c.r, max(c.g, c.b));
  c = mix(c, vec3(peak), smoothstep(1.0, 6.0, peak) * 0.75);
  vec3 over = max(c - knee, 0.0);
  return min(c, vec3(knee)) + (1.0 - knee) * (1.0 - exp(-over / (1.0 - knee)));
}
vec3 toSrgb(vec3 c) { return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c)); }

vec2 lens(vec2 p, float scale) {
  // p: centred coordinates normalized so the corner has radius 1.
  float r2 = dot(p, p);
  return p * scale * (1.0 + uBarrel * r2) / (1.0 + uBarrel);
}

void main() {
  vec2 half_ = 0.5 * uSize / length(0.5 * uSize);
  vec2 p = (vUv * 2.0 - 1.0) * half_;
  float r2 = dot(p, p);
  vec2 uvG = 0.5 + 0.5 * lens(p, 1.0) / half_;
  vec2 uvR = 0.5 + 0.5 * lens(p, 1.0 + uChroma * r2) / half_;
  vec2 uvB = 0.5 + 0.5 * lens(p, 1.0 - uChroma * r2) / half_;
  vec3 scene = safe(vec3(texture(uScene, uvR).r, texture(uScene, uvG).g, texture(uScene, uvB).b));
  vec3 bloom = texture(uBloom, uvG).rgb;
  float exposure = texelFetch(uExposure, ivec2(0), 0).r * uBaseExposure;
  vec3 c = mix(scene, bloom, ${f(SENSOR.bloomMix)}) * exposure;
  c *= 1.0 - uVignette * r2 * r2 * 0.5 - uVignette * r2 * 0.5;

  // Sensor noise: more gain (a darker scene) means more noise. Fixed by the frame seed alone.
  ivec2 px = ivec2(gl_FragCoord.xy);
  float g1 = hash(px, uSeed) + hash(px, uSeed + 1u) - 1.0;
  ivec2 cp = px / 2;
  vec3 chromaNoise = vec3(hash(cp, uSeed + 2u), hash(cp, uSeed + 3u), hash(cp, uSeed + 4u)) - 0.5;
  chromaNoise -= vec3(dot(chromaNoise, LUMA));
  float gain = 0.45 + 0.55 * exposure;
  vec3 sigma = (${f(NOISE.read)} + ${f(NOISE.shot)} * sqrt(max(c, 0.0))) * gain;
  c += sigma * 2.45 * (g1 + ${f(NOISE.chroma)} * 2.0 * chromaNoise);
  c = max(c, 0.0);

  c = uAces > 0.5 ? aces(c) : shoulder(c);
  outColor = vec4(toSrgb(clamp(c, 0.0, 1.0)), 1.0);
}`;

// Mean of each 8x8 block of the developed picture (the codec's block averages).
export const BLOCK_FRAGMENT = HEADER + /* glsl */`
uniform sampler2D uSource;
uniform vec2 uSize;
void main() {
  vec2 origin = floor(gl_FragCoord.xy) * 8.0;
  vec3 sum = vec3(0.0);
  for (int y = 0; y < 4; y++) {
    for (int x = 0; x < 4; x++) sum += texture(uSource, (origin + vec2(x, y) * 2.0 + 1.0) / uSize).rgb;
  }
  outColor = vec4(sum / 16.0, 1.0);
}`;

// Video codec look, then scaling into the viewport. Damage is chosen by block position and frame seed;
// nothing refers to an earlier frame.
export const CODEC_FRAGMENT = HEADER + HASH + /* glsl */`
uniform sampler2D uPicture;
uniform sampler2D uBlocks;
uniform vec2 uSize;
uniform float uDetailStep;
uniform float uDcStep;
uniform float uChromaBlend;
uniform float uCoarseFraction;
uniform float uDisplaceFraction;
uniform float uSmearFraction;
uniform uint uSeed;

vec3 toYcc(vec3 c) { float y = dot(c, LUMA); return vec3(y, (c.b - y) / 1.8556, (c.r - y) / 1.5748); }
vec3 toRgb(vec3 c) {
  float r = c.x + 1.5748 * c.z, b = c.x + 1.8556 * c.y;
  return vec3(r, (c.x - LUMA.r * r - LUMA.b * b) / LUMA.g, b);
}
float sq(float x) { return x * x; }
vec3 blockMean(ivec2 block) {
  return texelFetch(uBlocks, clamp(block, ivec2(0), textureSize(uBlocks, 0) - 1), 0).rgb;
}

void main() {
  vec2 vp = vUv * uSize;                // video pixel coordinates
  ivec2 mb = ivec2(floor(vp / 16.0));   // macroblock
  vec2 at = vp;

  // Smear: a run of macroblocks in one row repeats a single line (a broken slice).
  bool smeared = false;
  ivec2 row = ivec2(0, mb.y);
  if (hash(row, uSeed + 11u) < uSmearFraction) {
    int width = int(ceil(uSize.x / 16.0));
    int start = int(hash(row, uSeed + 12u) * float(width));
    int run = 3 + int(hash(row, uSeed + 13u) * float(width));
    if (mb.x >= start && mb.x < start + run) {
      smeared = true;
      at.y = float(mb.y) * 16.0 + 15.5;
      at.x += floor((hash(row, uSeed + 14u) - 0.5) * 48.0);
    }
  }
  // Wrong motion vector: the macroblock shows picture from nearby.
  if (!smeared && hash(mb, uSeed + 21u) < uDisplaceFraction) {
    at += floor((vec2(hash(mb, uSeed + 22u), hash(mb, uSeed + 23u)) - 0.5) * 40.0);
  }
  at = clamp(at, vec2(0.5), uSize - 0.5);

  ivec2 block = ivec2(floor(at / 8.0));
  vec3 dc = toYcc(blockMean(block));
  vec3 pixel = toYcc(texture(uPicture, at / uSize).rgb);
  // 4:2:0 colour: one chroma sample per 2x2 pixels.
  vec3 chroma = toYcc(texture(uPicture, (floor(at / 2.0) * 2.0 + 1.0) / uSize).rgb);

  // A starved encoder fails in patches, so neighbouring macroblocks tend to go together.
  float clump = 0.15 + 1.7 * sq(hash(mb / ivec2(4, 2), uSeed + 30u));
  float coarse = step(hash(mb, uSeed + 31u), uCoarseFraction * clump);
  float starve = 0.4 + 1.4 * sq(hash(block, uSeed + 32u)); // the encoder spends bits unevenly
  float detailStep = uDetailStep * starve;
  float dcStep = uDcStep; // the same everywhere, so smooth areas band into contours

  if (coarse > 0.5) {
    // Whole macroblock reduced to its average.
    ivec2 base = (block / 2) * 2;
    dc = toYcc(0.25 * (blockMean(base) + blockMean(base + ivec2(1, 0)) + blockMean(base + ivec2(0, 1)) + blockMean(base + ivec2(1, 1))));
  }
  float residual = pixel.x - dc.x;
  // Dead-zone quantization: faint detail disappears, strong edges survive roughly.
  residual = sign(residual) * floor(abs(residual) / detailStep + 0.4) * detailStep;
  if (coarse > 0.5) residual *= 0.15;
  float y = floor(dc.x / dcStep + 0.5) * dcStep + residual;
  vec2 cbcr = mix(chroma.yz, dc.yz, max(uChromaBlend, coarse));
  cbcr = floor(cbcr / (0.5 * dcStep) + 0.5) * (0.5 * dcStep);
  outColor = vec4(clamp(toRgb(vec3(y, cbcr)), 0.0, 1.0), 1.0);
}`;
