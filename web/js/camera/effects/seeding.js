// Deterministic seeding and time functions for the camera effects. Pure module: no three, no DOM.
// Everything here depends only on its arguments, so a frozen feed re-renders pixel identical.

// 32-bit integer finalizer (Murmur3 fmix32).
export function mix32(x) {
  let h = x >>> 0;
  h ^= h >>> 16;
  h = Math.imul(h, 0x85ebca6b);
  h ^= h >>> 13;
  h = Math.imul(h, 0xc2b2ae35);
  h ^= h >>> 16;
  return h >>> 0;
}

// Seed of the sensor noise and compression pattern of one frame of one camera.
export function frameSeed(frameSeq, cameraIndex) {
  return mix32((mix32((frameSeq >>> 0) ^ 0x9e3779b9) + Math.imul((cameraIndex >>> 0) + 1, 0x632be5ab)) >>> 0);
}

// Uniform value in [0, 1) for an integer key.
export function unitHash(key) { return mix32(key) / 4294967296; }

// Position in [0, period) of a pattern advected at `rate` units per second. Computed here in double
// precision so shaders never see a large time value. Negative and huge times are fine.
export function scrollPhase(time, rate, period) {
  const v = (time * rate) % period;
  return v < 0 ? v + period : v;
}

// Smooth value noise of sim time in [-1, 1], `rate` knots per second.
export function flicker(time, rate, salt) {
  const x = time * rate;
  const i = Math.floor(x);
  const f = x - i;
  const a = unitHash((i | 0) ^ Math.imul(salt | 0, 0x2c1b3c6d));
  const b = unitHash(((i + 1) | 0) ^ Math.imul(salt | 0, 0x2c1b3c6d));
  return 2 * (a + (b - a) * f * f * (3 - 2 * f)) - 1;
}

// How one of several plumes differs from its neighbours: a flicker salt and an offset into the noise
// volume (in texture periods, 0..1), from an integer seed such as the engine index.
export function plumeSeed(seed) {
  const s = Math.imul((seed >>> 0) + 1, 0x2545f491) >>> 0;
  return { salt: mix32(s) | 0, offsetU: unitHash(s ^ 0x68bc21eb), offsetV: unitHash(s ^ 0x02e5be93) };
}

// Tileable random volume for turbulence: size^3 bytes from a fixed seed.
export function noiseVolume(size, seed) {
  const data = new Uint8Array(size * size * size);
  for (let i = 0; i < data.length; i++) data[i] = mix32((i + Math.imul(seed | 0, 0x01000193)) >>> 0) >>> 24;
  return data;
}
