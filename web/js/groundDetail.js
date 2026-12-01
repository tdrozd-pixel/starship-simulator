// Fine detail for the ground near a low camera, where the aerial imagery (0.5 m per pixel at best) is only
// a smooth blur. One tileable texture built from a fixed seed, so every client draws the same ground. The
// GPU mipmaps and anisotropically filters it, so detail survives at grazing angles as far as the filter
// reaches and then averages away to the imagery's own colour. A VISUAL ESTIMATE of sand, low scrub and
// rough concrete: it is not surveyed site data and nothing in the sim reads it.
// Pure module: no three, no DOM.

export const DETAIL_SIZE = 512; // [texels] square

// Channels of the RGBA texture. Every one but SCRUB is centred on 0.5; SCRUB is a 0..1 patch mask whose
// mean is returned by groundDetail() so that the shader can keep it zero mean too.
export const DETAIL_CHANNEL = Object.freeze({ GRAIN: 0, SCRUB: 1, RELIEF: 2, MOTTLE: 3 });

function hash(x, y, seed) {
  let h = Math.imul(x | 0, 0x27d4eb2d) ^ Math.imul(y | 0, 0x165667b1) ^ Math.imul(seed | 0, 0x9e3779b1);
  h = Math.imul(h ^ (h >>> 15), 0x85ebca6b);
  h = Math.imul(h ^ (h >>> 13), 0xc2b2ae35);
  return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
}

// Adds tileable value noise with `cell` texels per lattice cell (a divisor of the size), weighted.
function addNoise(field, size, cell, weight, seed) {
  const period = size / cell;
  const lattice = new Float32Array(period * period);
  for (let j = 0; j < period; j++) {
    for (let i = 0; i < period; i++) lattice[j * period + i] = hash(i, j, seed) - 0.5;
  }
  for (let y = 0; y < size; y++) {
    const gy = y / cell, j = Math.floor(gy), fy = gy - j, wy = fy * fy * (3 - 2 * fy);
    const row0 = (j % period) * period, row1 = ((j + 1) % period) * period;
    for (let x = 0; x < size; x++) {
      const gx = x / cell, i = Math.floor(gx), fx = gx - i, wx = fx * fx * (3 - 2 * fx);
      const i0 = i % period, i1 = (i + 1) % period;
      const top = lattice[row0 + i0] + (lattice[row0 + i1] - lattice[row0 + i0]) * wx;
      const bottom = lattice[row1 + i0] + (lattice[row1 + i1] - lattice[row1 + i0]) * wx;
      field[y * size + x] += weight * (top + (bottom - top) * wy);
    }
  }
}

function fractal(size, octaves, seed) {
  const field = new Float32Array(size * size);
  octaves.forEach(([cell, weight], i) => addNoise(field, size, cell, weight, seed + 31 * i));
  return field;
}

// Scales a field to zero mean and the given standard deviation (in place).
function normalize(field, deviation) {
  let sum = 0, squares = 0;
  for (const v of field) sum += v;
  const mean = sum / field.length;
  for (const v of field) squares += (v - mean) * (v - mean);
  const gain = deviation / (Math.sqrt(squares / field.length) || 1);
  for (let i = 0; i < field.length; i++) field[i] = (field[i] - mean) * gain;
  return field;
}

const byte = (v) => Math.max(0, Math.min(255, Math.round(255 * v)));

// sunX, sunZ: horizontal unit direction toward the sun in texture axes (u, v), for the baked relief.
// Returns {size, data (Uint8Array, RGBA), scrubMean (0..1)}.
export function groundDetail(sunX, sunZ, size = DETAIL_SIZE, seed = 0x6d1a) {
  const grain = normalize(fractal(size, [[2, 0.8], [4, 0.9], [8, 0.8], [16, 0.7], [64, 0.6]], seed), 0.15);
  const patches = normalize(fractal(size, [[4, 0.35], [8, 0.7], [16, 1.0], [64, 0.9]], seed + 1000), 1);
  // Heights of stones and tufts; the relief channel is their slope seen from the sun.
  const height = normalize(fractal(size, [[4, 0.45], [8, 1.0], [16, 1.1], [32, 0.9]], seed + 2000), 1);
  const mottle = normalize(fractal(size, [[32, 0.7], [64, 1.0], [128, 0.9]], seed + 3000), 0.14);
  const du = Math.round(3 * sunX), dv = Math.round(3 * sunZ);
  const relief = new Float32Array(size * size);
  for (let y = 0; y < size; y++) {
    for (let x = 0; x < size; x++) {
      const toSun = ((y + dv + size) % size) * size + ((x + du + size) % size);
      // Ground that falls away toward the sun faces it and is brighter.
      relief[y * size + x] = height[y * size + x] - height[toSun];
    }
  }
  normalize(relief, 0.16);

  const data = new Uint8Array(4 * size * size);
  let scrubSum = 0;
  for (let i = 0; i < size * size; i++) {
    const t = Math.max(0, Math.min(1, (patches[i] - 0.45) / 0.5)); // about a quarter of the area
    const scrub = byte(t * t * (3 - 2 * t));
    scrubSum += scrub;
    data[4 * i + DETAIL_CHANNEL.GRAIN] = byte(0.5 + grain[i]);
    data[4 * i + DETAIL_CHANNEL.SCRUB] = scrub;
    data[4 * i + DETAIL_CHANNEL.RELIEF] = byte(0.5 + relief[i]);
    data[4 * i + DETAIL_CHANNEL.MOTTLE] = byte(0.5 + mottle[i]);
  }
  return { size, data, scrubMean: scrubSum / (255 * size * size) };
}
