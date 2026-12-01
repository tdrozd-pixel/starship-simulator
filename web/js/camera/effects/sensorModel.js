// Camera sensor model: video size, exposure, lens, noise and compression parameters.
// Pure module: no three, no DOM. All constants are visual estimates; no real camera or video link data
// is used. sensorShaders.js injects these constants into GLSL, so this file is their single source.

import { clamp, smoothstep } from './plumeShape.js';

export const SENSOR = Object.freeze({
  maxVideoHeight: 540, // [px] catalog camera height; larger viewports are upscaled
  samples: 4, // MSAA samples of the scene target
  bloomLevels: 5,
  bloomMix: 0.03, // share of light scattered by the lens (more lifts the shadows and flattens daylight)
  bloomRadius: 0.85, // weight of each wider bloom level
});

export const EXPOSURE = Object.freeze({
  key: 0.25, // metered luminance that gets exposure 1 (sunlit ground and concrete in this scene)
  compensation: 0.5, // 0 = fixed exposure, 1 = every scene forced to the key
  weightFloor: 0.02, // [scene linear] metering weight of a black pixel (see meterLog2Luminance)
  highlightLow: 1.1, // [scene linear] luminance where a pixel starts to count as a highlight
  highlightHigh: 3.5, // [scene linear] luminance counting fully
  highlightStrength: 5.0, // how hard highlights filling the frame pull exposure down
  min: 0.28,
  max: 1.8,
});

// The metered brightness: the log2 of luminance averaged with weight (luminance + weightFloor), so that
// the lit parts of the picture count for more than the dark ones. A daylight view with a black heat
// shield or a shaded engine bay across it keeps the ground at its normal brightness instead of washing it
// out, while a picture that is dark all over still meters dark. A flat picture meters as its own value.
export function meterLog2Luminance(luminances) {
  let sum = 0, weights = 0;
  for (const lum of luminances) {
    const weight = lum + EXPOSURE.weightFloor;
    sum += weight * Math.log2(lum + 0.001);
    weights += weight;
  }
  return weights > 0 ? sum / weights : Math.log2(0.001);
}

// Exposure multiplier from this frame's metering only (no adaptation over time, by design).
//   meanLog2Luminance: meterLog2Luminance() of the frame; highlightFraction: 0..1.
export function computeExposure(meanLog2Luminance, highlightFraction) {
  const avg = Math.pow(2, meanLog2Luminance);
  const base = Math.pow(EXPOSURE.key / Math.max(avg, 1e-4), EXPOSURE.compensation);
  return clamp(base / (1 + EXPOSURE.highlightStrength * clamp(highlightFraction, 0, 1)), EXPOSURE.min, EXPOSURE.max);
}

// Size [px] of the simulated video picture for a viewport in CSS pixels. Writes out.width/height.
export function videoSize(out, widthCss, heightCss, pixelRatio, maxHeight = SENSOR.maxVideoHeight) {
  const w = Math.max(1, widthCss * pixelRatio), h = Math.max(1, heightCss * pixelRatio);
  const scale = Math.min(1, maxHeight / h);
  out.width = Math.max(16, 2 * Math.round(w * scale / 2));
  out.height = Math.max(16, 2 * Math.round(h * scale / 2));
  return out;
}

// Lens look from the vertical field of view [deg]: wide onboard lenses distort, long lenses do not.
export function lensParams(out, vfovDeg) {
  const wide = smoothstep(25, 75, vfovDeg);
  out.barrel = 0.075 * wide;
  out.vignette = 0.12 + 0.2 * wide; // fraction of light lost in the corners
  out.chroma = 0.0006 + 0.0016 * wide; // relative red/blue magnification difference at the corners
  return out;
}

// Source radius sampled for output radius r (both normalized so the corner is 1). The corners map to
// the corners, so barrel distortion never samples outside the rendered picture.
export function distortRadius(r, barrel) { return r * (1 + barrel * r * r) / (1 + barrel); }

export const NOISE = Object.freeze({
  read: 0.0016, // [scene linear] signal independent noise
  shot: 0.0065, // noise per sqrt(signal)
  chroma: 0.55, // colour noise relative to luma noise
});

// Codec damage for a link quality in 0..1 (1 = clean). Writes into `out`. Steps are in encoded
// (display) value units.
export function compressionParams(out, linkQuality) {
  const q = Number.isFinite(linkQuality) ? clamp(linkQuality, 0, 1) : 1;
  const d = 1 - q;
  out.detailStep = 0.006 + 0.3 * d * d; // quantization of detail inside a block
  out.dcStep = 1 / 255 + 0.07 * d * d * d; // quantization of block averages (banding)
  out.chromaBlend = 0.15 + 0.85 * smoothstep(0.05, 0.6, d); // colour pulled to the block colour
  out.coarseFraction = smoothstep(0.35, 1.0, d) * 0.6; // macroblocks that lose all detail
  out.displaceFraction = smoothstep(0.5, 1.0, d) * 0.12; // macroblocks copied from the wrong place
  out.smearFraction = smoothstep(0.55, 1.0, d) * 0.24; // macroblock rows with a smeared run
  return out;
}
