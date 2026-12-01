// What the camera viewer shows and where: position presets, the view in the URL, the tile grid and the
// render resolution. Pure module.

// 'all' plus the preset names of the camera catalog (docs/protocol/camera_stream.md).
export const PRESETS = Object.freeze(['all', 'flight', 'prop', 'gnc', 'struct']);

// Tallest video picture [px] a tile is rendered at, per quality level. The catalog cameras are 540 high.
export const QUALITY = Object.freeze({ high: 540, medium: 360, low: 270 });
export const DEFAULT_QUALITY = 'high';
export const MAX_PIXEL_RATIO = 2;

export function camerasForPreset(cameras, preset) {
  return preset === 'all' ? cameras.slice() : cameras.filter((c) => c.presets.includes(preset));
}

// query: location.search. Unknown values fall back to the defaults. `camera` (single view) is checked
// against the catalog by resolveCamera, since the catalog arrives later.
export function parseViewQuery(query) {
  const p = new URLSearchParams(query);
  const preset = String(p.get('preset') || 'all').toLowerCase();
  const quality = p.get('quality');
  return {
    preset: PRESETS.includes(preset) ? preset : 'all',
    camera: p.get('camera') || null,
    embed: p.get('embed') === '1',
    quality: quality && Object.hasOwn(QUALITY, quality) ? quality : DEFAULT_QUALITY,
  };
}

// The query string that reflects `view`, keeping parameters this function does not own.
export function viewQuery(view, query = '') {
  const p = new URLSearchParams(query);
  const set = (key, value) => { if (value === null) p.delete(key); else p.set(key, value); };
  set('preset', view.preset === 'all' ? null : view.preset);
  set('camera', view.camera);
  set('embed', view.embed ? '1' : null);
  set('quality', view.quality === DEFAULT_QUALITY ? null : view.quality);
  const s = p.toString();
  return s ? '?' + s : '';
}

// The catalog entry shown alone, or null for the grid.
export function resolveCamera(cameras, id) { return cameras.find((c) => c.id === id) || null; }

// Equal tiles of the picture shape `aspect` (width / height) for n cameras, as large as they fit into
// width x height, centred. Integer CSS pixels, top-left origin. All tiles have the same size, so the
// sensor pass shares one set of render targets.
export function gridRects(n, width, height, aspect = 16 / 9, gap = 4) {
  if (n < 1) return [];
  let best = null;
  for (let columns = 1; columns <= n; columns++) {
    const rows = Math.ceil(n / columns);
    const w = Math.min((width - gap * (columns - 1)) / columns, ((height - gap * (rows - 1)) / rows) * aspect);
    if (!best || w > best.w) best = { columns, rows, w };
  }
  const w = Math.max(1, Math.floor(best.w));
  const h = Math.max(1, Math.floor(w / aspect));
  const top = Math.max(0, Math.floor((height - best.rows * h - gap * (best.rows - 1)) / 2));
  return Array.from({ length: n }, (_, i) => {
    const row = Math.floor(i / best.columns);
    const inRow = Math.min(best.columns, n - row * best.columns); // a short last row is centred
    const left = Math.max(0, Math.floor((width - inRow * w - gap * (inRow - 1)) / 2));
    return { x: left + (i % best.columns) * (w + gap), y: top + row * (h + gap), width: w, height: h };
  });
}

// Renderer pixel ratio that draws a tile `tileHeight` CSS pixels high at no more than the quality
// level's picture height, and never above the display's own resolution.
export function pixelRatioFor(devicePixelRatio, tileHeight, quality) {
  const device = Math.min(MAX_PIXEL_RATIO, devicePixelRatio > 0 ? devicePixelRatio : 1);
  return Math.min(device, QUALITY[quality] / Math.max(1, tileHeight));
}
