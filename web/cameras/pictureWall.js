// All camera tiles drawn on one canvas with one WebGLRenderer (js/camera/cameraRenderer.js).
//
// With preserveDrawingBuffer the canvas keeps its content between browser frames, so only the tiles
// whose picture changed are drawn: the two video links deliver at different instants, and without it
// every delivery would redraw every tile (about twice the work). A tile that is not drawn keeps its
// pixels, so a frozen picture is exactly still. Pictures are identified by the serial of the held frame.
//
// preserve = false keeps the canvas unpreserved and redraws every tile when any picture changes; it
// exists to compare the two policies on a given machine (?preserve=0).
import * as THREE from 'three';
import { createWorld } from '../js/world.js';
import { createCameraRenderer } from '../js/camera/cameraRenderer.js';
import { createPlume } from '../js/camera/effects/plumes.js';
import { createSensorPass } from '../js/camera/effects/sensorPass.js';
import { pixelRatioFor } from '../js/camera/feed/layout.js';

const NOTHING = 0; // picture id of "no picture"; held frame serials start at 1
const UNDRAWN = -1;
const ASSET_TIMEOUT = 15000; // [ms] pictures start without a model or imagery that has not loaded by then

// What the browser can do: {webgl2, floatTargets}. Uses a throwaway context.
export function probeGraphics() {
  const gl = document.createElement('canvas').getContext('webgl2');
  if (!gl) return { webgl2: false, floatTargets: false };
  const floatTargets = !!(gl.getExtension('EXT_color_buffer_float') || gl.getExtension('EXT_color_buffer_half_float'));
  gl.getExtension('WEBGL_lose_context')?.loseContext();
  return { webgl2: true, floatTargets };
}

// options: canvas, preserve, sensor (use the camera sensor pass; needs float render targets),
// baseUrl, onNote(text), onReady().
// Throws if no WebGL2 renderer can be created.
export function createPictureWall({ canvas, preserve = true, sensor = true, baseUrl = '../', onNote, onReady }) {
  // The sensor pass multisamples its own scene target; antialiasing the canvas as well would only cost.
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: !sensor, preserveDrawingBuffer: preserve });
  const world = createWorld(renderer, { createPlume, pinsWithModel: true, baseUrl });
  const sensorPass = sensor ? createSensorPass(renderer) : null;
  let views = null;
  let ready = false;

  const note = (what) => (e) => onNote(what + (e && e.message ? ': ' + e.message : ''));
  let timer = 0;
  const finish = () => {
    if (ready) return;
    ready = true;
    clearTimeout(timer);
    invalidate();
    onReady();
  };
  // Pictures wait for the model and imagery so that a held picture does not change under the viewer.
  Promise.allSettled([
    world.loadShipModel().catch(note('Ship model not loaded, plain vehicle shown')),
    world.loadGroundImagery()
      .then((m) => { if (!m) onNote('No ground imagery (web/data/ground)'); })
      .catch(note('Ground imagery not loaded')),
  ]).then(() => { invalidate(); finish(); });
  timer = setTimeout(finish, ASSET_TIMEOUT);

  let tiles = []; // {camera, rect}
  let drawn = []; // picture id on the canvas, per tile
  let size = { width: 1, height: 1, ratio: 1 };
  let sizeDirty = true;
  let fullRedraw = true;
  const info = { frameSeq: 0, cameraIndex: 0, linkQuality: 1 };
  const counters = { passes: 0, tileDraws: 0, tileClears: 0, fullRedraws: 0 };
  const drawsByCamera = {};

  function invalidate() { fullRedraw = true; }

  // A new hello: tower, catch pins and camera catalog.
  function setHello(hello) {
    world.setHello(hello);
    views = createCameraRenderer({ renderer, world, catalog: hello.cameras, sensorPass });
    invalidate();
  }

  // Stage size [CSS px], the shown tiles and the device's pixel ratio.
  function setLayout(width, height, nextTiles, devicePixelRatio, quality) {
    const tileHeight = nextTiles.length ? nextTiles[0].rect.height : height;
    const ratio = pixelRatioFor(devicePixelRatio, tileHeight, quality);
    const w = Math.max(1, width), h = Math.max(1, height);
    if (w !== size.width || h !== size.height || ratio !== size.ratio) {
      size = { width: w, height: h, ratio };
      sizeDirty = true;
    }
    tiles = nextTiles;
    drawn = tiles.map(() => UNDRAWN);
    invalidate();
  }

  function drawTile(i, held) {
    const { camera, rect } = tiles[i];
    if (!held) {
      views.clear(rect);
      counters.tileClears++;
      return;
    }
    info.frameSeq = held.frame.frameSeq;
    info.cameraIndex = camera.index;
    info.linkQuality = held.quality;
    views.renderView(camera.id, held.frame.sample, rect, info);
    counters.tileDraws++;
    drawsByCamera[camera.id] = (drawsByCamera[camera.id] || 0) + 1;
  }

  // held[i]: the frame record tile i must show, or null for no picture. Draws what differs from the
  // canvas, in this task. Returns the number of tiles drawn or cleared.
  function draw(held) {
    if (!views || !ready) return 0;
    if (sizeDirty) {
      renderer.setPixelRatio(size.ratio);
      renderer.setSize(size.width, size.height, false);
      sizeDirty = false;
      fullRedraw = true;
    }
    let changed = fullRedraw;
    for (let i = 0; !changed && i < tiles.length; i++) changed = (held[i] ? held[i].serial : NOTHING) !== drawn[i];
    if (!changed) return 0;
    const all = fullRedraw || !preserve;
    if (all) {
      views.clear();
      counters.fullRedraws++;
    }
    let count = 0;
    for (let i = 0; i < tiles.length; i++) {
      const id = held[i] ? held[i].serial : NOTHING;
      if (!all && id === drawn[i]) continue;
      if (!(all && !held[i])) drawTile(i, held[i]); // a full clear already left "no picture"
      drawn[i] = id;
      count++;
    }
    fullRedraw = false;
    counters.passes++;
    return count;
  }

  // Test hook: cost of drawing every shown tile once, waiting for the GPU after each pass (a one pixel
  // read). Returns times [ms] only.
  function benchmark(held, frames = 60) {
    const gl = renderer.getContext();
    const pixel = new Uint8Array(4);
    const sync = () => gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixel);
    for (let i = 0; i < 4; i++) { invalidate(); draw(held); } // warm up
    sync();
    let cpu = 0;
    const times = [];
    for (let i = 0; i < frames; i++) {
      invalidate();
      const t0 = performance.now();
      draw(held);
      cpu += performance.now() - t0;
      sync();
      times.push(performance.now() - t0);
    }
    times.sort((a, b) => a - b);
    return {
      tiles: held.filter(Boolean).length, frames, cpuMsMean: cpu / frames,
      msMean: times.reduce((a, b) => a + b, 0) / frames, msP95: times[Math.floor(0.95 * (frames - 1))],
      canvas: [renderer.domElement.width, renderer.domElement.height],
    };
  }

  function stats() {
    return {
      ready, ...counters, drawsByCamera: { ...drawsByCamera },
      canvas: [renderer.domElement.width, renderer.domElement.height], pixelRatio: size.ratio,
    };
  }

  return {
    setHello, setLayout, draw, benchmark, stats, isReady: () => ready, context: () => renderer.getContext(),
  };
}
