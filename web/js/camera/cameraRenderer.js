// Draws any catalog camera of the shared scene (world.js) into a viewport of one WebGLRenderer.
// Several cameras share the renderer: each is drawn with its own viewport and scissor.
//
// A view is drawn from the sample passed for it and nothing else: no smoothing, no history, no browser
// clock. The same camera, sample, rectangle and frame info give the same picture, so a frozen feed is
// completely still. The scene is re-posed for every view, so cameras on different video links can be
// drawn from different frames in the same pass.
//
// With the renderer's default preserveDrawingBuffer = false the canvas is not kept between browser
// frames, so a client that redraws any tile must redraw every tile of the canvas in the same task.
import * as THREE from 'three';
import { validateCatalog, createPose, cameraPose, shadowFocus, fitPicture } from './pose.js';
import { createPlumeLight } from './effects/plumeLight.js';

// options:
//   renderer    THREE.WebGLRenderer, configured with world.js configureRenderer
//   world       createWorld() result (build the tower with world.setHello first). Its vehicle's plume
//               light is replaced by the effects one (effects/plumeLight.js), so a world used for cameras
//               is lit by that light only. renderView poses it from the sample of the view it draws.
//   catalog     camera objects as in docs/protocol/camera_stream.md
//   sensorPass  optional {render(scene, camera, viewport, info), dispose()}, or null for direct drawing.
//               viewport is in CSS pixels with three's bottom-left origin.
export function createCameraRenderer({ renderer, world, catalog, sensorPass = null }) {
  const why = validateCatalog(catalog);
  if (why) throw new Error('camera catalog: ' + why);
  world.vehicle.usePlumeLight(createPlumeLight);

  const cameras = new Map();
  for (const entry of catalog) {
    const camera = new THREE.PerspectiveCamera(entry.vfovDeg, entry.width / entry.height, entry.near, entry.far);
    cameras.set(entry.id, { entry, camera });
  }

  const pose = createPose();
  const focus = { center: [0, 0, 0], radius: 1 };
  const picture = { x: 0, y: 0, width: 0, height: 0 };
  const viewport = { x: 0, y: 0, width: 0, height: 0 };
  const size = new THREE.Vector2();
  const black = new THREE.Color(0, 0, 0);
  const savedClear = new THREE.Color();
  let pass = sensorPass;

  function entryOf(id) {
    const c = cameras.get(id);
    if (!c) throw new Error('unknown camera ' + id);
    return c;
  }

  // rect is in CSS pixels from the canvas's TOP left (as the DOM measures); three counts from the bottom.
  function toViewport(rect) {
    renderer.getSize(size);
    viewport.x = rect.x;
    viewport.y = size.y - rect.y - rect.height;
    viewport.width = rect.width;
    viewport.height = rect.height;
    return viewport;
  }

  // Paints a rectangle (top-left CSS pixels) black, or the whole canvas without one.
  function clear(rect) {
    renderer.getClearColor(savedClear);
    const alpha = renderer.getClearAlpha();
    if (rect) {
      const v = toViewport(rect);
      renderer.setScissor(v.x, v.y, v.width, v.height);
      renderer.setScissorTest(true);
    } else {
      renderer.setScissorTest(false);
    }
    renderer.setClearColor(black, 1);
    renderer.clear();
    renderer.setClearColor(savedClear, alpha);
    renderer.setScissorTest(false);
  }

  // Poses the camera of catalog entry `id` for a sample. Returns the three.js camera.
  function poseCamera(id, sample) {
    const { entry, camera } = entryOf(id);
    cameraPose(entry, sample, pose);
    camera.position.set(pose.position[0], pose.position[1], pose.position[2]);
    camera.up.set(pose.up[0], pose.up[1], pose.up[2]);
    camera.lookAt(pose.target[0], pose.target[1], pose.target[2]);
    camera.updateMatrixWorld(true);
    return camera;
  }

  // Draws one camera, letterboxed to its picture shape inside `rect` (top-left CSS pixels).
  // info: {frameSeq, cameraIndex, linkQuality} for the sensor pass; cameraIndex defaults to the
  // catalog index. Returns the rectangle the picture covers (top-left CSS pixels, reused object).
  function renderView(id, sample, rect, info = {}) {
    const { entry } = entryOf(id);
    fitPicture(rect, entry.width, entry.height, picture);
    world.apply(sample);
    const camera = poseCamera(id, sample);
    world.prepareView(camera, shadowFocus(entry, sample, focus));
    const v = toViewport(picture);
    if (pass) {
      pass.render(world.scene, camera, v, {
        time: sample.time ?? sample.simTime ?? 0,
        frameSeq: info.frameSeq ?? 0,
        cameraIndex: info.cameraIndex ?? entry.index,
        linkQuality: info.linkQuality ?? 1,
      });
    } else {
      renderer.setViewport(v.x, v.y, v.width, v.height);
      renderer.setScissor(v.x, v.y, v.width, v.height);
      renderer.setScissorTest(true);
      renderer.render(world.scene, camera);
      renderer.setScissorTest(false);
    }
    return picture;
  }

  // Swaps the sensor pass (null draws directly). The previous pass is not disposed.
  function setSensorPass(next) { pass = next; }

  function dispose() {
    if (pass && pass.dispose) pass.dispose();
    pass = null;
    cameras.clear();
  }

  return { renderView, poseCamera, clear, setSensorPass, dispose };
}
