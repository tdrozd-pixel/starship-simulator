// Draws a three.js scene as a simulated onboard video camera would deliver it: HDR scene, exposure
// metered from that same frame, lens bloom, vignette, distortion and colour fringing, sensor noise, a
// tone curve, and video codec damage that grows as the link quality drops. The output depends only on the
// scene, the camera, the viewport size and the arguments (no clock, no history), so a frozen feed redraws
// pixel identical on the same GPU. Look and numbers: sensorModel.js and sensorShaders.js (estimates).
//
// Renderer expectations: WebGL2 with float colour buffers; outputColorSpace SRGBColorSpace (the pass
// writes sRGB encoded values itself). toneMapping may be ACESFilmicToneMapping or NoToneMapping: three
// applies neither when drawing into the pass's float target, so nothing is applied twice. With ACES the
// pass uses the same ACES fit; otherwise a soft shoulder. toneMappingExposure is honoured as a base
// multiplier when tone mapping is on. The camera's aspect ratio is the caller's job. The lens distorts
// the picture, so overlays projected with the plain camera drift by a few percent on wide lenses.
// The viewport is drawn opaque and is the only part of the canvas touched. `time` is part of the
// interface but unused: noise and damage follow frameSeq and cameraIndex only.
import * as THREE from 'three';
import { SENSOR, videoSize, lensParams, compressionParams } from './sensorModel.js';
import { frameSeed } from './seeding.js';
import {
  FULLSCREEN_VERTEX, DOWNSAMPLE_FRAGMENT, UPSAMPLE_FRAGMENT, METER_FRAGMENT, DEVELOP_FRAGMENT,
  BLOCK_FRAGMENT, CODEC_FRAGMENT,
} from './sensorShaders.js';

const MAX_SIZES = 6; // render target sets kept; the least recently used is freed beyond this (window resizes)

function pass(fragmentShader, uniforms, additive = false) {
  return new THREE.RawShaderMaterial({
    glslVersion: THREE.GLSL3, vertexShader: FULLSCREEN_VERTEX, fragmentShader, uniforms,
    depthTest: false, depthWrite: false, transparent: additive,
    blending: additive ? THREE.CustomBlending : THREE.NoBlending,
    blendSrc: THREE.OneFactor, blendDst: THREE.OneFactor,
  });
}

function target(width, height, options) {
  const t = new THREE.WebGLRenderTarget(width, height, {
    type: THREE.HalfFloatType, minFilter: THREE.LinearFilter, magFilter: THREE.LinearFilter,
    depthBuffer: false, ...options,
  });
  t.texture.generateMipmaps = false;
  return t;
}

export function createSensorPass(renderer) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute([-1, -1, 0, 3, -1, 0, -1, 3, 0], 3));
  const quad = new THREE.Mesh(geometry, undefined);
  quad.frustumCulled = false;
  const quadCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1);

  const vec2 = () => ({ value: new THREE.Vector2() });
  const num = () => ({ value: 0 });
  const tex = () => ({ value: null });
  const down = pass(DOWNSAMPLE_FRAGMENT, { uSource: tex(), uTexel: vec2(), uFirst: num() });
  const up = pass(UPSAMPLE_FRAGMENT, { uSource: tex(), uTexel: vec2(), uWeight: { value: SENSOR.bloomRadius } }, true);
  const meter = pass(METER_FRAGMENT, { uSource: tex() });
  const develop = pass(DEVELOP_FRAGMENT, {
    uScene: tex(), uBloom: tex(), uExposure: tex(), uSize: vec2(), uBarrel: num(), uVignette: num(),
    uChroma: num(), uBaseExposure: num(), uAces: num(), uSeed: num(),
  });
  const blocks = pass(BLOCK_FRAGMENT, { uSource: tex(), uSize: vec2() });
  const codec = pass(CODEC_FRAGMENT, {
    uPicture: tex(), uBlocks: tex(), uSize: vec2(), uSeed: num(), uDetailStep: num(), uDcStep: num(),
    uChromaBlend: num(), uCoarseFraction: num(), uDisplaceFraction: num(), uSmearFraction: num(),
  });
  const materials = [down, up, meter, develop, blocks, codec];

  // The bloom chain is normalized so that a flat picture keeps its brightness.
  const meterTarget = target(1, 1, { minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter });

  const sets = new Map(); // "WxH" -> targets, shared by every camera of that video size
  let useCounter = 0;

  function createSet(w, h) {
    const scene = target(w, h, { depthBuffer: true, samples: SENSOR.samples });
    const mips = [];
    let mw = w, mh = h;
    for (let i = 0; i < SENSOR.bloomLevels && Math.min(mw, mh) >= 4; i++) {
      mw = Math.max(1, mw >> 1);
      mh = Math.max(1, mh >> 1);
      mips.push(target(mw, mh));
    }
    const picture = target(w, h, { type: THREE.UnsignedByteType });
    const means = target(Math.ceil(w / 8), Math.ceil(h / 8),
      { type: THREE.UnsignedByteType, minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter });
    // Composite of the chain at half size, scaled so its energy matches the scene.
    let weight = 0;
    for (let i = 0; i < mips.length; i++) weight += Math.pow(SENSOR.bloomRadius, i);
    const bloom = target(mips[0].width, mips[0].height);
    return { scene, mips, picture, means, bloom, scale: 1 / weight, used: 0 };
  }

  function disposeSet(set) {
    for (const t of [set.scene, set.picture, set.means, set.bloom, ...set.mips]) t.dispose();
  }

  function acquireSet(w, h) {
    const key = w * 65536 + h;
    let set = sets.get(key);
    if (!set) {
      if (sets.size >= MAX_SIZES) {
        let oldestKey = null, oldest = Infinity;
        for (const [k, s] of sets) if (s.used < oldest) { oldest = s.used; oldestKey = k; }
        disposeSet(sets.get(oldestKey));
        sets.delete(oldestKey);
      }
      set = createSet(w, h);
      sets.set(key, set);
    }
    set.used = ++useCounter;
    return set;
  }

  // Scales the accumulated bloom into set.bloom so it averages like the scene.
  const copy = pass(`precision highp float;
    in vec2 vUv; out vec4 outColor; uniform sampler2D uSource; uniform float uScale;
    void main() { outColor = vec4(texture(uSource, vUv).rgb * uScale, 1.0); }`, { uSource: tex(), uScale: num() });
  materials.push(copy);

  function draw(material, destination) {
    quad.material = material;
    renderer.setRenderTarget(destination);
    renderer.render(quad, quadCamera);
  }

  const size = { width: 0, height: 0 };
  const lens = { barrel: 0, vignette: 0, chroma: 0 };
  const damage = {};
  const savedViewport = new THREE.Vector4();
  const savedScissor = new THREE.Vector4();
  let disposed = false;

  function render(scene, camera, { x, y, width, height }, { frameSeq = 0, cameraIndex = 0, linkQuality = 1 } = {}) {
    if (disposed || !(width > 0) || !(height > 0)) return;
    videoSize(size, width, height, renderer.getPixelRatio());
    const w = size.width, h = size.height;
    const set = acquireSet(w, h);
    const { mips } = set;

    const savedTarget = renderer.getRenderTarget();
    const savedCubeFace = renderer.getActiveCubeFace();
    const savedMip = renderer.getActiveMipmapLevel();
    renderer.getViewport(savedViewport);
    renderer.getScissor(savedScissor);
    const savedScissorTest = renderer.getScissorTest();
    const savedAutoClear = renderer.autoClear;
    try {
      // 1. Scene, linear HDR.
      renderer.autoClear = true;
      renderer.setRenderTarget(set.scene);
      renderer.render(scene, camera);
      renderer.autoClear = false;

      // 2. Bloom chain down.
      let source = set.scene;
      for (let i = 0; i < mips.length; i++) {
        down.uniforms.uSource.value = source.texture;
        down.uniforms.uTexel.value.set(1 / source.width, 1 / source.height);
        down.uniforms.uFirst.value = i === 0 ? 1 : 0;
        draw(down, mips[i]);
        source = mips[i];
      }

      // 3. Exposure from the smallest level (before the way up adds to the larger ones).
      meter.uniforms.uSource.value = mips[mips.length - 1].texture;
      draw(meter, meterTarget);

      // 4. Bloom chain up.
      for (let i = mips.length - 2; i >= 0; i--) {
        up.uniforms.uSource.value = mips[i + 1].texture;
        up.uniforms.uTexel.value.set(1 / mips[i + 1].width, 1 / mips[i + 1].height);
        draw(up, mips[i]);
      }
      copy.uniforms.uSource.value = mips[0].texture;
      copy.uniforms.uScale.value = set.scale;
      draw(copy, set.bloom);

      // 5. Lens, exposure, noise, tone curve.
      const seed = frameSeed(frameSeq, cameraIndex);
      lensParams(lens, camera.isPerspectiveCamera ? camera.getEffectiveFOV() : 30);
      const toneMapped = renderer.toneMapping !== THREE.NoToneMapping;
      const u = develop.uniforms;
      u.uScene.value = set.scene.texture;
      u.uBloom.value = set.bloom.texture;
      u.uExposure.value = meterTarget.texture;
      u.uSize.value.set(w, h);
      u.uBarrel.value = lens.barrel;
      u.uVignette.value = lens.vignette;
      u.uChroma.value = lens.chroma;
      u.uBaseExposure.value = toneMapped ? renderer.toneMappingExposure : 1;
      u.uAces.value = renderer.toneMapping === THREE.ACESFilmicToneMapping ? 1 : 0;
      u.uSeed.value = seed;
      draw(develop, set.picture);

      // 6. Block means, then the codec look scaled into the caller's viewport on the canvas.
      blocks.uniforms.uSource.value = set.picture.texture;
      blocks.uniforms.uSize.value.set(w, h);
      draw(blocks, set.means);

      compressionParams(damage, linkQuality);
      const c = codec.uniforms;
      c.uPicture.value = set.picture.texture;
      c.uBlocks.value = set.means.texture;
      c.uSize.value.set(w, h);
      c.uSeed.value = seed;
      c.uDetailStep.value = damage.detailStep;
      c.uDcStep.value = damage.dcStep;
      c.uChromaBlend.value = damage.chromaBlend;
      c.uCoarseFraction.value = damage.coarseFraction;
      c.uDisplaceFraction.value = damage.displaceFraction;
      c.uSmearFraction.value = damage.smearFraction;
      renderer.setRenderTarget(null);
      renderer.setViewport(x, y, width, height);
      renderer.setScissor(x, y, width, height);
      renderer.setScissorTest(true);
      quad.material = codec;
      renderer.render(quad, quadCamera);
    } finally {
      // Canvas viewport and scissor first: setRenderTarget then re-applies the previous target's own.
      renderer.setRenderTarget(null);
      renderer.setViewport(savedViewport);
      renderer.setScissor(savedScissor);
      renderer.setScissorTest(savedScissorTest);
      renderer.setRenderTarget(savedTarget, savedCubeFace, savedMip);
      renderer.autoClear = savedAutoClear;
    }
  }

  function dispose() {
    if (disposed) return;
    disposed = true;
    for (const set of sets.values()) disposeSet(set);
    sets.clear();
    meterTarget.dispose();
    geometry.dispose();
    for (const m of materials) m.dispose();
  }

  return { render, dispose };
}
