// Unit tests of the camera viewer's pure modules (web/js/camera/feed/): frame decoder, hello checks,
// accept rules and feed status, link quality, presets and layout, tile text.
// Run: node web/tests/run_unit_node.mjs (or node web/tests/unit_camera_feed.js)
import { decodeSceneFrame, SCENE_FRAME_SIZE } from '../js/camera/feed/sceneFrame.js';
import { checkCameraHello } from '../js/camera/feed/cameraHello.js';
import { createFeedState, createCameraView, STATUS } from '../js/camera/feed/feedState.js';
import { createLinkQuality, LINK_QUALITY } from '../js/camera/feed/linkQuality.js';
import {
  PRESETS, QUALITY, camerasForPreset, parseViewQuery, viewQuery, resolveCamera, gridRects, pixelRatioFor,
} from '../js/camera/feed/layout.js';
import { LOADING, statusText, missionTimeText, ageText } from '../js/camera/feed/tileText.js';

// A wire frame laid out as docs/protocol/camera_stream.md gives it.
function packFrame(o = {}) {
  const buf = new ArrayBuffer(o.size ?? SCENE_FRAME_SIZE);
  const dv = new DataView(buf);
  const magic = o.magic ?? 'SCAM';
  for (let i = 0; i < 4; i++) dv.setUint8(i, magic.charCodeAt(i));
  if (buf.byteLength < 8) return buf;
  dv.setUint16(4, o.version ?? 1, true);
  dv.setUint16(6, o.type ?? 1, true);
  if (buf.byteLength < SCENE_FRAME_SIZE) return buf;
  dv.setUint32(8, o.runId ?? 3, true);
  dv.setUint8(12, o.linkId ?? 1);
  dv.setUint8(13, o.runMask ?? 0b100101);
  dv.setUint8(14, o.flags ?? 5);
  dv.setUint32(16, o.seq ?? 70000, true);
  dv.setUint32(20, o.okMask ?? 0x1ff, true);
  dv.setFloat64(24, o.capture ?? 12.04, true);
  dv.setFloat64(32, 12.12, true);
  [1.5, -2.5, 300.25].forEach((v, i) => dv.setFloat64(40 + 8 * i, o.position?.[i] ?? v, true));
  const put = (offset, values) => values.forEach((v, i) => dv.setFloat32(offset + 4 * i, v, true));
  put(64, o.attitude ?? [0.5, 0.5, -0.5, 0.5]);
  put(80, [0.25, 0.5, 0.75, 0, 0.125, 1]);
  put(104, [0.0625, -0.0625, 0.03125]);
  put(116, [-0.015625, 0.015625, 0]);
  put(128, [0.375, 0.4375]);
  put(136, [0.5, 0.5625, 0.625, 0.6875]);
  return buf;
}

const hello = (o = {}) => ({
  type: 'hello', stream: 'camera', protocol: 1, runId: 3, timeScale: 1, frameRateHz: 25,
  links: [{ id: 0, name: 'vehicle', frozenAfter: 0.2, noSignalAfter: 2 },
    { id: 1, name: 'ground', frozenAfter: 0.2, noSignalAfter: 2 }],
  cameras: [camera(0, 'aft', 0, ['prop', 'gnc']), camera(1, 'pad', 1, ['flight', 'gnc'])],
  vehicle: { name: 'v', length: 52, radius: 4.5 }, tower: { pinHeight: 31 }, ...o,
});
function camera(index, id, link, presets) {
  return {
    index, id, name: id.toUpperCase(), link, mount: 'world', position: [-100, -100, 5], target: [0, 0, 20],
    up: [0, 0, 1], vfovDeg: 40, near: 0.5, far: 8000, width: 960, height: 540, track: false, presets,
  };
}
const frame = (runId, linkId, frameSeq, extra = {}) => ({
  runId, linkId, frameSeq, cameraOkMask: 0x1ff, captureTime: frameSeq * 0.04, sample: {}, ...extra,
});

export function runCameraFeedTests() {
  let passed = 0, failed = 0, current = '';
  const check = (c, m) => { if (c) passed++; else { failed++; console.log('FAIL ' + current + ': ' + m); } };
  const test = (name, body) => {
    current = name;
    try { body(); } catch (e) { failed++; console.log('EXC ' + name, (e && e.stack) || e); }
  };
  const same = (a, b, m) => check(JSON.stringify(a) === JSON.stringify(b), m + ': ' + JSON.stringify(a) + ' vs ' + JSON.stringify(b));

  test('scene frame decoding', () => {
    const r = decodeSceneFrame(packFrame());
    check(r.kind === 'frame', 'kind ' + r.kind + ' ' + r.reason);
    const f = r.frame;
    same([f.runId, f.linkId, f.flags, f.frameSeq, f.cameraOkMask], [3, 1, 5, 70000, 511], 'header');
    same([f.captureTime, f.receiveTime, f.sample.time], [12.04, 12.12, 12.04], 'times; the sample time is the capture time');
    same(f.sample.pos, [1.5, -2.5, 300.25], 'position');
    same(f.sample.quat, [0.5, 0.5, -0.5, 0.5], 'attitude');
    same(f.sample.engineThrottle, [0.25, 0.5, 0.75, 0, 0.125, 1], 'throttle');
    same(f.sample.engineRun, [true, false, true, false, false, true], 'run mask');
    same(f.sample.engineGimbalPitch, [0.0625, -0.0625, 0.03125], 'gimbal pitch');
    same(f.sample.engineGimbalYaw, [-0.015625, 0.015625, 0], 'gimbal yaw');
    same(f.sample.armAngle, [0.375, 0.4375], 'arms');
    same(f.sample.flapAngle, [0.5, 0.5625, 0.625, 0.6875], 'flaps');
  });

  test('scene frame rejects', () => {
    const version = decodeSceneFrame(packFrame({ version: 2 }));
    check(version.kind === 'error' && /version/.test(version.reason), 'a version mismatch says version (fatal in wsClient)');
    check(decodeSceneFrame(packFrame({ type: 9, size: 40 })).kind === 'unknown', 'unknown message types are ignored at any size');
    for (const [name, o] of [['magic', { magic: 'SSTR' }], ['length', { size: 168 }], ['short', { size: 6 }], ['truncated', { size: 40 }],
      ['nan', { capture: NaN }], ['inf position', { position: [Infinity, 0, 0] }], ['zero quaternion', { attitude: [0, 0, 0, 0] }]]) {
      const r = decodeSceneFrame(packFrame(o));
      check(r.kind === 'error' && !/version/.test(r.reason), name + ' is a non-fatal error: ' + r.kind + ' ' + r.reason);
    }
  });

  test('hello checks', () => {
    check(checkCameraHello(hello()) === null, 'good hello: ' + checkCameraHello(hello()));
    for (const bad of [{ stream: 'truth' }, { timeScale: 0 }, { links: [] }, { cameras: [] }, { runId: undefined },
      { cameras: [camera(0, 'a', 7, [])] }, { tower: {} }, { vehicle: null },
      { links: [{ id: 0, frozenAfter: 0, noSignalAfter: 2 }] }]) {
      check(typeof checkCameraHello(hello(bad)) === 'string', 'rejects ' + JSON.stringify(bad));
    }
  });

  // A hello whose links carry lastFrameAge: ages[linkId], undefined for none.
  const agedHello = (ages, o = {}) => {
    const h = hello(o);
    h.links.forEach((l) => { if (ages[l.id] !== undefined) l.lastFrameAge = ages[l.id]; });
    return h;
  };

  test('hello lastFrameAge checks', () => {
    for (const ages of [[], [0], [12.5, 0.03]]) {
      check(checkCameraHello(agedHello(ages)) === null, 'accepts ' + JSON.stringify(ages));
    }
    for (const bad of [-0.001, NaN, Infinity, -Infinity, '3', null, {}, [1]]) {
      const why = checkCameraHello(agedHello([bad]));
      check(typeof why === 'string' && /lastFrameAge/.test(why), 'rejects ' + String(bad) + ': ' + why);
    }
  });

  const aft = camera(0, 'aft', 0, []), pad = camera(1, 'pad', 1, []);
  const look = (feed, cam, wall) => feed.cameraView(cam, wall, createCameraView());

  test('accept rules per link', () => {
    const feed = createFeedState();
    check(!feed.frame(frame(3, 0, 0), 0), 'nothing is accepted before a hello');
    feed.hello(hello());
    check(feed.frame(frame(3, 0, 5), 1), 'first frame, any frameSeq (join mid-run)');
    check(!feed.frame(frame(3, 0, 5), 1.01), 'a repeated frameSeq');
    check(!feed.frame(frame(3, 0, 4), 1.02), 'an older frameSeq');
    check(feed.frame(frame(3, 1, 2), 1.03), 'links count separately');
    check(!feed.frame(frame(2, 0, 9), 1.04) && !feed.frame(frame(4, 0, 9), 1.05), 'other runs, older or newer');
    check(!feed.frame(frame(3, 7, 9), 1.06), 'unknown link');
    check(look(feed, aft, 1.07).held.frame.frameSeq === 5, 'the link holds the newest accepted frame');
    same([feed.stats().accepted, feed.stats().otherRun, feed.stats().stale, feed.stats().unknownLink], [2, 3, 2, 1], 'counters, the frame before the hello included');
  });

  test('status by age', () => {
    const feed = createFeedState();
    feed.hello(hello());
    let v = look(feed, aft, 10);
    check(v.status === STATUS.NO_SIGNAL && v.held === null && v.age === null, 'no frame yet');
    feed.frame(frame(3, 0, 0), 10);
    for (const [wall, status, picture] of [[10, 'LIVE', true], [10.199, 'LIVE', true], [10.201, 'FROZEN', true],
      [11.99, 'FROZEN', true], [12.001, 'NO SIGNAL', false], [100, 'NO SIGNAL', false]]) {
      v = look(feed, aft, wall);
      check(v.status === status && (v.held !== null) === picture, 'age ' + (wall - 10).toFixed(3) + ' gives ' + v.status);
    }
    const serial = look(feed, aft, 10.1).held.serial;
    check(look(feed, aft, 11).held.serial === serial, 'a frozen picture is the same picture');
    check(look(feed, pad, 10.1).status === STATUS.NO_SIGNAL, 'the other link is separate');
    feed.frame(frame(3, 0, 80), 20);
    check(look(feed, aft, 20.05).status === STATUS.LIVE && look(feed, aft, 20.05).held.serial !== serial, 'recovery');
  });

  test('a replayed frame is as old as the hello says', () => {
    for (const [replayAge, status, picture] of [[0.05, 'LIVE', true], [0.5, 'FROZEN', true], [9, 'NO SIGNAL', false]]) {
      const feed = createFeedState();
      feed.hello(agedHello([replayAge, 0.01]));
      feed.frame(frame(3, 0, 40), 100);
      feed.frame(frame(3, 1, 300), 100);
      const v = look(feed, aft, 100);
      check(v.status === status && (v.held !== null) === picture, 'replay ' + replayAge + ' s old gives ' + v.status);
      check(Math.abs(v.age - replayAge) < 1e-9, 'age at the join ' + v.age);
      check(Math.abs(look(feed, aft, 101).age - (replayAge + 1)) < 1e-9, 'the age keeps growing');
      check(look(feed, pad, 100).status === STATUS.LIVE, 'the other link has its own age');
      // The next frame of the same link is live: nothing of the replay age remains.
      feed.frame(frame(3, 0, 41), 102);
      const live = look(feed, aft, 102.05);
      check(live.status === STATUS.LIVE && Math.abs(live.age - 0.05) < 1e-9, 'live frame not back-dated: ' + live.status + ' ' + live.age);
    }
  });

  test('replay age is wall time; the thresholds stay scaled', () => {
    const at = (scale, replayAge) => {
      const feed = createFeedState();
      feed.hello(agedHello([replayAge], { timeScale: scale }));
      feed.frame(frame(3, 0, 0), 50);
      return look(feed, aft, 50);
    };
    // Scale 0.5: FROZEN from 0.4 s, NO SIGNAL from 4 s of wall time.
    check(at(0.5, 0.3).status === STATUS.LIVE && at(0.5, 3).status === STATUS.FROZEN && at(0.5, 4.1).status === STATUS.NO_SIGNAL, 'slow run');
    check(Math.abs(at(0.5, 3).age - 3) < 1e-9, 'the age is not scaled');
    // Scale 20: NO SIGNAL from 0.1 s of wall time.
    check(at(20, 0.2).status === STATUS.NO_SIGNAL && Math.abs(at(20, 0.2).age - 0.2) < 1e-9, 'fast run');
  });

  test('replay age is used once and only for the replay', () => {
    const feed = createFeedState();
    // No replayed frame announced: the first frame is live.
    feed.hello(agedHello([undefined, 9]));
    feed.frame(frame(3, 0, 0), 10);
    check(look(feed, aft, 10).age === 0, 'a link without lastFrameAge starts at 0');
    // A rejected first frame uses the age up.
    feed.hello(agedHello([9]));
    check(!feed.frame(frame(2, 0, 7), 20), 'foreign run');
    feed.frame(frame(3, 0, 8), 20);
    check(look(feed, aft, 20).age === 0, 'only the first frame after the hello can be the replay');
    // A new run before any frame: what follows is live.
    feed.hello(agedHello([9, 9]));
    feed.runStarted({ runId: 4 });
    feed.frame(frame(4, 0, 0), 30);
    check(look(feed, aft, 30).age === 0, 'run_started discards the replay age');
    // A reconnect hello replaces what the previous one announced.
    feed.hello(agedHello([9]));
    feed.hello(hello());
    feed.frame(frame(3, 0, 0), 40);
    check(look(feed, aft, 40).status === STATUS.LIVE, 'the newest hello counts');
    // A client that joins after the run ended: held, with the true age.
    feed.hello(agedHello([30]));
    feed.frame(frame(3, 0, 900), 50);
    feed.runEnded({ runId: 3 });
    check(look(feed, aft, 50).status === STATUS.RUN_ENDED && Math.abs(look(feed, aft, 50).age - 30) < 1e-9, 'run ended join');
  });

  test('loading replaces only LIVE', () => {
    check(statusText(STATUS.LIVE, true) === LOADING && LOADING === 'LOADING', 'no LIVE while pictures load');
    for (const s of [STATUS.FROZEN, STATUS.NO_SIGNAL, STATUS.RUN_ENDED]) check(statusText(s, true) === s, 'loading keeps ' + s);
    for (const s of Object.values(STATUS)) check(statusText(s, false) === s, 'ready shows ' + s);
  });

  test('thresholds scale with the time scale', () => {
    for (const scale of [0.25, 20]) {
      const feed = createFeedState();
      feed.hello(hello({ timeScale: scale }));
      feed.frame(frame(3, 0, 0), 0);
      check(look(feed, aft, 0.19 / scale).status === STATUS.LIVE, 'live at scale ' + scale);
      check(look(feed, aft, 0.21 / scale).status === STATUS.FROZEN, 'frozen at scale ' + scale);
      check(look(feed, aft, 2.01 / scale).status === STATUS.NO_SIGNAL, 'no signal at scale ' + scale);
    }
  });

  test('camera ok mask', () => {
    const feed = createFeedState();
    feed.hello(hello());
    feed.frame(frame(3, 0, 0, { cameraOkMask: 0b10 }), 0);
    feed.frame(frame(3, 1, 0, { cameraOkMask: 0b10 }), 0);
    check(look(feed, aft, 0.01).status === STATUS.NO_SIGNAL && look(feed, aft, 0.01).held === null, 'cleared bit: no picture');
    check(look(feed, pad, 0.01).status === STATUS.LIVE, 'set bit');
    feed.runEnded({ runId: 3 });
    check(look(feed, aft, 5).status === STATUS.NO_SIGNAL, 'a failed camera stays without a picture after the run ends');
  });

  test('run ended', () => {
    const feed = createFeedState();
    feed.hello(hello());
    feed.frame(frame(3, 0, 10), 0);
    check(!feed.runEnded({ runId: 2 }), 'run_ended of another run is ignored');
    check(look(feed, aft, 0.05).status === STATUS.LIVE, 'still live');
    check(feed.runEnded({ runId: 3 }), 'accepted');
    const v = look(feed, aft, 60);
    check(v.status === STATUS.RUN_ENDED && v.held.frame.frameSeq === 10, 'holds the last picture, whatever its age');
    check(look(feed, pad, 60).status === STATUS.NO_SIGNAL, 'a link without a frame shows no signal');
    feed.runStarted({ runId: 4 });
    check(look(feed, aft, 60).status === STATUS.NO_SIGNAL && look(feed, aft, 60).held === null, 'a new run clears the picture');
    check(!feed.frame(frame(3, 0, 11), 60), 'old run frames are dropped');
    check(feed.frame(frame(4, 0, 0), 60.1) && look(feed, aft, 60.15).status === STATUS.LIVE, 'frameSeq starts again');
  });

  test('join after the run ended', () => {
    const feed = createFeedState();
    feed.hello(hello({ runId: 8 }));
    feed.frame(frame(8, 0, 900), 0);
    feed.frame(frame(8, 1, 905), 0);
    feed.runEnded({ runId: 8 });
    check(look(feed, aft, 9).status === STATUS.RUN_ENDED && look(feed, pad, 9).status === STATUS.RUN_ENDED, 'both held');
  });

  test('reconnect and reset', () => {
    const feed = createFeedState();
    feed.hello(hello());
    feed.frame(frame(3, 0, 500), 0);
    const first = look(feed, aft, 0.01).held.serial;
    check(look(feed, aft, 3).status === STATUS.NO_SIGNAL, 'a lost connection ages out by itself');
    feed.hello(hello()); // a restarted server may reuse run ids and frame numbers
    check(look(feed, aft, 3).held === null, 'every hello clears');
    check(feed.frame(frame(3, 0, 0), 3.1) && look(feed, aft, 3.1).held.serial !== first, 'serials never repeat');
    feed.reset();
    check(look(feed, aft, 3.1).status === STATUS.NO_SIGNAL && !feed.frame(frame(3, 0, 1), 3.2), 'reset forgets everything');
  });

  test('link quality from frame number gaps', () => {
    const q = createLinkQuality();
    check(q.accept(400) === 1, 'the first frame of a join is clean');
    check(q.accept(401) === 1, 'no gap');
    const one = q.accept(403);
    check(Math.abs(one - (1 - LINK_QUALITY.penalty)) < 1e-12, 'one frame just lost: ' + one);
    let previous = one;
    for (let s = 404; s < 403 + LINK_QUALITY.window; s++) {
      const next = q.accept(s);
      check(next > previous, 'recovers frame by frame at ' + s);
      previous = next;
    }
    check(q.accept(403 + LINK_QUALITY.window) === 1, 'forgotten after the window');
    check(q.accept(2000) === LINK_QUALITY.floor, 'a long outage gives the floor');
    for (let s = 2001; s <= 2000 + LINK_QUALITY.window; s++) previous = q.accept(s);
    check(previous === 1, 'clean again a window later');
    const run = (seqs) => { const e = createLinkQuality(); return seqs.map((s) => e.accept(s)); };
    const seqs = [0, 1, 4, 5, 6, 20, 21, 80, 81, 83];
    same(run(seqs), run(seqs), 'same frames, same qualities');
    q.reset();
    check(q.accept(7) === 1, 'reset');
  });

  test('quality is fixed per held frame', () => {
    const feed = createFeedState();
    feed.hello(hello());
    feed.frame(frame(3, 0, 0), 0);
    feed.frame(frame(3, 0, 3), 0.1);
    const a = look(feed, aft, 0.15).held.quality;
    check(a < 1 && look(feed, aft, 1.9).held.quality === a, 'time does not change a held picture');
    feed.runStarted({ runId: 4 });
    feed.frame(frame(4, 0, 2), 5);
    check(look(feed, aft, 5).held.quality === 1, 'a new run starts clean');
  });

  const catalog = [camera(0, 'a', 0, ['prop']), camera(1, 'b', 0, ['gnc', 'struct']), camera(2, 'c', 1, ['flight', 'gnc'])];

  test('presets', () => {
    same(PRESETS, ['all', 'flight', 'prop', 'gnc', 'struct'], 'presets');
    same(camerasForPreset(catalog, 'all').map((c) => c.id), ['a', 'b', 'c'], 'all');
    same(camerasForPreset(catalog, 'gnc').map((c) => c.id), ['b', 'c'], 'gnc, catalog order');
    same(camerasForPreset(catalog, 'prop').map((c) => c.id), ['a'], 'prop');
    check(resolveCamera(catalog, 'b').id === 'b' && resolveCamera(catalog, 'z') === null && resolveCamera(catalog, null) === null, 'resolve');
  });

  test('view in the URL', () => {
    same(parseViewQuery(''), { preset: 'all', camera: null, embed: false, quality: 'high' }, 'defaults');
    same(parseViewQuery('?preset=PROP&embed=1&camera=a&quality=low'),
      { preset: 'prop', camera: 'a', embed: true, quality: 'low' }, 'all set');
    same(parseViewQuery('?preset=booster&quality=toString&embed=0'), { preset: 'all', camera: null, embed: false, quality: 'high' }, 'unknown values');
    check(viewQuery({ preset: 'all', camera: null, embed: false, quality: 'high' }) === '', 'defaults give a bare URL');
    for (const v of [{ preset: 'gnc', camera: null, embed: true, quality: 'high' }, { preset: 'all', camera: 'tower_top', embed: false, quality: 'medium' }]) {
      same(parseViewQuery(viewQuery(v)), v, 'round trip');
    }
    check(viewQuery({ preset: 'prop', camera: null, embed: false, quality: 'high' }, '?camera=a&debug=1') === '?debug=1&preset=prop', 'keeps other parameters');
  });

  test('grid layout', () => {
    for (const [w, h] of [[1600, 900], [400, 800], [900, 280], [320, 200]]) {
      for (let n = 1; n <= 9; n++) {
        const rects = gridRects(n, w, h);
        const inside = rects.every((r) => r.x >= 0 && r.y >= 0 && r.x + r.width <= w && r.y + r.height <= h);
        const equal = rects.every((r) => r.width === rects[0].width && r.height === rects[0].height);
        const apart = rects.every((a, i) => rects.every((b, j) => i === j
          || a.x + a.width <= b.x || b.x + b.width <= a.x || a.y + a.height <= b.y || b.y + b.height <= a.y));
        const shape = Math.abs(rects[0].width / rects[0].height - 16 / 9) < 0.04;
        check(rects.length === n && inside && equal && apart && shape, n + ' tiles in ' + w + 'x' + h + ' ' + JSON.stringify(rects));
      }
    }
    same(gridRects(1, 1600, 900), [{ x: 0, y: 0, width: 1600, height: 900 }], 'one tile fills the stage');
    same([...new Set(gridRects(9, 1600, 900).map((r) => r.x))].length, 3, 'nine tiles in three columns');
    same(gridRects(0, 100, 100), [], 'none');
  });

  test('render resolution', () => {
    check(pixelRatioFor(2, 200, 'high') === 2, 'small tiles use the display resolution');
    check(pixelRatioFor(2, 540, 'high') === 1 && pixelRatioFor(3, 1080, 'high') === 0.5, 'capped at 540 lines');
    check(pixelRatioFor(1, 200, 'high') === 1, 'never above the display');
    for (const [q, lines] of Object.entries(QUALITY)) check(pixelRatioFor(2, 400, q) * 400 <= lines + 1e-9, q);
  });

  test('tile text', () => {
    check(missionTimeText(0) === 'T+00:00.0' && missionTimeText(12.08) === 'T+00:12.0' && missionTimeText(754.99) === 'T+12:34.9', 'mission time truncates');
    check(missionTimeText(0.04 * 10) === 'T+00:00.4', 'capture times on the 25 Hz grid do not truncate down');
    check(missionTimeText(null) === 'T --', 'no picture');
    check(ageText(0.04) === 'age 0.0 s' && ageText(3.26) === 'age 3.3 s' && ageText(500) === 'age >99 s' && ageText(null) === 'age --', 'age');
  });

  return { passed, failed };
}

if (typeof process !== 'undefined' && process.argv[1] && process.argv[1].endsWith('unit_camera_feed.js')) {
  const r = runCameraFeedTests();
  console.log('unit_camera_feed: ' + r.passed + ' passed, ' + r.failed + ' failed');
  process.exit(r.failed ? 1 : 0);
}
