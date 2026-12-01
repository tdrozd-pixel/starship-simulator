// Binary SceneFrame of the camera stream, version 1 (docs/protocol/camera_stream.md). Pure module.
//
// The decoded values come from simulated truth. They only ever go into a camera picture: never show them
// as text, expose them on window or feed them to console telemetry (docs/camera_monitoring_plan.md,
// "Known limit of the trust model"). captureTime is the one value a viewer prints.

export const CAMERA_PROTOCOL = 1;
export const MAGIC = 'SCAM';
export const TYPE_SCENE_FRAME = 1;
export const SCENE_FRAME_SIZE = 160; // [bytes]
const ENGINES = 6, GIMBALED = 3, ARMS = 2, FLAPS = 4;

function floats(dv, offset, count) {
  const out = new Array(count);
  for (let i = 0; i < count; i++) out[i] = dv.getFloat32(offset + 4 * i, true);
  return out;
}

function allFinite(list) { return list.every(Number.isFinite); }

// Returns {kind: 'frame', frame}, {kind: 'unknown'} (another message type, ignored) or
// {kind: 'error', reason}. A reason that mentions "version" is fatal to wsClient.js.
// frame.sample is the scene sample of camera/pose.js and world.js; its time is the capture time.
export function decodeSceneFrame(buf) {
  if (!buf || buf.byteLength < 8) return { kind: 'error', reason: 'message too short' };
  const dv = new DataView(buf);
  for (let i = 0; i < 4; i++) {
    if (dv.getUint8(i) !== MAGIC.charCodeAt(i)) return { kind: 'error', reason: 'bad magic' };
  }
  const version = dv.getUint16(4, true);
  if (version !== CAMERA_PROTOCOL) return { kind: 'error', reason: 'camera protocol version ' + version + ' unsupported' };
  if (dv.getUint16(6, true) !== TYPE_SCENE_FRAME) return { kind: 'unknown' };
  if (buf.byteLength !== SCENE_FRAME_SIZE) return { kind: 'error', reason: 'bad scene frame length ' + buf.byteLength };

  const runMask = dv.getUint8(13);
  const flags = dv.getUint8(14);
  const captureTime = dv.getFloat64(24, true);
  const receiveTime = dv.getFloat64(32, true);
  const pos = [dv.getFloat64(40, true), dv.getFloat64(48, true), dv.getFloat64(56, true)];
  const quat = floats(dv, 64, 4);
  const engineThrottle = floats(dv, 80, ENGINES);
  const engineGimbalPitch = floats(dv, 104, GIMBALED);
  const engineGimbalYaw = floats(dv, 116, GIMBALED);
  const armAngle = floats(dv, 128, ARMS);
  const flapAngle = floats(dv, 136, FLAPS);
  if (!Number.isFinite(captureTime) || !Number.isFinite(receiveTime)
    || ![pos, quat, engineThrottle, engineGimbalPitch, engineGimbalYaw, armAngle, flapAngle].every(allFinite)
    || !(Math.hypot(...quat) > 0.5)) {
    return { kind: 'error', reason: 'unusable scene frame value' };
  }
  const engineRun = new Array(ENGINES);
  for (let i = 0; i < ENGINES; i++) engineRun[i] = ((runMask >> i) & 1) !== 0;
  return {
    kind: 'frame',
    frame: {
      runId: dv.getUint32(8, true),
      linkId: dv.getUint8(12),
      flags,
      frameSeq: dv.getUint32(16, true),
      cameraOkMask: dv.getUint32(20, true),
      captureTime,
      receiveTime,
      sample: {
        pos, quat, engineThrottle, engineGimbalPitch, engineGimbalYaw, engineRun, armAngle, flapAngle,
        time: captureTime,
      },
    },
  };
}
