// Simulated cameras: catalog entry plus scene sample to camera pose, in three.js coordinates.
// Catalog entry: docs/protocol/camera_stream.md ("Camera object"). Camera placements are estimates.
// Pure module: no three, no DOM. No history and no clock: the same arguments give the same result, so a
// frozen feed redraws identically.
//
// Scene sample (what vehicleView.apply and towerView.apply take): pos (vehicle base, ENU [m]),
// quat (w, x, y, z, body to world), engineThrottle[6], engineGimbalPitch[3], engineGimbalYaw[3] [rad],
// engineRun[6], armAngle[2] [rad], time [s, sim time].
//
// These values come from simulated truth. Never show them as numbers and never feed them to console
// telemetry (docs/camera_monitoring_plan.md, "Known limit of the trust model").
import { enuToThree } from '../frames.js';

const VECTOR_KEYS = ['position', 'target', 'up'];
const POSITIVE_KEYS = ['vfovDeg', 'near', 'far', 'width', 'height'];
const MIN_UP_SINE = 1e-3; // below this the up vector is taken as parallel to the view direction

function finite3(v) { return Array.isArray(v) && v.length === 3 && v.every(Number.isFinite); }

function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function length(a) { return Math.hypot(a[0], a[1], a[2]); }
function crossLength(a, b) {
  return Math.hypot(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]);
}

// Returns a reason string if the camera object is unusable, else null.
export function validateCamera(cam) {
  if (!cam || typeof cam !== 'object') return 'camera is not an object';
  const label = 'camera ' + (typeof cam.id === 'string' ? cam.id : '?');
  if (typeof cam.id !== 'string' || !cam.id) return label + ': id missing';
  if (!Number.isInteger(cam.index) || cam.index < 0 || cam.index > 31) return label + ': bad index';
  if (cam.mount !== 'body' && cam.mount !== 'world') return label + ': mount must be body or world';
  for (const k of VECTOR_KEYS) if (!finite3(cam[k])) return label + ': bad ' + k;
  for (const k of POSITIVE_KEYS) if (!(Number.isFinite(cam[k]) && cam[k] > 0)) return label + ': bad ' + k;
  if (!(cam.vfovDeg < 180)) return label + ': bad vfovDeg';
  if (!(cam.far > cam.near)) return label + ': far must exceed near';
  if (cam.track && cam.mount !== 'world') return label + ': only world mounts can track';
  if (!(length(cam.up) > 0)) return label + ': zero up';
  if (!cam.track) { // a tracking camera's view direction depends on the sample; cameraPose handles it
    const view = sub(cam.target, cam.position);
    if (!(length(view) > 0)) return label + ': target equals position';
    if (!(crossLength(view, cam.up) / (length(view) * length(cam.up)) > MIN_UP_SINE)) {
      return label + ': up is parallel to the view direction';
    }
  }
  return null;
}

// Returns a reason string for the first unusable entry or duplicate id/index, else null.
export function validateCatalog(cameras) {
  if (!Array.isArray(cameras) || !cameras.length) return 'catalog has no cameras';
  const ids = new Set(), indices = new Set();
  for (const cam of cameras) {
    const why = validateCamera(cam);
    if (why) return why;
    if (ids.has(cam.id)) return 'duplicate camera id ' + cam.id;
    if (indices.has(cam.index)) return 'duplicate camera index ' + cam.index;
    ids.add(cam.id);
    indices.add(cam.index);
  }
  return null;
}

// Rotates v by the quaternion q = (w, x, y, z).
export function rotateByQuat(q, v, out) {
  const [w, x, y, z] = q;
  const tx = 2 * (y * v[2] - z * v[1]), ty = 2 * (z * v[0] - x * v[2]), tz = 2 * (x * v[1] - y * v[0]);
  const ox = v[0] + w * tx + (y * tz - z * ty);
  const oy = v[1] + w * ty + (z * tx - x * tz);
  const oz = v[2] + w * tz + (x * ty - y * tx);
  out[0] = ox; out[1] = oy; out[2] = oz;
  return out;
}

// Body frame point (relative to the vehicle base) to world ENU for this sample.
export function bodyPointToWorld(sample, point, out) {
  rotateByQuat(sample.quat, point, out);
  out[0] += sample.pos[0]; out[1] += sample.pos[1]; out[2] += sample.pos[2];
  return out;
}

export function createPose() { return { position: [0, 0, 0], target: [0, 0, 0], up: [0, 1, 0] }; }

// Position, look-at point and up of a camera in world ENU [m]. A sample is needed for body mounts and
// tracking cameras; static world cameras ignore it.
export function cameraPoseEnu(cam, sample, out) {
  if (cam.mount === 'body') {
    bodyPointToWorld(sample, cam.position, out.position);
    bodyPointToWorld(sample, cam.target, out.target);
    rotateByQuat(sample.quat, cam.up, out.up);
    return out;
  }
  for (let i = 0; i < 3; i++) { out.position[i] = cam.position[i]; out.up[i] = cam.up[i]; }
  if (cam.track) {
    bodyPointToWorld(sample, cam.target, out.target);
    // Looking along the up vector leaves the roll undefined: use north as image up there.
    const view = sub(out.target, out.position);
    if (!(crossLength(view, out.up) > MIN_UP_SINE * length(view) * length(out.up))) {
      out.up[0] = 0; out.up[1] = 1; out.up[2] = 0;
    }
  } else {
    for (let i = 0; i < 3; i++) out.target[i] = cam.target[i];
  }
  return out;
}

const scratch = createPose();

// The same pose in three.js coordinates (frames.js): out.position, out.target, out.up. The up vector is
// not made orthogonal to the view direction (three's lookAt does that).
export function cameraPose(cam, sample, out) {
  cameraPoseEnu(cam, sample, scratch);
  for (const k of VECTOR_KEYS) enuToThree(scratch[k][0], scratch[k][1], scratch[k][2], out[k]);
  return out;
}

// Largest rectangle with the camera's picture shape centred inside `rect` {x, y, width, height}. The
// catalog resolution fixes the framing, so a client letterboxes instead of changing the field of view.
export function fitPicture(rect, width, height, out) {
  const aspect = width / height;
  let w = rect.width, h = w / aspect;
  if (h > rect.height) { h = rect.height; w = h * aspect; }
  w = Math.max(1, Math.floor(w));
  h = Math.max(1, Math.floor(h));
  out.x = rect.x + Math.floor((rect.width - w) / 2);
  out.y = rect.y + Math.floor((rect.height - h) / 2);
  out.width = w;
  out.height = h;
  return out;
}

// Sphere the sun shadow map is fitted to for one camera (renderer policy, not part of the catalog).
// In light space a shadow lies over its caster, so a box around the receivers near this centre also
// catches shadows cast onto them from far away. Radii are visual estimates [m].
const SHADOW = Object.freeze({
  bodyScale: 1.6, bodyBase: 11, bodyMax: 45, // onboard: around the point looked at
  frameMargin: 1.1, worldMin: 18, trackMin: 40, worldMax: 160, // ground: around what fills the frame
});

export function shadowFocus(cam, sample, out) {
  cameraPoseEnu(cam, sample, scratch);
  for (let i = 0; i < 3; i++) out.center[i] = scratch.target[i];
  const distance = length(sub(scratch.target, scratch.position));
  if (cam.mount === 'body') {
    out.radius = Math.min(SHADOW.bodyMax, SHADOW.bodyScale * distance + SHADOW.bodyBase);
  } else {
    const halfWidth = distance * Math.tan(cam.vfovDeg * Math.PI / 360) * (cam.width / cam.height);
    const min = cam.track ? SHADOW.trackMin : SHADOW.worldMin;
    out.radius = Math.min(SHADOW.worldMax, Math.max(min, halfWidth * SHADOW.frameMargin));
  }
  return out;
}
