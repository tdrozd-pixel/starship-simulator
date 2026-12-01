// Checks the camera stream hello (docs/protocol/camera_stream.md) before anything is built from it.
// Pure module. The protocol version itself is checked by wsClient.js.
import { validateCatalog } from '../pose.js';

const positive = (v) => Number.isFinite(v) && v > 0;

// Returns a reason string if the hello cannot be used, else null. wsClient.js treats a reason as fatal.
export function checkCameraHello(msg) {
  if (!msg || msg.stream !== 'camera') return 'not a camera stream hello';
  if (!Number.isInteger(msg.runId)) return 'camera hello: runId missing';
  if (!positive(msg.timeScale)) return 'camera hello: bad timeScale';
  if (!Array.isArray(msg.links) || !msg.links.length) return 'camera hello: no video links';
  const linkIds = new Set();
  for (const l of msg.links) {
    if (!l || !Number.isInteger(l.id) || !positive(l.frozenAfter) || !positive(l.noSignalAfter)) {
      return 'camera hello: bad video link';
    }
    // Optional: absent when the server replays no frame for this link.
    if (l.lastFrameAge !== undefined && !(Number.isFinite(l.lastFrameAge) && l.lastFrameAge >= 0)) {
      return 'camera hello: bad lastFrameAge';
    }
    linkIds.add(l.id);
  }
  const why = validateCatalog(msg.cameras);
  if (why) return 'camera hello: ' + why;
  for (const c of msg.cameras) {
    if (!linkIds.has(c.link)) return 'camera hello: camera ' + c.id + ' has an unknown link';
    if (typeof c.name !== 'string' || !Array.isArray(c.presets)) return 'camera hello: camera ' + c.id + ' lacks name or presets';
  }
  if (!msg.vehicle || typeof msg.vehicle !== 'object') return 'camera hello: vehicle missing';
  if (!msg.tower || typeof msg.tower !== 'object' || !Number.isFinite(msg.tower.pinHeight)) return 'camera hello: tower missing';
  return null;
}
