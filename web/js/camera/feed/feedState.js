// State of the camera feeds: which frame each video link holds and what status each camera has
// (docs/protocol/camera_stream.md, "Feed status"). Pure module: the caller passes the wall time [s].
//
// Ordering rules (the same discipline as console/session.js):
//   - everything is cleared on hello, run_started and reset(), never because a frame arrived;
//   - a frame is accepted only if its runId is the current one and its frameSeq is greater than the
//     last accepted one on its link;
//   - run_ended counts only for the current run.
// A link holds exactly its newest accepted frame: no history, interpolation or extrapolation.
// Losing the connection changes nothing here: the pictures age into FROZEN and NO SIGNAL by themselves.
//
// A joining client gets each link's latest frame replayed after the hello. That frame may be old (the link
// may be down), so the hello's links[i].lastFrameAge back-dates its accept time.
import { createLinkQuality } from './linkQuality.js';

export const STATUS = Object.freeze({
  LIVE: 'LIVE', FROZEN: 'FROZEN', NO_SIGNAL: 'NO SIGNAL', RUN_ENDED: 'RUN ENDED',
});

// Output record of cameraView(), reused by the caller.
//   status   a STATUS value
//   age      [s, wall] since the link's last accepted frame (for a replayed frame, since the server
//            broadcast it), or null if the link has none in this run
//   held     {frame, quality, serial} to draw, or null: show no picture
export function createCameraView() { return { status: STATUS.NO_SIGNAL, age: null, held: null }; }

export function createFeedState() {
  // id -> {frozenAfter, noSignalAfter, held, wall, quality, replayAge}
  // replayAge: [s, wall] age the next frame already has (the hello's replayed one); 0 for live frames.
  const links = new Map();
  let runId = null, ended = false, serial = 0;
  const counters = { accepted: 0, otherRun: 0, stale: 0, unknownLink: 0 };
  const acceptedByLink = {};

  function clearPictures() {
    ended = false;
    for (const l of links.values()) {
      l.held = null;
      l.wall = 0;
      l.replayAge = 0; // the replay follows its hello directly: after a run change only live frames come
      l.quality.reset();
    }
  }

  // msg: a hello that passed checkCameraHello. The thresholds are in sim seconds at time scale 1;
  // lastFrameAge is already wall time.
  function hello(msg) {
    links.clear();
    for (const l of msg.links) {
      links.set(l.id, {
        frozenAfter: l.frozenAfter / msg.timeScale, noSignalAfter: l.noSignalAfter / msg.timeScale,
        held: null, wall: 0, quality: createLinkQuality(), replayAge: l.lastFrameAge ?? 0,
      });
    }
    runId = msg.runId;
    ended = false;
  }

  function runStarted(msg) {
    if (!Number.isInteger(msg.runId)) return false;
    runId = msg.runId;
    clearPictures();
    return true;
  }

  function runEnded(msg) {
    if (runId === null || msg.runId !== runId) return false;
    ended = true;
    return true;
  }

  // Forgets everything (the stream can no longer be understood).
  function reset() {
    links.clear();
    runId = null;
    ended = false;
  }

  function frame(f, wall) {
    // The first frame of a link after the hello is the replayed one, if any. It uses up the age even if
    // it is rejected below, so that a live frame is never back-dated.
    const link = links.get(f.linkId);
    const replayAge = link ? link.replayAge : 0;
    if (link) link.replayAge = 0;
    if (f.runId !== runId) { counters.otherRun++; return false; }
    if (!link) { counters.unknownLink++; return false; }
    if (link.held && !(f.frameSeq > link.held.frame.frameSeq)) { counters.stale++; return false; }
    // serial is unique over the page's life (frameSeq starts again in each run): equal serials mean the
    // same picture.
    link.held = { frame: f, quality: link.quality.accept(f.frameSeq), serial: ++serial };
    link.wall = wall - replayAge;
    counters.accepted++;
    acceptedByLink[f.linkId] = (acceptedByLink[f.linkId] || 0) + 1;
    return true;
  }

  // camera: a catalog entry {index, link}. Writes into `out` (createCameraView()) and returns it.
  function cameraView(camera, wall, out) {
    const link = links.get(camera.link);
    const held = link ? link.held : null;
    out.age = held ? Math.max(0, wall - link.wall) : null;
    out.held = null;
    if (!held || ((held.frame.cameraOkMask >>> camera.index) & 1) === 0) out.status = STATUS.NO_SIGNAL;
    else if (ended) out.status = STATUS.RUN_ENDED;
    else if (out.age >= link.noSignalAfter) out.status = STATUS.NO_SIGNAL;
    else out.status = out.age >= link.frozenAfter ? STATUS.FROZEN : STATUS.LIVE;
    if (out.status !== STATUS.NO_SIGNAL) out.held = held;
    return out;
  }

  // Counters only: no frame values.
  function stats() { return { ...counters, acceptedByLink: { ...acceptedByLink } }; }

  return { hello, runStarted, runEnded, reset, frame, cameraView, stats };
}
