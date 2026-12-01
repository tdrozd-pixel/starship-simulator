// The only text a camera tile shows about its feed: mission time of the picture, frame age and status
// (docs/camera_monitoring_plan.md: no other value from a frame is ever shown). Pure module.
import { STATUS } from './feedState.js';

const MAX_AGE_SHOWN = 99; // [s]

// Shown instead of LIVE while the viewer cannot draw pictures yet (model and imagery still loading).
export const LOADING = 'LOADING';

// feedStatus: a STATUS value. Only LIVE claims a picture is on screen, so only LIVE is replaced: a
// link's FROZEN and NO SIGNAL, and RUN ENDED, always show.
export function statusText(feedStatus, picturesLoading) {
  return picturesLoading && feedStatus === STATUS.LIVE ? LOADING : feedStatus;
}

// captureTime: [s] sim time. "T+01:02.3", truncated so it never runs ahead of the picture.
export function missionTimeText(captureTime) {
  if (captureTime === null || !Number.isFinite(captureTime)) return 'T --';
  const tenths = Math.floor(Math.abs(captureTime) * 10 + 1e-6);
  const s = Math.floor(tenths / 10);
  const two = (v) => String(v).padStart(2, '0');
  return (captureTime < 0 ? 'T-' : 'T+') + two(Math.floor(s / 60)) + ':' + two(s % 60) + '.' + (tenths % 10);
}

// age: [s, wall] since the link's last accepted frame, or null when it has none in this run.
export function ageText(age) {
  if (age === null || !Number.isFinite(age)) return 'age --';
  return age > MAX_AGE_SHOWN ? 'age >' + MAX_AGE_SHOWN + ' s' : 'age ' + age.toFixed(1) + ' s';
}
