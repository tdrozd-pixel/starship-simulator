// Picture quality of a video link, 1 = clean, from the frames it has recently lost (frameSeq gaps). It
// drives the codec damage of the sensor pass. A function of the accepted frame sequence numbers only,
// never of a clock, so a frozen picture keeps its quality. Pure module. All numbers are visual
// estimates: no real video link or codec is modelled.

export const LINK_QUALITY = Object.freeze({
  window: 25, // [frames] a lost frame is forgotten after this many frames (1 s at 25 Hz), estimate
  penalty: 0.15, // quality taken by a frame lost just now; fades linearly to 0 across the window, estimate
  floor: 0.2, // estimate
});

export function createLinkQuality() {
  const missing = new Int32Array(LINK_QUALITY.window).fill(-1); // slot seq % window holds a lost seq
  let last = -1;

  function reset() {
    missing.fill(-1);
    last = -1;
  }

  // seq: frameSeq of a frame just accepted (increasing). Returns the quality of that frame's picture.
  // Nothing is known from before the first frame after a reset (a viewer may join mid-run), so that
  // frame is clean.
  function accept(seq) {
    const w = LINK_QUALITY.window;
    if (last >= 0) {
      for (let s = Math.max(last + 1, seq - w); s < seq; s++) missing[s % w] = s;
    }
    last = seq;
    missing[seq % w] = -1;
    let loss = 0;
    for (let i = 0; i < w; i++) {
      const age = seq - missing[i]; // 1 for the frame just before this one
      if (missing[i] >= 0 && age >= 1 && age <= w) loss += LINK_QUALITY.penalty * (1 - (age - 1) / w);
    }
    return Math.max(LINK_QUALITY.floor, 1 - loss);
  }

  return { accept, reset };
}
