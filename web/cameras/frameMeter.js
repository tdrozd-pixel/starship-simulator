// Performance counters of the viewer: how long drawing passes take on the main thread, how far apart
// browser frames are, and (with gpuSync) how long the GPU takes to finish a pass. Fixed storage.
// Times in milliseconds. Holds no frame values.

const CAPACITY = 4096;

function series() {
  const values = new Float64Array(CAPACITY);
  let count = 0;
  return {
    add(v) { values[count++ % CAPACITY] = v; },
    reset() { count = 0; },
    summary() {
      const n = Math.min(count, CAPACITY);
      if (!n) return { count: 0, mean: 0, p50: 0, p95: 0, max: 0 };
      const s = values.slice(0, n).sort();
      let sum = 0;
      for (const v of s) sum += v;
      return { count, mean: sum / n, p50: s[Math.floor(0.5 * (n - 1))], p95: s[Math.floor(0.95 * (n - 1))], max: s[n - 1] };
    },
  };
}

export function createFrameMeter() {
  const pass = series(), interval = series(), gpu = series(), delay = series();
  let last = 0, since = performance.now();
  const fences = [];

  return {
    // Call at the start of every browser frame.
    tick(now) { if (last) interval.add(now - last); last = now; },
    pause() { last = 0; },
    // A drawing pass took `ms` of main thread time.
    drew(ms) { pass.add(ms); },
    // A new picture reached the canvas this long after its frame was accepted.
    shown(ms) { delay.add(ms); },
    // GPU completion of a pass, polled once per browser frame (so quantized to the frame interval).
    fence(gl) {
      if (fences.length < 8) fences.push({ sync: gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0), at: performance.now() });
    },
    poll(gl) {
      while (fences.length && gl.getSyncParameter(fences[0].sync, gl.SYNC_STATUS) === gl.SIGNALED) {
        const f = fences.shift();
        gpu.add(performance.now() - f.at);
        gl.deleteSync(f.sync);
      }
    },
    reset() { pass.reset(); interval.reset(); gpu.reset(); delay.reset(); since = performance.now(); },
    summary() {
      return {
        seconds: (performance.now() - since) / 1000, passMs: pass.summary(), frameIntervalMs: interval.summary(),
        gpuDoneMs: gpu.summary(), acceptToDrawMs: delay.summary(),
      };
    },
  };
}
