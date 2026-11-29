// Connection lifecycle of a console on /ws/telemetry: what to clear when, when to backfill history and
// when to fill a gap in the alarm events. Pure module (no DOM, no socket: the console wires its
// WebSocket client's callbacks to these methods), so the ordering rules are unit tested.
//
// Orders (docs/protocol/ground_service.md, telemetry_stream.md):
//   join        hello, current value table frames, state
//   run change  run_started, some frames of the new run, state of the new run
// Rules:
//   - data is cleared on hello, run_started or a packet with a new runId, never because a state arrived;
//   - every hello clears everything and the history is fetched again: a reconnect would otherwise leave
//     a hole that backfill cannot fill (it only adds data older than the oldest live sample), and a
//     restarted server reuses run ids and sequence counts;
//   - the first state after a hello means the value table has arrived, so the first live time of each
//     APID is known and the backfill can start.
//
// opts: {store, ground, history (createHistoryClient result or null), wall() -> seconds,
//        expectedDictionaryHash?,
//        onReset()                    data was cleared: drop everything derived from it,
//        onPacket(pkt)                an accepted packet was added to the store,
//        onBackfilled(result)         history was merged into the store,
//        onNotice(text)               something the operator should know}
export function createGroundSession(opts) {
  const { store, ground, history, wall } = opts;
  const cb = (name) => (typeof opts[name] === 'function' ? opts[name] : () => {});
  let generation = 0; // bumps whenever data is cleared; stale async results are dropped
  let wantBackfill = false;
  let busy = Promise.resolve(); // the newest async work, for tests

  function clear(runId) {
    generation++;
    store.reset();
    store.runId = runId;
    cb('onReset')();
  }

  function hello(msg) {
    clear(msg.runId === undefined ? null : msg.runId);
    ground.apply(msg, wall());
    wantBackfill = ground.groundAvailable && !!history;
    if (opts.expectedDictionaryHash !== undefined && msg.dictionaryHash !== undefined && msg.dictionaryHash !== opts.expectedDictionaryHash) {
      cb('onNotice')('DICTIONARY MISMATCH: server and console were built from different telemetry dictionaries. Reload the page.');
    }
  }

  function runStarted(msg) {
    wantBackfill = false; // the new run is received from its start
    ground.apply(msg, wall());
    clear(msg.runId === undefined ? null : msg.runId);
  }

  function packet(pkt) {
    const before = store.runId;
    const accepted = store.ingest(pkt, wall());
    if (store.runId !== before) { // store.ingest cleared itself: a run change seen on the packets first
      generation++;
      if (before !== null) ground.reset(store.runId);
      cb('onReset')();
      if (!accepted) return false;
    }
    if (accepted) cb('onPacket')(pkt);
    return accepted;
  }

  async function backfill() {
    const gen = generation;
    const res = await history.backfill(store.runId, { isCurrent: () => gen === generation });
    if (gen !== generation) return;
    const failed = Object.values(res.perApid).filter((r) => r.requested && r.error);
    // 404: the ground worker had not reached this run yet; another state follows.
    if (failed.some((r) => r.status === 404)) wantBackfill = true;
    else if (failed.length) cb('onNotice')('History unavailable (' + failed[0].error + '): charts start at the join.');
    if (res.merged) cb('onBackfilled')(res);
  }

  async function fillGap(gap) {
    if (!history) return;
    const gen = generation;
    const res = await history.alarmEvents(gap.runId, gap.since);
    if (gen !== generation) return;
    ground.applyEvents(gap.runId, res.events);
    if (!res.ok) cb('onNotice')('Alarm event history unavailable: the alarm list may be incomplete.');
  }

  // A ground service JSON message (state, link, alarm, ack_rejected).
  function message(msg) {
    const changed = ground.apply(msg, wall());
    if (!changed) return false;
    if (msg.type === 'ack_rejected') {
      cb('onNotice')('ACK refused' + (msg.alarmId === null || msg.alarmId === undefined ? '' : ' (alarm ' + msg.alarmId + ')') + ': ' + String(msg.reason).replace(/_/g, ' '));
    }
    if (msg.type === 'state' && wantBackfill && msg.runId === store.runId) {
      wantBackfill = false;
      busy = backfill();
    }
    const gap = ground.takeGap();
    if (gap) busy = fillGap(gap);
    return true;
  }

  return { hello, runStarted, packet, message, idle: () => busy };
}
