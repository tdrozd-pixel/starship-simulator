# Plan: build order item 48, slice 2 (ground service and shared console kit)

Status: plan only, nothing built. Produced by a read-only planning agent. Facts carry file:line. Own estimates are marked EST. Anything not readable at the source is marked UNVERIFIED.

## 1. Findings on the brief, the contract and existing code

1. **Framing and sequence logic are correct for CCSDS 133.0-B-2.**
   - Primary header: version 0, type 0, secondary-header flag 1, 11-bit APID, flags 0b11, 14-bit count, length = octets minus 1 (`flight_sw/src/Ccsds.cpp:68-73`).
   - JS check at `web/js/gnc/ccsds.js:34`; the 14-bit modular gap with the `> 0x2000` out-of-order rule is at `web/js/gnc/telemetryStore.js:177-181`.
   - The standard PDFs could not be text-extracted. The primary-header facts are confirmed only from implementation docs (sources in appendix B). UNVERIFIED against the normative text.
2. **The dictionary accepts APID 0x7FF** (`tools/telemetry/generate.py:147`, range 0..2047). 0x7FF is reserved for idle packets in 133.0-B-2 (secondary source). The validator should reject it.
3. **Time code.** Our secondary header is a CUC with 4 coarse and 2 fine octets and no P-field, counting from flight computer start. CCSDS 301.0-B-4 allows a P-field that is implicit by mission agreement, with an agency-defined epoch. The epoch code assignment could not be settled (sources conflict). Action: reword `gnc_packets.md.tmpl` to say "CUC, P-field implicit (not transmitted), agency-defined epoch = flight computer start". Do not claim a P-field code.
4. **The per-client gap count is wrong as link health.** A client's own queue overflow (`docs/protocol/telemetry_stream.md`, Delivery section) looks like a link gap in `store.counts[].lost`. The ground service must be the authority for per-APID received/lost, and the console header must use it (`gncMain.js:155-166` computes locally today).
5. **Client messages are ignored today** (`telemetry_stream.md:12`; no text handler at `TruthServer.cpp:48`). Acknowledging alarms is the first client-to-server action on this socket. This is the seam for commanding.
6. **The dictionary already reserves `limits {yellow:[lo,hi], red:[lo,hi]}`** (`generate.py:113-119`). Nothing consumes it.
7. **The console thresholds are hard-coded** (`gncModel.js:79-85,98-104,115`: NAV_STALE 1/3 s, gimbal 0.9/0.99, throttle 0.995). Move these into the dictionary.
8. **Raptor 3 thrust conflicts across public sources.** The repo uses 280 tf (SpaceX Aug 2024 card, quoted by SlashGear). Wikipedia now lists 250 tf sea level and 275 tf vacuum, citing a May 2026 SpaceX V3 update. No downlinked field depends on it; only the propellant reserve derivation does (about 12% shift). `docs/vehicle_reference.md` already hints at this. Flag it; do not change sim parameters here.
9. **The step loop is not touched.** Everything lives downstream of `SimRunner::deliver`. The only sim-thread change is a short, non-allocating `RunInfo` hand-off.

## 2. Third-party choices

No new dependencies.
- civetweb v1.16 stays (pinned in `cmake/Dependencies.cmake:49-51` with an existing SHA256 that was not re-verified).
- The archive uses `<cstdio>`/`<fstream>`, a hand-written CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) and `std::filesystem`.
- JSON is hand-built, in the style of `JsonMessages.cpp`.
- The web side uses the vendored uPlot 1.6.31 (unchanged).
- A tracked node unit-test runner is added (WP7). Node v20 is present.

## 3. Decisions, with the recommendation chosen

| # | Decision | Recommendation |
|---|---|---|
| D1 | Ground messages ride the existing `/ws/telemetry` socket as JSON text frames. Telemetry protocol 1 already says clients ignore unknown `type` values, so no new endpoint is needed. | Yes. Saves a slot against the 24-WebSocket cap (`TruthServer.hpp:55`). |
| D2 | History is HTTP `GET /api/v1/...`, not WebSocket. It returns ground frames (same codec as live), decimated and bounded. | Yes. A bulk replay through the per-client queue (600 droppable items, `TruthServer.hpp:57`) would be dropped or stall. |
| D3 | Any client may acknowledge alarms until sessions exist. The action goes through `GroundService::submit(OperatorAction)` with a position tag (empty for now). | Yes. |
| D4 | Archive on by default in `./archive/` (add to `.gitignore`). Flags: `--archive-dir DIR`, `--no-archive`. | Yes. A run is about 20 KB/s. |
| D5 | Move `web/js/gnc/gncPackets.generated.js` to `web/js/console/telemetry.generated.js`. | Yes. The kit must not import from `gnc/`. |
| D6 | Wire names: dictionary `yellow` = severity `caution`, `red` = `warning`. | Yes. |
| D7 | All numeric limits are PLACEHOLDERS (appendix A). | Yes. The user should confirm. |

## 4. Work packages (disjoint file ownership)

WP1 and the frozen header APIs in WP2 start first. WP2 headers are specified below so WP3 and WP5 can proceed in parallel.

### WP1: dictionary, limits, generator (python)

**Owns:** `telemetry/dictionary.json`, `tools/telemetry/generate.py`, `gnc_packets.md.tmpl`, `test_generate.py`, and the generated outputs.

**Schema for limits** (replaces the unused `[lo,hi]` check). Allowed on numeric fields, enum fields, boolean fields and individual `bits` entries.

```
"limits": {
  "yellow": [lo|null, hi|null],   // inside = nominal; outside = caution
  "red":    [lo|null, hi|null],   // must contain yellow; outside = warning
  "hysteresis": h,                // field units, >= 0
  "persistence": n,               // consecutive samples of this packet, 1..1000
  "modes": ["Ascent", ...],       // fsw mode enum names; omitted = always
  "ignore": [-1],                 // sentinel values, not evaluated
  "states": {"yellow": [...], "red": [...]},  // enum names or booleans
  "source": "estimate: ..."       // REQUIRED (project rule: every number sourced)
}
```

Validation: red contains yellow; hysteresis is smaller than the yellow width; mode names exist; every limit has `source`; reject APID 0x7FF.

**Generated outputs:**
- `sim_server/include/sim/server/ground/TelemetryTables.generated.hpp`, header-only with `inline constexpr` arrays:
  - `ParamDef{path, apid, offset, ParamType, bit, limitIndex, unit}`: every scalar flattened, arrays and records expanded (`guidance_control.engines[1].pitch`, `fsw_status.flags.enginesOn`).
  - `LimitDef{yellowLo, yellowHi, redLo, redHi, hysteresis, persistence, modeMask, ignore, yellowStates, redStates}`, with NaN meaning unbounded.
  - `PacketDef{apid, name, userDataLength, periodSec, firstParam, paramCount}`.
  - `kDictionaryVersion` and `kDictionaryHash` (FNV-1a 32 of canonical `json.dumps(sort_keys)`, independent of CRLF).
- `web/js/console/telemetry.generated.js`: today's content plus `PARAMS` and `LIMITS` (the same flat tables).
- `docs/telemetry/gnc_packets.md`: a new "Alarm limits" table with the source column.
- Wire bytes unchanged. Goldens are not touched. `version` stays 1.

**Tests added** (`test_generate.py`):
- Limit validation errors (missing source, red not containing yellow, bad mode name, APID 0x7FF).
- The flat table count equals the sum over packets.
- Offsets in `ParamDef` match the reference packer.
- `--check` still passes.

### WP2: ground core, pure C++ (no sockets, no clocks, deterministic)

**Owns:** new `sim_server/include/sim/server/ground/*.hpp`, `sim_server/src/ground/*.cpp` and `tests/test_ground.cpp`. Edits to `sim_server/CMakeLists.txt` and `tests/CMakeLists.txt` are coordinated with WP3 and kept to a few lines.

Frozen APIs (namespace `sim::server::ground`):

```cpp
// PacketDecoder.hpp
enum class DecodeError { None, TooShort, BadVersion, NotTelemetry, NoSecondaryHeader, LengthMismatch, UnknownApid, WrongUserLength };
struct PacketView { uint16_t apid; uint8_t seqFlags; uint16_t seq; double onboardTime; const uint8_t* user; uint16_t userLength; };
DecodeError parsePacket(const uint8_t* p, std::size_t n, PacketView& out) noexcept;  // validates against PacketDef
double readParam(const ParamDef&, const PacketView&) noexcept;       // bits -> 0/1, enums -> value
// SequenceTracker.hpp: same rule as JS (dup, gap = (seq-last-1)&0x3FFF, gap>0x2000 = out of order)
struct SeqResult { bool accepted; uint16_t lost; };
class SequenceTracker { SeqResult observe(uint16_t apid, uint16_t seq) noexcept; void reset() noexcept; };
// LimitChecker.hpp
enum class Level : uint8_t { Nominal, Caution, Warning };
struct LimitEvent { uint16_t param; Level from, to; double value; bool inhibited; };
class LimitChecker { bool evaluate(uint16_t param, double value, int mode, LimitEvent& out); void reset(); };
// AlarmManager.hpp
enum class AlarmState : uint8_t { Normal, ActiveUnacked, ActiveAcked, ReturnedUnacked };
enum class AlarmEventKind : uint8_t { Raised, Escalated, Deescalated, Acknowledged, Returned, Cleared, Inhibited };
struct Alarm { uint32_t id; std::string key; Level level; AlarmState state; double value; double raisedAt, ackedAt, rtnAt; uint16_t param; };
class AlarmManager { void onLimit(const LimitEvent&, double t); void onLink(key, Level, double t);
                     bool acknowledge(uint32_t id, double t); std::vector<Alarm> snapshot() const;
                     const std::deque<AlarmEvent>& events() const; };  // bounded: one alarm per key, event ring of 2000
// LinkMonitor.hpp: per-APID received/lost/lastSeq/lastGroundTime/lastOnboardTime/latency, stale rule, 10 s sim-time loss window, MET = max onboard time
// Archive.hpp, History.hpp: see sections 5 and 6
```

The tables are fixed-size, so no allocation on the packet path after construction.

### WP3: GroundService and server integration

**Owns:** `sim_server/include/sim/server/GroundService.hpp`, `sim_server/src/GroundService.cpp`, `GroundJson.hpp/.cpp`, `TruthServer.hpp/.cpp`, `SimRunner.hpp/.cpp`, `sim_server/main.cpp` and `sim_server/CMakeLists.txt`.

```cpp
struct RunInfo { uint32_t runId; uint64_t seed; bool idealSensors; uint8_t landingMode; double timeScale; };
struct GroundConfig { std::filesystem::path archiveDir; bool archive = true; };
class GroundService {
public:
  using Publish = std::function<void(std::string json, bool essential)>;  // set by TruthServer, enqueues on /ws/telemetry
  GroundService(GroundConfig, Publish);
  void start(); void stop();
  void beginRun(const RunInfo&);                  // sim thread: short mutex, no I/O, no allocation beyond a small copy
  void offer(const TelemetryItem&) noexcept;      // telemetry broadcaster thread: SPSC ring push, counts drops
  void submit(const OperatorAction&);             // civetweb thread: mutex-guarded queue (ack today, commands later)
  std::string joinJson() const;                   // state message for a joining client
  HistoryResult history(const HistoryQuery&) const;   // civetweb worker threads
  std::string runsJson() const; std::string alarmEventsJson(uint32_t run, uint64_t since, uint32_t limit) const;
};
```

**Threading and data flow:**
- sim thread -> `TelemetryRing` -> telemetry broadcaster (unchanged) -> live fan-out as before, then `ground.offer()`.
- The ground worker owns its own `TelemetryRing` (4096 slots, about 20 s). It runs the decoder, sequence tracker, limit checker, alarm manager, link monitor and archive appender.
- It publishes JSON via `Publish` under the endpoint mutex, taken only after the ground mutex is released. Lock order: endpoint mutex, then ground mutex. The worker never holds both.
- The archive is flushed every 100 ms and at run end. An atomic `committedBytes` bounds what HTTP readers may read, so reading while the writer appends is safe (default sharing on MSVC `fopen`).
- Wall clock is used for the archive file name and for the "everything silent" link rule. It never affects alarm logic or limit checks, which use only packet times.
- HTTP handlers (`mg_set_request_handler(ctx_, "/api/v1/", ...)`): at most 4 concurrent, else 503 (8 civetweb workers are not pinned by WebSockets: 32 threads minus 24 clients). Each handler reads only from the archive and the alarm and link snapshots.
- `TruthServer::telemetryJoin` adds `joinJson()` after hello and the current value table. `telemetry_.setTextHandler` parses `{"type":"ack",...}` (small hand parser) and calls `submit`.
- `SimRunner` gets `std::function<void(const RunInfo&)> onRunStart` in `SimRunnerConfig`, called right after `runId_.fetch_add(1)`. Nothing else changes.

### WP4: protocol docs and e2e

**Owns:** `docs/protocol/ground_service.md` (new, v1), `docs/protocol/telemetry_stream.md` (add a "Ground service messages" section, still protocol 1), `tools/e2e/server_smoke.py` and `tools/CLAUDE.md`.

**Server to client (JSON text, same socket):**
- `hello` gains `"ground": 1, "dictionaryVersion", "dictionaryHash", "stale": {apid: seconds}`.
- `run_started` gains `seed`.
- `state` is essential, sent on join and on run change: `{type, runId, met, groundTime, alarms:[Alarm], link:Link}`.
- `link` is droppable, at 2 Hz:
  ```
  {type, runId, met, groundTime, lossPercent, apids:{"272":{state:"ok|stale|none", received, lost, lastSeq, ageSec, onboardTime, latencyMs}}}
  ```
- `alarm` is essential, on every transition:
  ```
  {type, eventSeq, kind, t, alarm:{id, key, title, severity:"caution|warning", state:"active_unack|active_ack|rtn_unack|normal", value, unit, limit, raisedAt, ackedAt, rtnAt, apid}}
  ```
- `ack_rejected {alarmId, reason}`.

**Client to server:** `{type:"ack", alarmId}` and `{type:"ack_all"}`. Unknown messages are ignored.

**HTTP:**
- `GET /api/v1/runs` returns runs on disk and the current one, with seed, packet count and first/last ground time.
- `GET /api/v1/history?run=&apid=&from=&to=&points=&rank=<path>...`
  - `from`/`to` are onboard time [s]. `points` has default 1500 and hard max 4000.
  - Response is `application/octet-stream`: concatenated ground frames (`STLM`, type 1, existing 24-byte header). Headers: `X-Matched`, `X-Returned`, `X-Decimated`.
  - The index is keyed on groundTime. The query window is widened by a fixed latency margin, then filtered on onboard time.
  - Decimation is the existing min/max-bucket rule from `decimate.js`: `points/2` buckets, and in each the dominant normalized `rank` series contributes its min and max packet. The last packet is always kept. With no `rank`, uniform stride.
  - A single query scans at most 250k records (else 413).
- `GET /api/v1/alarms?run=&since=&limit=` returns events as JSON, limit at most 1000.
- Errors: `{"error": code, "message": text}` with 400/404/409/413/503. 409 means the archive's dictionary hash does not match, so ranking is refused but raw `stride` is still served.

**E2E additions** (no flight-outcome assertions):
- Join mid-run: `state` arrives, links reach OK for all 9 APIDs.
- Ack a synthetic alarm (test hook, see section 6).
- `history` returns at most `points` frames, with monotone onboard time.
- The archive file exists after the run, with its magic and run id.
- A stalled client does not break history.

### WP5: web kit, pure modules

**Owns:** new `web/js/console/` files.
- `ccsds.js`, moved from `gnc/`. It must still expose `decodeGroundFrame`.
- `dictionary.js`: APID names, enum label tables, `parseParam/resolveParam/isValidParam` (the generic half of `paramFormat.js`; the derived registry is injected).
- `telemetryStore.js`: `createTelemetryStore({groups, capacity})`. Groups are supplied by the console (the GNC `GROUPS` move to `gnc/gncGroups.js`). Adds `backfill(frames)`: it decodes frames older than the oldest live sample per group and rebuilds the ring once. Backfilled frames bypass loss/sequence accounting.
- `historyClient.js`: fetches `/api/v1/history` per APID (injected `fetch`), decodes frames, and passes them to `store.backfill`. Order on join: open the socket and read hello; fetch history with `to` = first live onboard time minus epsilon; backfill.
- `groundModel.js`: reduces `state/link/alarm` messages into `{alarms, link, met}`, with a fallback to local wall-clock staleness when the server sends none.
- `alarmModel.js`: ordering (unack first, then severity, then age), banner text, counts, ack message builders.
- `headerModel.js`: MET text, link badge, loss and latency, staleness rows from the link model.
- `decimate.js`, moved unchanged.

### WP5b: web kit, DOM modules

**Owns:** `web/js/console/`.
- `header.js`: common header builder (MET, link, staleness popover, alarm banner with ack button, notice slot).
- `widgets.js`: `h`, `textCell`, `panel`, the generic builders (`readouts`, `lamps`, `table`, `details`, `note`, `stack`, `chart`) and `registerWidget(type, builder)`.
- `charts.js`, `canvasUtil.js`, `perfMonitor.js`, and `timeline.js` (timeline draw takes `colors` and `labelFn`).

### WP6: GNC refactor onto the kit

**Owns:** `web/js/gnc/*`, `web/gnc/index.html`, `web/gnc/gnc.css`.
- GNC keeps: `gncModel.js`, `regimes.js`, `gncGroups.js`, `gncPackets.js` (re-exporting the generated tables), `chartDefs.js` (engine expansion), the map, gimbal, attitude and corridor views, and `navInterpolator.js`.
- Header: link and staleness come from `groundModel`. The `#alarm-slot` is wired to the banner.
- Replace `NAV_STALE_*`, `GIMBAL_*` and `THROTTLE_MAX_*` console thresholds with the dictionary limits. Remove the old constants; point the existing lamp unit tests at the limit tables.
- Preserve the test hooks `__gncInject`, `__gncState`, `__gncCharts`, `__gncPerf`.
- The no-truth and no-three guards stay.

### WP7: web tests and tooling

**Owns:** `web/tests/*`.
- Update imports in `gncUnit.js` and `unit.js` for the moved modules.
- Add `web/tests/run_unit_node.mjs`, tracked. (The scratchpad copies `run_unit.mjs` plus a loader that maps `three` show the shape: set `globalThis.window`/`document` stubs, then `import unit.js`.)
- Add `kitUnit.js` for the kit modules.
- Extend `gnc_checks.py` (Playwright, run elsewhere) with the banner and ack flow.

### WP8: docs (after the above)

See section 8. Also add `tools/e2e/alarm_audit.py`: report-only. It runs a nominal seed-1 flight and prints alarm counts per key so limits can be tuned (EEMUA nuisance check). It is not a unit test and asserts nothing about flight.

## 5. Archive file format (`.tlmarc`, little-endian, append-only)

File name: `run<runId>_<UTC yyyymmddThhmmssZ>.tlmarc`. The `runId` is a per-process counter, so the timestamp makes names unique across launches. A sibling `.events.jsonl` receives one line per alarm event.

**Header, 64 bytes:**

| Field | Type |
|---|---|
| magic | `"STLMARC1"` (8 bytes) |
| formatVersion | u16 = 1 |
| headerSize | u16 = 64 |
| runId | u32 |
| seed | u64 |
| dictionaryVersion | u32 |
| dictionaryHash | u32 |
| timeScale | f64 |
| startUnix | i64 (informational) |
| flags | u32 (bit0 ideal sensors, bit1 landing = catch) |
| reserved | zero-filled to 64 |

**Record** (14 bytes plus packet):

| Field | Type |
|---|---|
| sync | u16 = 0xA55A |
| length | u16 |
| groundTime | f64 |
| crc16 | u16 (CRC-16/CCITT-FALSE over length, groundTime, packet) |
| packet | bytes |

**Recovery:**
- A short or bad-CRC tail ends the stream. The reader reports `truncatedTail`.
- Mid-file damage triggers a scan for the next sync word with a valid CRC, counting `skippedBytes`.
- A reader refuses `formatVersion` greater than 1 and `headerSize` below 64.

**Index:** no sidecar file. While writing, an in-memory sparse index of (groundTime, offset) every 256 records is kept. On opening a closed archive, one sequential scan rebuilds it (a 10-minute run is about 12 MB and takes milliseconds). A footer/index for O(1) open is deferred.

## 6. Alarm model and tests

### Model

A simplified ISA-18.2 lifecycle in the style of Yamcs. Pending (persistence not yet met) is internal and never shown. Shelving is not implemented. State-based suppression is the `modes` list.

States: Normal, ActiveUnacked, ActiveAcked, ReturnedUnacked.

Transitions:
- Normal -> ActiveUnacked: `persistence` consecutive samples at or beyond a limit (raised, severity from the level).
- ActiveUnacked -> ActiveAcked: ack.
- ActiveAcked -> Normal: return to normal (cleared).
- ActiveUnacked -> ReturnedUnacked: return to normal before ack.
- ReturnedUnacked -> Normal: ack.
- ReturnedUnacked -> ActiveUnacked: re-triggered (same alarm id while the record is not Normal).
- Escalation caution -> warning: `persistence` samples; an acked alarm reverts to ActiveUnacked.
- De-escalation: no re-alert.

Return to normal needs the value inside the yellow range shrunk by `hysteresis` for `persistence` samples. Leaving an enabled mode, or an `ignore`d value, inhibits the alarm: it returns with event kind `inhibited`.

Staleness: `staleAfter = max(1.0 s, 2.5 x nominal period)`. This matches the console's existing 1.0 s and 2.5 s. Stale APIDs keep their last value; they raise a `link.<apid>` caution. When all APIDs are stale it raises a warning (`link.all`). Link loss over a 10 s sim window raises a caution above 2% and a warning above 10%.

### C++ tests (`tests/test_ground.cpp`)

- Decoder: golden bytes from the generated encoder round-trip for every packet, plus each `DecodeError` case.
- Sequence: wrap at 16383, duplicate, out-of-order, gap count, reset on run change.
- Limits: persistence boundary (n-1 then n samples), hysteresis chatter around a threshold, enum and bit states, `ignore`, mode gating, escalation and de-escalation.
- Alarms: all transitions above, bounded table, event ring bound, re-raise gets same id until Normal.
- Link and staleness thresholds; MET from packets.
- Archive: round trip; bit-flip mid-file with resync; truncated tail; bad magic, version and header size; query reads while a writer appends.
- History: `points` bound, last packet kept, time window filter, rank picks spikes, 413 on scan cap.
- Flight unaffected: the existing `telemetry_stream_matches_golden` is untouched; add a test that the first 0.9 s of seed-1 downlink bytes are identical with and without `onRunStart` set.
- Server: `ground_join_json`, HTTP history handler against an in-memory archive, ack through `submit`.

## 7. Risks and gotchas

**MSVC/Windows**
- `/W4` with `/WX`: the generated tables need explicit narrowing casts. Use `std::bit_cast` for f32/f64 reads, as `TelemetryFrame.cpp` does.
- C4324 warnings on aligned ring structs (same suppression as `TelemetryRing.hpp`).
- `fopen`/`std::ofstream` sharing: verify read-while-write works; if a reader fails, open the writer with `_fsopen(..., _SH_DENYNO)`.
- Archive paths with non-ASCII characters: use `std::filesystem::path`, not `char*`.
- Path separators in file names, CRLF in `.jsonl` (write `\n` only).

**GCC/Clang:** `-Wshadow` on the struct names in `ParamDef`; avoid `std::format`.

**Other risks**
- The WS cap and worker threads are shared with HTTP. The 4-request limit and 503 handling bound it.
- Ordering between an alarm message and the packet that raised it is not guaranteed on the wire; clients key on `t`.
- A large `state` message on join: alarm count is bounded by about 120 keys.
- Placeholder limits may produce nuisance alarms; the audit script exists for that. Do not tie them to test pass/fail.
- A store `backfill` bug could corrupt chart rings. It needs its own unit tests (merge ordering, overlap, run change).
- The 4 ms-scale latency jitter makes groundTime and onboard time orderings differ slightly. The widened window plus filter handles it.
- Dictionary hash mismatch between archive and server: 409 path above.

**Deferred**
- Commanding, sessions and permissions (only the `OperatorAction` seam).
- Shelving, audible alerts, derived-parameter alarms (gimbal magnitude and differential throttle stay console derived lamps).
- Footer index, archive retention/compaction, replay as a live stream, binary history for non-packet data.
- Flight-rule events as a separate event class, and the other consoles.

## 8. CLAUDE.md and build_order edits after landing

- Root `CLAUDE.md`: status line (ground service, alarm and archive features); layering note (ground service lives in `sim_server`); telemetry dictionary section (limits schema, `source` required; generated files now include `sim_server/include/sim/server/ground/TelemetryTables.generated.hpp` and `web/js/console/telemetry.generated.js`); the node unit-test command (`node web/tests/run_unit_node.mjs`); `tools/e2e/alarm_audit.py` as a report-only tool.
- `sim_server/CLAUDE.md`: replace the "Planned: ground service" bullet with `GroundService` (worker thread, ring, archive, alarms, `/api/v1`); add the lock-order rule and the 4-request HTTP cap.
- `web/CLAUDE.md`: pure-module list moves to `console/`; kit rules (the kit never imports from `gnc/`; consoles register widgets; the store collects every packet regardless of screen); update the "consoles must use downlinked telemetry only" line to mention the ground service.
- `tests/CLAUDE.md`: add `test_ground`; the `.tlmarc` format is a contract with its own tests.
- `tools/CLAUDE.md`: generator outputs list; add the e2e history/archive checks.
- `docs/architecture.md` (Ground segment): replace "(planned)" with the built set and note the `/api/v1` split; keep commanding and sessions as planned.
- `docs/build_order.md` row 48: Done so far, add ground service, limits/alarms, archive, history, console kit, GNC on kit. To do: other positions, commanding, sessions. Row 29 unchanged; mention the ground link-loss alarm only.
- `docs/telemetry/gnc_packets.md` is generated; the template carries the CUC wording from finding 3.
- `docs/vehicle_reference.md`: note the 250 vs 280 tf conflict.
- `web/README.md`: the alarm slot is no longer "reserved".

## Appendix A: proposed limits (all PLACEHOLDERS unless a public source is named)

Persistence is in samples of that packet. "Flight modes" = Ascent through CatchFinal (not Prelaunch, Landed or Caught). Mode names are those in `dictionary.json` `enums.mode`.

| Parameter | Unit | Yellow | Red | Hyst | Pers | Modes | Source / derivation |
|---|---|---|---|---|---|---|---|
| `fsw_status.propellant` | kg | lo 30000 | lo 15000 | 1000 | 10 | flight | Derived: 3 SL engines at the 40% floor burn 3 x 0.40 x 280 tf / 350 s = 960 kg/s (Isp from the repo's performance card; HopperParams.hpp:60,63), so reserve is about 31 s and about 16 s. EST. At 250 tf the figures lengthen about 12%. |
| `navigation.positionSigmaEast`, `...North` | m | hi 0.3 | hi 1.0 | 0.05 | 25 | flight | EST: red about the catch funnel at the seat (about 1.2 m; `catch_status.lateralLimit` description). |
| `navigation.gnssUpdateAge` | s | hi 1.0 | hi 3.0 | 0.2 | 1 | flight, ignore -1 | Same values as `gncModel.js` NAV_STALE_AMBER/RED (EST); GNSS 10 Hz (`Sensors.hpp`). |
| `navigation.altimeterUpdateAge` | s | hi 1.0 | hi 3.0 | 0.2 | 1 | Descent, FinalDescent, Catch*, ignore -1 | EST; altimeter 50 Hz. |
| `guidance_control.attitudeError[0..2]` | rad | +-0.0873 (5 deg) | +-0.1745 (10 deg) | 0.01 | 10 | flight | EST (catch window tilt is 3 deg, `TowerParams.hpp:79`). |
| `navigation.angularRate[0..2]` | rad/s | +-0.35 | +-0.70 | 0.03 | 10 | flight | EST (about 20 and 40 deg/s). |
| `actuator_feedback.engines[i].pitch`, `.yaw` | rad | +-0.2356 (13.5 deg) | +-0.2592 (14.85 deg) | 0.005 | 10 | flight | 90% and 99% of the 15 deg gimbal limit (`HopperParams.hpp:91`, EST; fractions as `gncModel.js` GIMBAL_WARN/LIMIT). Per axis, not vector magnitude. |
| `guidance_control.engines[i].throttle` | fraction | hi 0.995 | none | 0.01 | 50 | flight | Saturation = control authority exhausted; console THROTTLE_MAX_FRACTION (EST). Floor 0.40 from public Wikipedia infobox. |
| `actuator_feedback.engines[i].valid`, `engine_status.engines[i].valid` | bool | false | none | n/a | 10 | flight | Sensor-validity flag; EST persistence. |
| `engine_status.engines[i].state` | enum | Inhibited | none | n/a | 1 | always | RVac flow-separation inhibit (12 kPa EST, `vehicle_reference.md`). |
| `gnss.fixType` | enum | Standalone (modes CatchApproach, Hold, Final) | None (flight modes) | n/a | 5 | as stated | Catch needs RTK (`catch_status.flags.rtkOk`). EST. |
| `gnss.satellitesUsed` | count | lo 6 | lo 4 | 0 | 10 | flight | 4 = minimum for a 3-D fix plus receiver clock (GNSS fundamentals); 6 EST. |
| `gnss.horizontalSigma` | m | hi 0.5 | hi 2.0 | 0.05 | 5 | flight | Sim presets: RTK 0.015, standalone 1.5 (`Sensors.hpp:87,103`). Public class reference: ZED-F9P datasheet, RTK 0.01 m + 1 ppm CEP, PVT 1.5 m CEP (a receiver datasheet, not Starship data). |
| `gnss.verticalSigma` | m | hi 1.0 | hi 4.0 | 0.1 | 5 | flight | Sim presets 0.03 and 3.0 (`Sensors.hpp:88,104`). EST. |
| `fsw_status.flags.navValid` | bool | none | false | n/a | 10 | flight | EST. |
| `catch_status.flags.aborted` | bool | none | true | n/a | 1 | always | The catch abort already flies the pad fallback (dictionary `catch_status`). |
| `link.<apid>` stale | s | age > max(1.0, 2.5 x period) | all APIDs stale | n/a | n/a | always | Matches console STALE_AFTER 1.0 and 2.5 (`gncModel.js:12-13`). |
| `link.loss` | % over 10 s | hi 2 | hi 10 | 0.5 | n/a | always | EST; downlink placeholder loss is 0.1% (`Downlink.hpp:50`). |

No limits on chamber pressure or thrust: they are not downlinked. Public context only: 280 tf and 350 s at 1525 kg (SpaceX Aug 2024 card as reported by SlashGear and the repo); 40 to 100% throttle (Wikipedia infobox); the 350 bar chamber pressure was a 2023 test figure.

## Appendix B: sources (what was read and what could not be)

**Read and used**
- ECSS-E-ST-70-41C: https://ecss.nl/wp-content/uploads/2016/06/ECSS-E-ST-70-41C15April2016.pdf . The PDF could not be text-extracted. Only its table of contents was used (6.5 ST[05], 6.12 ST[12]), plus the ESA operations procedure https://archives.esac.esa.int/hsa/legacy/operations/fop/procedures/H_FCP_DHS_3028.pdf , which defines the REP-number as the count of consecutive samples that must pass or fail a check before the monitoring status changes. That is what `persistence` mirrors. The ST[05] severity classes (informative, low, medium, high) are UNVERIFIED here.
- Yamcs alarms: https://docs.yamcs.org/yamcs-server-manual/processors/alarms/ (lifecycle inspired by ISA-18.2; clears after ack plus return to normal; latching and auto-ack exist but are off) and https://docs.yamcs.org/yamcs-server-manual/mdb/alarm-definitions/ (levels normal, watch, warning, distress, critical, severe; `minViolations`). Hysteresis in Yamcs UNVERIFIED.
- ISA-18.2 states, via vendor and standards pages, not the standard text: https://documentation.iconics.com/v10.97.3/Content/Alarming/Alarm%20Server/Alarm%20References/alarm-state-transition-diagram.htm (Normal, Unacknowledged, Acknowledged, Returned-to-Normal) and https://reference.opcfoundation.org/Core/Part9/4.8 (shelved, suppressed, out of service remain functional; latched needs explicit reset).
- EEMUA 191 numbers via Emerson "Alarm Management by the Numbers": https://d1-live.emerson.com/documents/automation/article-alarm-management-by-numbers-deltav-en-38292.pdf (about 5/15/80% priority split, steady rate under 1 alarm per 10 min, flood above 10 per 10 min). Guidelines only; used for the audit script's targets, not enforced.
- CCSDS 133.0-B-2, secondary sources only: https://docs.rs/space-packet/latest/space_packet/index.html (flags 0b11 = unsegmented; length = octets - 1; APID 0x7FF idle) and https://fprime.jpl.nasa.gov/devel/docs/reference/system-functional/ccsds-protocol/ . The official https://ccsds.org/Pubs/133x0b2e2.pdf could not be extracted.
- CCSDS 301.0-B-4: the draft https://public.ccsds.org/review/CCSDS%20301.0-P-4.1/301x0p41.pdf and https://docs.rs/spacepackets/0.6.0/spacepackets/time/index.html . They agree on P-field structure (coarse octets 1 to 4, fine octets 0 to 3) but disagree on the epoch code assignment. UNVERIFIED.
- Raptor: https://en.wikipedia.org/wiki/SpaceX_Raptor (Raptor 3: 250 tf sea level and 275 tf vacuum per a May 2026 SpaceX update; 1525 kg) and https://www.slashgear.com/1658725/space-x-raptor-3-engine-details-everything-we-know (280 tf, 350 s, 1525 kg). The two thrust figures conflict; not resolved. The 350 bar and 269 tf figures come from a 2023 test report.
- GNSS class reference: u-blox ZED-F9P datasheet, https://www.mouser.com/datasheet/2/813/ZED_F9P_Data_Sheet-2489427.pdf .

**Repo files cited:** `docs/architecture.md:26-71,89-101`, `docs/protocol/telemetry_stream.md`, `telemetry/dictionary.json`, `tools/telemetry/generate.py`, `sim_server/src/TruthServer.cpp:144-153,227-282`, `sim_server/include/sim/server/TruthServer.hpp:55-57,82`, `sim_server/include/sim/server/WsEndpoint.hpp:33`, `web/js/gnc/telemetryStore.js`, `web/js/gnc/gncMain.js`, `web/js/gnc/gncModel.js`, `web/js/gnc/decimate.js`, `sim_vehicle/include/sim/vehicle/HopperParams.hpp`, `sim_vehicle/include/sim/vehicle/Sensors.hpp`, `sim_vehicle/include/sim/vehicle/TowerParams.hpp`, `flight_sw/src/Ccsds.cpp`.
