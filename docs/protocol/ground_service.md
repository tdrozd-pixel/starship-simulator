# Ground service protocol, version 1

The ground service is the part of `sim_server` that sits behind the downlink: it decodes the ground frames the comms model delivers, tracks link health, evaluates alarm limits, keeps an alarm lifecycle, writes a per-run archive and serves history. Consoles use it for everything that is derived from the downlink (link state, alarms, history). It never sees truth; its only input is the same CCSDS packets a console receives (`docs/protocol/telemetry_stream.md`).

Status: version 1. Build order item 48, slice 2 (`docs/ground_segment_plan.md`). The ground service has no sessions, roles or commanding yet. TODO(phase 10, item 48): sessions, roles and commanding.

Every numeric threshold in this document that is marked **PLACEHOLDER** is an estimate chosen for the simulator, not a real operations rule. Limits come from `telemetry/dictionary.json` (documented in `docs/telemetry/gnc_packets.md`); this document defines only how they are delivered.

## Transport

- Live messages: the existing WebSocket `/ws/telemetry` on the same port as the truth stream (default 8080). No new socket (decision D1).
- Ground messages are **JSON text frames**. Binary frames on the socket are unchanged ground frames (`STLM`, see `telemetry_stream.md`).
- Clients must ignore unknown JSON `type` values, unknown fields and unknown binary frame types.
- History and archive access: HTTP `GET /api/v1/...` on the same port (decision D2). Bulk data never goes through the WebSocket, whose per-client queue is bounded and droppable.
- All sim times in this document are sim seconds, not wall clock. `groundTime` is the sim time at which the ground received a packet (the `groundReceiveTime` of the ground frame). `onboardTime` is the time from the CUC secondary header of a packet. `met` (mission elapsed time) is the largest `onboardTime` seen in the current run, [s].
- JSON numbers are finite; a value that is not available is `null`.

## Delivery classes

| Class | Meaning |
|---|---|
| essential | Never dropped by the per-client queue. A client that cannot drain at all is disconnected and gets a fresh `hello` and `state` on reconnect. |
| droppable | May be dropped when the client's queue is full; the next message supersedes it. |

## JSON messages, server to client

### hello (extended)

Sent once when the socket opens (essential). The telemetry fields are defined in `telemetry_stream.md`; the ground service adds four.

| Field | Type | Notes |
|---|---|---|
| ground | int | ground service protocol version, 1. Absent when the server has no ground service |
| dictionaryVersion | int | `version` of `telemetry/dictionary.json` the server was built with |
| dictionaryHash | int | u32, FNV-1a 32 of the canonical (sorted keys) JSON of the dictionary; line endings do not affect it. A console built against a different dictionary should warn |
| stale | object | map from APID (decimal string) to the staleness threshold `staleAfter` [s] for that APID, see "Staleness" |

```json
{
  "type": "hello", "stream": "telemetry", "protocol": 1, "runId": 3, "timeScale": 1.0,
  "apids": { "fsw_status": 256, "mission_config": 257, "navigation": 272,
             "guidance_control": 288, "actuator_feedback": 304, "flap_status": 305, "gnss": 320,
             "engine_status": 336, "catch_status": 352, "catch_config": 353 },
  "ground": 1, "dictionaryVersion": 1, "dictionaryHash": 2863311530,
  "stale": { "256": 1.0, "257": 2.5, "272": 1.0, "288": 1.0, "304": 1.0, "305": 1.0,
             "320": 1.0, "336": 1.0, "352": 1.0, "353": 2.5 }
}
```

### run_started (extended)

Essential. Sent when a new run begins. Adds `seed`, the master seed of the run (u64, as a JSON number; values above 2^53 are not expected because seeds are small, but a client must treat it as informational). On `runId` change clients clear history, link and alarm state; a `state` message follows.

```json
{ "type": "run_started", "runId": 4, "seed": 1 }
```

### state

Essential. Sent on join (after `hello` and the current value table, see "Join behaviour") and again whenever the run changes. It is a full snapshot of the ground derived state; the client replaces its alarm table and link model with it.

| Field | Type | Notes |
|---|---|---|
| runId | u32 | current run |
| met | f64 or null | [s], null before any packet |
| groundTime | f64 | latest sim time known to the ground [s] |
| alarms | Alarm[] | every alarm whose state is not `normal`, bounded (about 120 keys) |
| link | Link | the same object as the body of a `link` message, without `type` |
| lastEventSeq | u64 | `eventSeq` of the newest alarm event included in this snapshot (0 before any); the client applies `alarm` messages with a greater `eventSeq` and ignores the rest |

`Alarm` object (also used by `alarm` messages):

| Field | Type | Notes |
|---|---|---|
| id | u32 | stable while the alarm record is not `normal`; a re-trigger keeps the id |
| key | string | stable identity, `<packet>.<param path>` (for example `navigation.gnssUpdateAge`) or `link.<apid>`, `link.all`, `link.loss` |
| title | string | human text, generated by the server from the parameter name (for example `Gnss update age`); consoles may prefer their own text keyed on `key` |
| severity | `"caution"` or `"warning"` | dictionary `yellow` = `caution`, `red` = `warning` (decision D6) |
| state | string | `active_unack`, `active_ack`, `rtn_unack`, `normal` |
| value | number, boolean or null | the value that caused the latest transition; booleans and flag bits as `true`/`false`, enums as their numeric value (the server tables carry no enum names, a console maps them with its own tables), `null` for link alarms |
| unit | string | `""` when none |
| limit | string | human text of the limit that was violated, for example `"> 1 s"` (state limits read `state = 0`, `state in {a, b}`, `state = false`) |
| raisedAt | f64 | onboard time of the sample that raised it [s]; for link alarms, ground time |
| ackedAt | f64 or null | [s], null until acknowledged |
| rtnAt | f64 or null | [s], null until returned to normal |
| apid | u16 | APID of the packet the parameter lives in (0 for `link.all` and `link.loss`) |

```json
{
  "type": "state", "runId": 4, "met": 41.37, "groundTime": 41.41,
  "alarms": [
    { "id": 7, "key": "navigation.gnssUpdateAge", "title": "GNSS update age",
      "severity": "caution", "state": "active_unack", "value": 1.34, "unit": "s",
      "limit": "> 1.0 s", "raisedAt": 40.11, "ackedAt": null, "rtnAt": null, "apid": 272 }
  ],
  "link": { "runId": 4, "met": 41.37, "groundTime": 41.41, "lossPercent": 0.0, "apids": {} }
}
```

### link

Droppable, at 2 Hz of sim time while a run is in progress. Authority for per-APID received and lost counts: the ground service counts at the point of the comms model output, so a slow client's own queue overflow does not appear as link loss (it does in the client's local sequence tracking, which is why consoles should use this message for link health).

| Field | Type | Notes |
|---|---|---|
| runId | u32 | |
| met | f64 or null | [s] |
| groundTime | f64 | [s] |
| lossPercent | f64 | lost / (received + lost) over the last 10 s of sim time, all APIDs, [percent] |
| apids | object | key = APID as decimal string |

Per APID object:

| Field | Type | Notes |
|---|---|---|
| state | string | `ok`, `stale` or `none` (no packet of this APID yet in this run) |
| received | u64 | packets received this run |
| lost | u64 | packets lost this run, from sequence count gaps |
| lastSeq | u16 or null | last accepted 14-bit sequence count |
| ageSec | f64 or null | `groundTime` minus the ground time of the last packet [s] |
| onboardTime | f64 or null | onboard time of the last packet [s] |
| latencyMs | f64 or null | groundReceiveTime minus onboard time of the last packet [ms] |

```json
{
  "type": "link", "runId": 4, "met": 41.37, "groundTime": 41.41, "lossPercent": 0.12,
  "apids": {
    "272": { "state": "ok", "received": 2068, "lost": 2, "lastSeq": 2069,
             "ageSec": 0.02, "onboardTime": 41.36, "latencyMs": 50.0 },
    "353": { "state": "none", "received": 0, "lost": 0, "lastSeq": null,
             "ageSec": null, "onboardTime": null, "latencyMs": null }
  }
}
```

### alarm

Essential. One message for every alarm transition (raise, escalation, de-escalation, acknowledge, return to normal, clear, inhibit). Carries the alarm after the transition.

| Field | Type | Notes |
|---|---|---|
| eventSeq | u64 | strictly increasing per run, starts at 1; the same numbering as `/api/v1/alarms` |
| kind | string | `raised`, `escalated`, `deescalated`, `acknowledged`, `returned`, `cleared`, `inhibited` |
| t | f64 | sim time of the transition [s] (the time of the causing sample for limit alarms, ground time for link alarms and acknowledgements) |
| alarm | Alarm | after the transition; `state` is `normal` for `cleared` |

```json
{
  "type": "alarm", "eventSeq": 12, "kind": "raised", "t": 40.11,
  "alarm": { "id": 7, "key": "navigation.gnssUpdateAge", "title": "GNSS update age",
             "severity": "caution", "state": "active_unack", "value": 1.34, "unit": "s",
             "limit": "> 1.0 s", "raisedAt": 40.11, "ackedAt": null, "rtnAt": null, "apid": 272 }
}
```

### ack_rejected

Essential, sent only to the client whose `ack` was refused.

| Field | Type | Notes |
|---|---|---|
| alarmId | u32 or null | the id from the request, null for `ack_all` failures |
| reason | string | `unknown_alarm` (no such id in this run), `not_acknowledgeable` (state is `active_ack` or `normal`), `no_run` (no run in progress), `malformed` |

```json
{ "type": "ack_rejected", "alarmId": 7, "reason": "not_acknowledgeable" }
```

## JSON messages, client to server

Any client may acknowledge until sessions exist (decision D3). The action is recorded with an operator position tag, empty for now. Unknown or malformed messages are ignored (a `malformed` `ack` that parses far enough to find its type is answered with `ack_rejected`).

| Message | Effect |
|---|---|
| `{ "type": "ack", "alarmId": 7 }` | acknowledges one alarm: `active_unack` to `active_ack`, `rtn_unack` to `normal` |
| `{ "type": "ack_all" }` | acknowledges every alarm that is `active_unack` or `rtn_unack`; no rejection message when there is nothing to acknowledge |

The result is observed as `alarm` messages with `kind` `acknowledged`; there is no direct reply on success.

## Alarm lifecycle

A simplified ISA-18.2 lifecycle in the style of Yamcs. Pending (limit crossed but `persistence` not yet met) is internal and never shown. Shelving is not implemented. State based suppression is the dictionary `modes` list.

States, with wire names:

| Wire name | Meaning |
|---|---|
| `active_unack` | active and not acknowledged |
| `active_ack` | active and acknowledged |
| `rtn_unack` | returned to normal before it was acknowledged |
| `normal` | no alarm (a record in this state is removed from `state.alarms`) |

Transitions:

| From | To | Cause | Event kind |
|---|---|---|---|
| normal | active_unack | `persistence` consecutive samples at or beyond a limit | `raised` |
| active_unack | active_ack | ack | `acknowledged` |
| active_ack | normal | return to normal (and cleared) | `cleared` |
| active_unack | rtn_unack | return to normal before ack | `returned` |
| rtn_unack | normal | ack | `acknowledged` (one event; its alarm `state` is `normal`, there is no separate `cleared`) |
| rtn_unack | active_unack | re-triggered; same alarm id | `raised` |
| active_* | same state, severity warning | escalation caution to warning after `persistence` samples; an `active_ack` alarm reverts to `active_unack` | `escalated` |
| active_* | same state, severity caution | de-escalation warning to caution; no re-alert, state unchanged | `deescalated` |

Return to normal requires the value inside the yellow range shrunk by `hysteresis` for `persistence` samples. Leaving an enabled mode, or a value in the `ignore` list, inhibits the alarm: it is removed and the event kind is `inhibited` (open point: the plan does not say which state follows; this document treats `inhibited` as a direct move to `normal`).

Severity: a field outside its yellow range is `caution`, outside its red range is `warning`. `persistence` counts consecutive samples of that packet.

## Test hook

`sim_server --ground-selftest` (off by default, prints a warning) enables `GET /api/v1/selftest/alarm`, which raises a synthetic caution alarm with key `selftest.synthetic` (apid 0, no value), and `GET /api/v1/selftest/clear`, which returns it to normal. Without the flag both answer 404. It exists for `tools/e2e/server_smoke.py` and is not part of the protocol.

## Staleness and link loss

All values below are **PLACEHOLDERS** (estimates), except that they match the console constants they replace (1.0 s and 2.5 x period).

- `staleAfter(apid) = max(1.0 s, 2.5 x nominal period of the packet)`, where the period comes from the dictionary `rate`. A 1 Hz packet is stale after 2.5 s, 10 Hz and faster after 1.0 s. The map is sent in `hello.stale`.
- An APID with no packet in the run is `none` and does not raise an alarm. After the first packet, an age above `staleAfter` makes it `stale`, keeps its last value, and raises caution `link.<apid>`. When every APID that has been seen is stale, `link.all` raises a warning.
- Loss: lost over received plus lost across all APIDs in a **10 s window of sim time**. Above **2 percent** raises caution `link.loss`; above **10 percent** a warning. Hysteresis 0.5 percent. (The placeholder downlink model loses 0.1 percent.)
- A wall clock based rule ("everything silent", for example while the sim is paused) may mark all APIDs `stale` in `link` messages; wall time never affects limit checks or the alarms derived from packet values, which use packet times only. The one exception is `link.all`: it needs a wall clock (the ground service's monotonic clock) because no packet times advance when the downlink is silent. That alarm is therefore not reproducible on replay.

## HTTP API

Base path `/api/v1`. All responses carry `Cache-Control: no-store`. At most **4** HTTP requests are served concurrently; further requests are answered 503 immediately (the web server workers are shared with WebSocket clients). Clients retry with backoff.

### Error body

```json
{ "error": "dictionary_mismatch", "message": "archive dictionary hash 3405691582 does not match server 2863311530; ranking refused" }
```

| Status | `error` | Meaning |
|---|---|---|
| 400 | `bad_request` | missing or malformed parameter, unknown APID, `from` greater than `to` |
| 404 | `not_found` | run or file does not exist (and is not the current run) |
| 409 | `dictionary_mismatch` | the archive was written with a different dictionary hash than this server. Requests with `rank=` are refused (parameter offsets cannot be trusted); the same request without `rank` is served with uniform stride decimation |
| 413 | `too_large` | the query would scan more than **250000** records; narrow `from`/`to` |
| 503 | `busy` | the concurrency cap of 4 was reached, or the archive is unavailable |

### GET /api/v1/runs

Runs on disk plus the current one, newest first. JSON.

```json
{
  "current": 4,
  "runs": [
    { "runId": 4, "file": "run4_20261125T101500Z.tlmarc", "seed": 1, "current": true,
      "packets": 18211, "firstGroundTime": 0.05, "lastGroundTime": 41.41,
      "dictionaryHash": 2863311530 },
    { "runId": 3, "file": "run3_20261125T100100Z.tlmarc", "seed": 1, "current": false,
      "packets": 53012, "firstGroundTime": 0.05, "lastGroundTime": 118.2,
      "dictionaryHash": 2863311530 }
  ]
}
```

`firstGroundTime` and `lastGroundTime` are sim seconds [s]; for a finished run they come from a scan of the file (sparse index), for the current run from the live index.

### GET /api/v1/history

| Parameter | Type | Notes |
|---|---|---|
| run | u32 | default: the current run |
| apid | u16 | required, one APID per request, decimal or `0x` hex |
| from, to | f64 | window in **onboard time** [s]; default the whole run |
| points | int | maximum frames returned; default **1500**, maximum **4000** (a larger value is clamped to 4000, not rejected) |
| rank | string, repeatable | parameter path (for example `navigation.positionSigmaEast`); ranks the points to keep when decimating |

Response 200: `Content-Type: application/octet-stream`, the body is the **concatenation of ground frames** (`STLM`, type 1, the existing 24-byte header followed by the unchanged CCSDS packet), in ascending onboard time, so a client decodes them with the same codec as live frames.

| Header | Meaning |
|---|---|
| X-Matched | number of packets in the window before decimation |
| X-Returned | number of frames in the body |
| X-Decimated | `1` when `X-Returned` is less than `X-Matched`, else `0` |

Window selection: the archive index is keyed on `groundTime`. The server widens `[from, to]` by a fixed latency margin (**PLACEHOLDER** 0.5 s) in ground time, reads those records, then filters on onboard time, so jitter between ground and onboard orderings cannot drop edge packets.

Decimation (when matched exceeds `points`): the same min/max bucket rule as the console `decimate.js`. The window is divided into `points / 2` buckets; in each, the dominant normalized `rank` series contributes its minimum and maximum packet. The last packet of the window is always kept. With no `rank`, a uniform stride is used. `X-Returned` never exceeds `points`.

A query scans at most 250000 records; beyond that the answer is 413.

```
GET /api/v1/history?run=4&apid=272&from=10&to=30&points=1500&rank=navigation.positionSigmaEast&rank=navigation.angularRate[0]
200 OK
X-Matched: 1000
X-Returned: 1000
X-Decimated: 0
```

### GET /api/v1/alarms

Alarm events as JSON, ascending `eventSeq`.

| Parameter | Type | Notes |
|---|---|---|
| run | u32 | default current run |
| since | u64 | return events with `eventSeq` greater than this; default 0 |
| limit | int | default 200, maximum **1000** |

```json
{
  "runId": 4, "events": [
    { "eventSeq": 12, "kind": "raised", "t": 40.11,
      "alarm": { "id": 7, "key": "navigation.gnssUpdateAge", "title": "GNSS update age",
                 "severity": "caution", "state": "active_unack", "value": 1.34, "unit": "s",
                 "limit": "> 1.0 s", "raisedAt": 40.11, "ackedAt": null, "rtnAt": null, "apid": 272 } }
  ],
  "next": 12
}
```

`next` is the highest `eventSeq` returned (or `since` when none), for paging. In memory the server keeps a bounded ring (2000 events); older events are read from the `.events.jsonl` file.

## Archive file format (`.tlmarc`)

One file per run, append only, **little-endian**. The default directory is `./archive/` (`--archive-dir DIR` to change, `--no-archive` to disable; decision D4). File name `run<runId>_<UTC yyyymmddThhmmssZ>.tlmarc`; the run id is a per-process counter, the timestamp makes names unique across launches. A sibling file with the same stem and extension `.events.jsonl` receives one line (`\n` terminated, no CR) per alarm event, each line the `alarm` message JSON without surrounding whitespace.

Header, 64 bytes:

| Offset | Type | Field | Notes |
|---:|---|---|---|
| 0 | u8[8] | magic | ASCII `STLMARC1` |
| 8 | u16 | formatVersion | 1 |
| 10 | u16 | headerSize | 64 |
| 12 | u32 | runId | |
| 16 | u64 | seed | master seed of the run |
| 24 | u32 | dictionaryVersion | |
| 28 | u32 | dictionaryHash | |
| 32 | f64 | timeScale | |
| 40 | i64 | startUnix | wall clock start, Unix seconds, informational only |
| 48 | u32 | flags | bit 0 ideal sensors, bit 1 landing mode = catch; other bits 0 |
| 52 | u8[12] | reserved | zero |

Record (14 bytes plus packet), repeated to end of file:

| Offset | Type | Field | Notes |
|---:|---|---|---|
| 0 | u16 | sync | 0xA55A |
| 2 | u16 | length | bytes of CCSDS packet |
| 4 | f64 | groundTime | sim time of ground reception [s] |
| 12 | u16 | crc16 | CRC-16/CCITT-FALSE (polynomial 0x1021, init 0xFFFF, no reflection, no final xor) over `length`, `groundTime` and the packet bytes, in file order |
| 14 | u8[length] | packet | CCSDS Space Packet, unchanged |

Recovery rules for readers:

- A short or bad-CRC record at the end of the file ends the stream and is reported as `truncatedTail`.
- Damage in the middle: scan forward for the next sync word that starts a record with a valid CRC, counting the bytes passed over as `skippedBytes`.
- Refuse `formatVersion` greater than 1 and `headerSize` below 64. A larger `headerSize` is accepted (skip the extra bytes).
- There is no footer or sidecar index. A reader builds a sparse index of (groundTime, offset) every 256 records with one sequential pass; the writer keeps the same index in memory. While a run is in progress the file is flushed every 100 ms and at run end; HTTP readers see only the committed byte count.
- The archive stores packets exactly as received, so a stored run replays through the same decoder as the live feed.

## Ordering guarantees

- Within one WebSocket, messages are in the order the server enqueued them, except that droppable messages may be missing.
- **There is no ordering guarantee between an `alarm` message and the telemetry frame that caused it.** The ground service evaluates on its own thread and the frame fan-out is separate. Clients key on the time `t` (and on `eventSeq`), never on arrival order.
- `eventSeq` is strictly increasing within a run with no gaps; a client that sees a gap (after a reconnect) fetches `/api/v1/alarms?since=`.
- `state` is a snapshot of the alarm table at the time it was built and carries `lastEventSeq`, so a client applies only `alarm` messages with a greater `eventSeq`. A gap after a reconnect is filled from `/api/v1/alarms?since=`.

## Join behaviour

1. `hello`.
2. The current value table: the latest ground frame of each APID for the current run (unchanged from `telemetry_stream.md`).
3. `state`. If the ground worker has not yet reached the run the hello announced (a few milliseconds around a run change), the state is empty for that run (no alarms, every APID `none`) and the real `state` follows as a normal run-change message.

Then live frames and ground messages follow. A console that wants history fetches `/api/v1/history` for each APID with `to` set just before the first live onboard time it saw and back-fills its store; back-filled frames are not part of live sequence accounting. On `run_started` or a changed `runId`, clients drop everything and wait for the new `state`.

## Decisions

| # | Outcome |
|---|---|
| D1 | Ground messages share `/ws/telemetry` as JSON text frames. |
| D2 | History is HTTP, not WebSocket, and returns ground frames, decimated and bounded. |
| D3 | Any client may acknowledge until sessions exist; actions carry an empty position tag. |
| D4 | Archive on by default in `./archive/`; `--archive-dir`, `--no-archive`. |
| D5 | The generated console tables move to `web/js/console/telemetry.generated.js` (no wire effect). |
| D6 | Wire severity names: dictionary `yellow` is `caution`, `red` is `warning`. |
| D7 | All numeric limits and thresholds are placeholders until confirmed by the owner. |

## Versioning and compatibility

- The `ground` field in `hello` is this document's version, 1. A change that removes or reinterprets a field, or changes the archive layout, increments it (and `formatVersion` for the archive). Adding fields or message types does not.
- The telemetry stream protocol stays at version 1: this document only adds JSON message types, which version 1 clients already ignore.
- Clients ignore unknown `type` values, unknown fields, unknown `kind` and `state` values (treat unknown states as `active_unack` for display), and unknown response headers.
- An older client talking to a newer server ignores everything it does not know; a newer client talking to a server without `ground` in `hello` shows no ground state (and falls back to local staleness).
- The archive reader accepts `formatVersion` 1 only, and history queries over an archive whose `dictionaryHash` differs are limited as described under 409.
- Limit values, thresholds and the dictionary hash are part of the dictionary or this document, not of the wire framing; changing them does not change the protocol version.
