# sim_server

Real-time sim process on the LAN. The only code in the repo that does networking (civetweb v1.16, HTTP + WebSocket).

- `SimRunner`: sim thread. Builds the scenario, runs it paced, holds on the pad until a client connects (`--autostart` skips), restarts.
- `SnapshotRing`: lock-free SPSC ring, sim thread to broadcaster.
- `TruthServer`: one civetweb context serving static files from `web/` and three `WsEndpoint`s, `/ws/truth`, `/ws/telemetry` and `/ws/camera`, each with its own broadcaster thread draining its own ring. The 48-WebSocket cap is shared (`num_threads` 64). Every binary message must fit `WsEndpoint::kMaxBinary` (static_asserts).
- `WsEndpoint`: per-client bounded queues (essential vs droppable items), one sender thread per client, close/join handling.
- `TelemetryRing`, `TelemetryFrame`: SPSC ring of downlinked CCSDS packets (`SimRunner` is also the `TelemetrySink`) and the ground frame encoding of `docs/protocol/telemetry_stream.md`. Telemetry clients get hello plus the current value table (latest frame per APID) and the ground `state` on join.
- `WireFormat`, `JsonMessages`: truth stream encoding. The contract is `docs/protocol/truth_stream.md`; change the doc (and bump its version) with the code.
- `SceneRing`, `SceneWireFormat`, `VideoOutageArg`: the camera stream (`docs/protocol/camera_stream.md`). Run markers travel in the same ring as frames. A replayed frame must come with its `lastFrameAge` in the hello. `--video-outage <vehicle|ground>:<start>:<duration>` schedules a link outage.
- `Epoch`: strict ISO 8601 UTC parser and Julian Date for `--epoch` (the UTC instant of sim time zero, sent in the truth hello as `epochUtc`/`epochJd`; metadata only until the Earth rotates in the sim).
- `GroundService` (+ `GroundJson`, `GroundTypes`, and the pure core in `ground/`): contract `docs/protocol/ground_service.md`. `SimRunner` calls `onRunStart` (`beginRun`, short mutex, no I/O) when the run id increments; the telemetry broadcaster calls `offer` after the live fan-out (SPSC ring, counts drops, never blocks); one ground worker thread owns the packet path (decode, sequence, link, limits with `fsw_status.mode` read before the packet, alarms, archive append of every packet) and publishes `state`, `alarm` (essential) and `link` (droppable, 2 Hz of sim time) through the telemetry endpoint. The run switches at the first packet of a new run id. civetweb threads call `handleClientMessage` (ack, ack_all; `ack_rejected` goes only to the sender via `WsEndpoint::sendTo`), `joinJson` (under the endpoint mutex, then the ground mutex) and `handleHttp` (`/api/v1/runs|history|alarms`, at most 4 concurrent, else 503). Lock order: endpoint mutex, then `GroundService::mutex_`; the worker never holds both and never does file I/O under `mutex_`. Wall clock: archive file names and the "everything silent" rule only (`link.all` after 1.5 s of wall silence, placeholder); alarms from packet values use packet times.
- Archive: on by default in `./archive/` (`--archive-dir DIR`, `--no-archive`), `run<id>_<UTC>.tlmarc` plus `.events.jsonl`, flushed every 100 ms and at run end.
- Test hook, off by default: `--ground-selftest` enables `GET /api/v1/selftest/alarm` (raises a synthetic caution alarm `selftest.synthetic`) and `/api/v1/selftest/clear`. Used by `tools/e2e/server_smoke.py`; never use it in a real deployment. The server prints a warning when it is on.
- Planned: sessions and roles, command gateway and command log (see `docs/architecture.md`).

Rules: the sim thread never blocks on networking. Truth snapshots go only to the outside view and HUD, never to consoles. Bind to the LAN only. Tests and agents use `--host 127.0.0.1`.

## Lessons learned

- One stalled client must never stall the others. The first server wrote to every client from one thread with blocking writes; one client that stopped reading froze everyone after about 9 s. Per-client queues and sender threads fixed it; `tools/e2e/server_smoke.py` keeps it fixed.
- A one-shot message (the final halted snapshot) needs a strictly increasing `step` and a guaranteed path through the ring, or clients that de-duplicate by step silently miss it.
- civetweb matches MIME types by path suffix (`.js=text/javascript`, with the dot), and browsers refuse ES modules served with the wrong type.
- civetweb's own `/dir` to `/dir/` redirect uses its default authentication domain (`mydomain.com`), which breaks on a LAN; `/gnc` and `/cameras` have an explicit handler that redirects relatively and keeps the query string.
- `kMaxBinary` was once smaller than a truth snapshot, so every send wrote past the item buffer without any visible failure.
