# Camera stream protocol, version 1

The camera stream carries the **degraded scene state** from which a browser draws simulated camera pictures. It is a stand-in for video: each frame holds what a camera would make visible at one instant, after a video link model has delayed or lost it. Plan and rules: `docs/camera_monitoring_plan.md`.

Status: version 1, implemented in `sim_server`. All link numbers and camera placements are **estimates**.

**Trust.** The values come from simulated truth and can be read with browser developer tools. This is an accepted limit of rendering in the browser. A client uses them only to draw pictures: it never shows them as numbers and never feeds them to console telemetry. The stream carries no velocity, rates, masses or flight software data.

## Transport

- WebSocket endpoint `/ws/camera` on the same port as the other streams. It shares the server's WebSocket client cap.
- Binary frames carry scene frames; text frames carry JSON. Clients ignore unknown JSON `type` values and unknown binary message types. Client to server messages are ignored.
- Per-client bounded queue (about 2 s of frames). A slow client loses its own oldest frames and never delays the sim or other clients. JSON messages are never dropped.

## Video links

| linkId | name | Carries | Latency mean | Jitter (uniform, +/-) | Loss per frame |
|---:|---|---|---:|---:|---:|
| 0 | `vehicle` | onboard cameras | 0.250 s | 0.020 s | 0.005 |
| 1 | `ground` | ground cameras | 0.080 s | 0.005 s | 0.0005 |

- Both links capture at `frameRateHz` = **25 Hz** of sim time (30 Hz does not divide the 1 kHz base rate), at the same instants. The model runs at 100 Hz, so delivery times have 10 ms resolution.
- Each link has its own random stream, delay and loss. A link never reorders frames.
- `frameSeq` counts captured frames per link from 0 in each run, including lost ones, so a gap means loss.
- An **outage** (scheduled window of sim time per link) loses every frame captured inside it. It is a test and demonstration hook: `sim_server --video-outage <vehicle|ground>:<startSeconds>:<durationSeconds>`, repeatable up to 4 times. Off by default.
- Capture and link behavior do not depend on whether any client is connected.
- Both links carry the same frame layout. A client draws a camera only from frames of that camera's link.

## Binary message: SceneFrame (type 1)

Little-endian, fixed size **160 bytes** (4.0 kB/s per link at 25 Hz). This is not a model of video bandwidth.

| Offset | Type | Field | Notes |
|---:|---|---|---|
| 0 | u8[4] | magic | ASCII `SCAM` |
| 4 | u16 | protocolVersion | 1 |
| 6 | u16 | messageType | 1 = SceneFrame |
| 8 | u32 | runId | same as the truth and telemetry streams |
| 12 | u8 | linkId | 0 vehicle, 1 ground |
| 13 | u8 | engineRunMask | bit `i` set: engine `i` is producing thrust |
| 14 | u8 | flags | bit 0 caught, bit 1 crashed, bit 2 touchdown; others 0 |
| 15 | u8 | reserved | 0 |
| 16 | u32 | frameSeq | per link, see above |
| 20 | u32 | cameraOkMask | bit `i` set: camera index `i` is working. All catalog cameras are set in version 1 (failures come later) |
| 24 | f64 | captureTime | [s] sim time |
| 32 | f64 | receiveTime | [s] sim time the ground received the frame |
| 40 | f64[3] | position | vehicle base, world ENU [m] |
| 64 | f32[4] | attitude | w, x, y, z, body to world |
| 80 | f32[6] | engineThrottle | **actual**, engines 0 to 5; draw a plume only if the run bit is set |
| 104 | f32[3] | gimbalPitch | **actual** [rad], engines 0 to 2 |
| 116 | f32[3] | gimbalYaw | **actual** [rad], engines 0 to 2 |
| 128 | f32[2] | armAngle | **actual** [rad], as in the truth stream |
| 136 | f32[4] | flapAngle | **actual** fold angle [rad]: 0 fwd L (body +y), 1 fwd R, 2 aft L, 3 aft R. 0 is fully extended, positive folds toward leeward (body -x) |
| 152 | u8[8] | reserved2 | 0 |

Frames, engine numbering, gimbal sign and tower geometry are as defined in `truth_stream.md`.

## JSON messages, server to client

`hello`, sent when the socket opens, followed by the latest delivered frame of each link of the current run, if any:

```json
{
  "type": "hello", "stream": "camera", "protocol": 1, "runId": 3, "timeScale": 1.0,
  "frameRateHz": 25,
  "links": [ { "id": 0, "name": "vehicle", "frozenAfter": 0.2, "noSignalAfter": 2.0 },
             { "id": 1, "name": "ground", "frozenAfter": 0.2, "noSignalAfter": 2.0 } ],
  "cameras": [ { "index": 0, "id": "engine_bay_a", "name": "Engine bay A", "link": 0, "mount": "body",
                 "position": [3.69, 0.65, 2.8], "target": [0, 0, 1.7], "up": [0, 0, 1],
                 "vfovDeg": 75, "near": 0.05, "far": 8000, "width": 960, "height": 540,
                 "track": false, "presets": ["prop"] } ],
  "vehicle": { "name": "Starship V3 Ship, hop configuration", "length": 52.0, "radius": 4.5 },
  "tower": { }
}
```

`vehicle` and `tower` are the same objects as in the truth stream `hello`.

Link object: `id`, `name`, `frozenAfter` and `noSignalAfter` (see Feed status) are always present. `lastFrameAge` is optional:

| Key | Meaning |
|---|---|
| `lastFrameAge` | [s, **wall** time] how long ago the server broadcast the frame it replays for this link right after this `hello`. Finite and not negative. Absent when no frame of the link is replayed |

A link can be down when a client joins or reconnects, so the replayed frame may be arbitrarily old. This field tells the client how old.

Camera object:

| Key | Meaning |
|---|---|
| `index` | 0 based, matches `cameraOkMask` |
| `id`, `name` | stable identifier and label |
| `link` | link id that carries this camera |
| `mount` | `body`: `position`, `target`, `up` are in the vehicle body frame relative to the base. `world`: they are in world ENU |
| `track` | `world` mounts only. When true the camera aims at the vehicle: `target` is a **body-frame** point on the vehicle, and `up` stays in world ENU |
| `position`, `target` | [m] |
| `up` | image up direction |
| `vfovDeg` | vertical field of view [deg] |
| `near`, `far` | clip distances [m] |
| `width`, `height` | camera resolution [px]; a client may render smaller |
| `presets` | any of `flight`, `prop`, `gnc`, `struct` |

Catalog (estimates, tuned against rendered screenshots; `sim_vehicle/include/sim/vehicle/CameraParams.hpp` is authoritative). `aft_down` assumes a hypothetical 2.3 m standoff from the skin and `tower_arm` a boom about 7 m off the mast side:

| # | id | link | mount | position | target | up | vfov | near | track | presets |
|---:|---|---:|---|---|---|---|---:|---:|---|---|
| 0 | engine_bay_a | 0 | body | 3.69, 0.65, 2.8 | 0, 0, 1.7 | 0, 0, 1 | 75 | 0.05 | no | prop |
| 1 | engine_bay_b | 0 | body | -3.69, 0.65, 2.8 | 0, 0, 1.7 | 0, 0, 1 | 75 | 0.05 | no | prop |
| 2 | aft_down | 0 | body | -6.8, 0, 3.2 | -1.5, 0, -9 | -1, 0, 0 | 75 | 0.1 | no | prop, gnc |
| 3 | pin_left | 0 | body | 0, 4.8, 36 | 0, 7, 31 | 0, 0, 1 | 70 | 0.1 | no | gnc, struct |
| 4 | pin_right | 0 | body | 0, -4.8, 36 | 0, -7, 31 | 0, 0, 1 | 70 | 0.1 | no | gnc, struct |
| 5 | pad_wide | 1 | world | -140, -170, 6 | 0, 0, 26 | 0, 0, 1 | 40 | 0.5 | yes | flight, gnc, prop, struct |
| 6 | tower_top | 1 | world | 53.5, 0, 148 | 42, 0, 75 | -1, 0, 0 | 30 | 0.5 | no | gnc, flight |
| 7 | tower_arm | 1 | world | 53.5, 13, 86 | 42, 7, 75.5 | 0, 0, 1 | 55 | 0.2 | no | struct, flight |
| 8 | tracker | 1 | world | -900, -1200, 15 | 0, 0, 26 | 0, 0, 1 | 5 | 2.0 | yes | flight |

For `pin_left` and `pin_right` the heights shown assume a 31 m catch pin: the server derives them from the vehicle catch pin height `h` (position z = `h` + 5, target z = `h`).

All entries use `far` 8000, `width` 960 and `height` 540.

`run_started`: `{ "type": "run_started", "runId": 4 }`. Clients drop all frames of older runs.

`run_ended`: `{ "type": "run_ended", "runId": 3 }`, sent once when the sim finishes a run. Frames still in the link at that moment are not delivered. A client that joins after the run ended gets `hello`, the latest frames, then `run_ended`.

## Feed status (client side)

For each link, from the wall time since the last accepted frame (the age), with both thresholds multiplied by `1 / timeScale`:

| Status | Condition |
|---|---|
| LIVE | age below `frozenAfter` |
| FROZEN | age at least `frozenAfter`: hold the last picture |
| NO SIGNAL | age at least `noSignalAfter`, or no frame yet in this run, or the camera's `cameraOkMask` bit is clear: show no picture |
| RUN ENDED | `run_ended` received: hold the last picture; takes priority over the age rules when a frame exists |

**Replayed frames.** If the `hello` gave a link a `lastFrameAge`, the client back-dates the accept time of the frame replayed for that link by it, so that frame's age starts at `lastFrameAge` instead of 0. `lastFrameAge` is already wall time: it is not scaled by `timeScale` (the thresholds still are). It applies only to the replayed frame, which is the first frame of that link after the `hello`; every later frame's age starts at 0. A `run_started` also discards it. Network transit time of the replay is not included.

A client that cannot draw pictures yet (assets still loading) must not show LIVE: the viewer shows LOADING in its place. This is a state of the viewer, not of the link, so FROZEN, NO SIGNAL and RUN ENDED are still shown while loading.

Thresholds are placeholders. A client draws exactly the newest frame of the link: no interpolation or extrapolation. It accepts a frame only if its `runId` is current and its `frameSeq` is greater than the last accepted one on that link. A paused or stalled server looks like a lost link, which is intended.

## Versioning

Any change to the binary layout or to required JSON fields increments `protocolVersion`. A client that sees another version shows an error instead of guessing.
