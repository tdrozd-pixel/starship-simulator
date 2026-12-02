# Simulated camera monitoring plan

Build order items 37 (cameras) and part of 48 (per-position camera views). The wire contract is `docs/protocol/camera_stream.md`. This plan replaces section 5 ("console camera feeds", work package 10) of `launch_rendering_plan.md` where they differ.

## Decisions (owner, 2026-11-29)

1. **The browser renders each camera from a degraded scene state.** The server sends only what is needed to draw the picture, through a video link model. Sending pixels would need a server-side renderer.
2. **Propulsion views start as a PROP preset in the master viewer.** A PROP console is not a prerequisite.
3. **Visuals should be as realistic as possible.** Visual work therefore starts in parallel with the link model instead of coming last.

## Rules

- **Known limit of the trust model.** A person with browser developer tools can read the camera pose data. Camera code must therefore never show those values as numbers, never pass them into console telemetry, and never import into a console's modules. The only text taken from a frame is its time, age and feed status. Consoles still never open `/ws/truth`.
- **Show only what is simulated.** No frost, venting, dust, deluge, heating glow or tank interiors until the sim produces them. Flaps are drawn only at their actual simulated angles. Geometry that exists only to make a view look right is labeled a visual estimate. No Booster, tank, heat shield or entry cameras yet.
- **One accepted exception (owner, 2026-12-01):** plumes spread along the ground where they hit it. The sim does not model this interaction, so it is a visual estimate. It is exhaust only: no dust, smoke or deluge.
- **Actual actuator positions only**, as everywhere else.
- **A lost link looks lost.** The picture freezes, then shows NO SIGNAL. Camera views never interpolate across a gap or extrapolate.
- **Determinism.** The video link has its own random stream (`deriveSeed(seed, "video_link_<name>")`), captures whether or not anyone watches, does not allocate in the step loop, and does not change the flight.
- **Effects are repeatable.** Anything animated or noisy in a camera picture is a function of the frame (capture time, frame sequence, camera index), never the browser clock, so a frozen feed is completely still.
- All camera positions, fields of view and link numbers are estimates. SpaceX camera placement and video link data are not public.

## Camera set

| # | Id | Presets | Link | Shows |
|---:|---|---|---|---|
| 0 | `engine_bay_a` | PROP | vehicle | Sea-level engine gimbal motion, ignition |
| 1 | `engine_bay_b` | PROP | vehicle | Same, from the opposite side |
| 2 | `aft_down` | PROP, GNC | vehicle | Plumes, pad approach |
| 3 | `pin_left` | GNC, STRUCT | vehicle | Pin to arm alignment, body +y |
| 4 | `pin_right` | GNC, STRUCT | vehicle | Pin to arm alignment, body -y |
| 5 | `pad_wide` | FLIGHT, GNC, PROP, STRUCT | ground | Whole flight |
| 6 | `tower_top` | GNC, FLIGHT | ground | Lateral error at the catch |
| 7 | `tower_arm` | STRUCT, FLIGHT | ground | Arm closing and contact |
| 8 | `tracker` | FLIGHT | ground | Long lens on the vehicle |

POWER, THERMAL and COMMS have no preset yet. COMMS could later show feed health. Crew configuration will own the assignment per position; until it exists the presets come from the catalog.

## User interface

- **Master viewer** (`/cameras/`): grid and single-camera views, presets by position (`?preset=prop`). Each tile shows name, mission time from the frame, LIVE, FROZEN, NO SIGNAL or RUN ENDED (LOADING replaces LIVE until pictures can be drawn), and frame age. All tiles draw on one canvas (one WebGL context).
- **Console panels:** a console embeds `/cameras/?preset=<position>&embed=1` in a collapsible iframe outside its screen area, so a screen change does not reload it and the console's own page never loads three.js. An iframe can share the main thread, so console performance checks must run with video open.
- **Pop-out:** the same URL on a second monitor.

## Work

Estimates are rough agent-days. Streams in the same wave own separate paths and run in parallel.

| Wave | Stream | Content | Owns | Status |
|---|---|---|---|---|
| 1 | A Link | Camera catalog parameters, video link model, `/ws/camera`, tests | `sim_vehicle/`, `sim_server/`, `tests/`, `tools/e2e/` | Done, reviewed |
| 1 | B Renderer | Catalog-driven camera rendering, lighting and shadows, ground and tower detail, mount study with screenshots on a truth-fed lab page | `web/camera-lab/`, `web/js/camera/` except `effects/`, existing 3D modules in `web/js/` | Done, reviewed, findings fixed |
| 1 | C Effects | Plume rendering, camera sensor look (exposure, bloom, noise, compression, lens) | `web/js/camera/effects/` | Done, reviewed, findings fixed |
| 1 | D Model | Inspect the aft skirt, add engine bay detail in the Blender export | `tools/models/`, `web/assets/models/` | Done, reviewed, findings fixed |
| 2 | E Viewer | Master viewer fed only by `/ws/camera`, integrating B, C and D | `web/cameras/`, `web/js/camera/` | Done, reviewed, findings fixed |
| 3 | F GNC panel | Embedded panel and performance checks | `web/gnc/`, `web/js/gnc/` | To do |

Each wave ends with the full test suite and an independent review.

**Done when:**
- A: the same seed gives the same flight and the same lost frames, with or without viewers; a stalled viewer affects nobody.
- B: every kept camera frames its subject through a whole hop and catch, shown by screenshots. Cameras that cannot work are reported, not faked.
- C: plumes read as Raptor methalox plumes at close and long range; sensor effects follow link quality and repeat exactly for the same frame.
- D: both engine bay views show the three sea-level engines gimbaling without hull geometry blocking them.
- E: freeze and blackout work; six tiles hold the feed rate on the owner's laptop (measured, not assumed).
- F: GNC performance checks pass with video open and the GNC document still loads no three.js.

## Results of waves 1 and 2 (2026-12-01)

The independent review of B to E failed on two defects: `tower_top` was inside the flight path, and a viewer joining during an outage showed an old picture as LIVE. Both were fixed, with the LOADING state and the embed mode label. The full test suite passed afterwards except the recorder check below. The fixes were not given a second independent review.

- **Feed rate** (M1, headless Chrome on Metal, 1512x860 at pixel ratio 2, real server): with 9 tiles, ground cameras drew 25.0 and vehicle cameras 24.4 frames per second. Not measured in a visible window, on another laptop, or beside a console.
- **Outside view cost:** the shared scene costs about 1.7 to 2.2 times more per frame. No visible loss on the M1 GPU, recording included; not measured on a Windows laptop. Under software GL it is about 1.7 times slower. The browser test `recorder: N renders/s while recording` fails under software GL on this Mac, before and after this work.
- **Clearance:** `tower_top` has little slack (0.12 m over the margin in `camera_world_mounts_stay_clear_of_the_ship_and_the_mast`). A trajectory change can trip that test, which then means the camera is too close. The test does not cover flaps, pins, nozzles, arms or plumes.

**Known limits of the pictures:**
- Pad landing: `tower_top` does not frame the touchdown, and `aft_down` shows only concrete and a fading glow near the end.
- Ground at a grazing angle (`pad_wide`, `tracker`) looks flat and blurry. This is the weakest part.
- Shock diamonds still read as soft bright spots when viewed near the plume axis.
- The plume light casts no shadows. The sun is a fixed daytime choice, not taken from the epoch.
- `aft_down` assumes a 2.3 m standoff and `tower_arm` a boom of about 7 m. Both are hypothetical.
- `/camera-lab/` and the effects demo page are development tools served from `web/`. The lab shows truth and can restart a run.

## Later

Camera health in the telemetry dictionary with alarms (until then feed status appears only in the viewer and raises no alarms), supervisor-injected camera failures, recording synced with telemetry replay, camera commands and downlink selection, a shared vehicle and ground video bandwidth budget with the comms model (item 29), Booster and entry cameras once those are simulated.
