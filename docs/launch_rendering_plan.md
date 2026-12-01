# Launch rendering plan: Earth, atmosphere, Booster and Ship

Status: plan only, nothing built. Produced by a read-only planning agent. Tags: [S] the page was fetched, [R] recalled from memory and not verified, [J] judgement. Verify [R] items before relying on them.

## 0. Findings and decisions that block the plan

**Decision (accepted by the owner): truth stream v4 is a small append to v3**, four `f64` actual flap angles (frame 296 to 328 bytes, see [aero_component_model_plan.md](aero_component_model_plan.md), slice D). The record-based redesign this plan describes is **v5**.

1. **CesiumJS versus three.js (decision updated: external network services are allowed).** The planner first recommended dropping CesiumJS because its globe and terrain come from Cesium ion, a network service, and the repo assumed no external network at runtime. The user has since said external services are fine, so that reason no longer holds. The other reasons still do: the repo vendors three.js with no build step; Cesium's atmosphere, depth handling and camera would fight the custom atmosphere, plumes, two-layer depth and console camera panels this plan needs; and its tiles need a Cesium ion account and token. Recommendation [J]: stay on vendored three.js 0.180.0 (WebGL2) with a thin custom globe, and use the network only as an optional online imagery/terrain source for the tile tier (section 2), with the baked offline tiles as the fallback so a LAN session without internet still works. Revisit Cesium only if the custom tile tier proves too costly. The "Rendering plan" in `docs/architecture.md` still names Cesium as a candidate and should be updated when this is confirmed.
2. **The stream is a flat ENU frame about the pad** (`docs/protocol/truth_stream.md`, "Frames and units"; `LaunchSite` in `HopperParams.hpp:130`). Ascent and orbit need ECEF dynamics (build item 2), but rendering does not have to wait: the ENU frame is the exact tangent plane at the pad (`Geodesy.hpp`, `LocalTangentFrame`), so with the site geodetic coordinates in `hello` the client can place today's hop on a real Earth.
3. **The wire format is hard-wired to one Ship with six engines.** `protocol.js` has a fixed `SNAPSHOT_SIZE` (328 since v4) and six-element engine arrays, `engineLayout.js` has `ENGINE_COUNT = 6`, `vehicleView.js` builds one vehicle. Booster, stack and tower need per-vehicle records (section 6).
4. **three.js 180 facts, checked in the vendored source:**
   - `logarithmicDepthBuffer` exists. `reversedDepthBuffer` exists but needs `EXT_clip_control`, which is not universal, so do not rely on it.
   - `modelViewMatrix` is computed on the CPU in doubles (`three.module.js:16847`). `InstancedMesh.instanceMatrix` is a `Float32Array` (`three.core.js:25644`).
   - `WebGL3DRenderTarget` and `Data3DTexture` exist, so froxel LUTs work.
   - `web/vendor/three/addons/` holds only `OrbitControls`. GLTFLoader, meshopt, KTX2, Draco, EffectComposer and bloom are absent and must be vendored unmodified.
5. **`web/CLAUDE.md` says only `sceneBuilder`, `vehicleView`, `cameraRig` and `main` import three.** A `render/` directory needs a CLAUDE.md edit and a test that enforces the new list.
6. **Console camera feeds must not see truth.** A console panel rendering a 3D view needs a degraded view spec (section 5).
7. **The `/gnc/` test that fails when three.js loads** (`web/tests/gnc_checks.py:369`) must be scoped to GNC screens only.
8. **Public vehicle figures:**
   - Super Heavy Block 3: 72.3 m tall (71 m on earlier blocks), 9 m diameter, 33 Raptors [S, Wikipedia].
   - Three grid fins in a 90/90/180 degree arrangement, embedded in the methane tank, two carrying catch hardpoints [S].
   - The 13 central and middle-ring engines have electric gimbal actuators; the outer 20 are fixed [S].
   - The repo has the Ship at about 52 m. The 124 m stack height is approximate [S, Space.com].
   - Individual engine positions, ring azimuths, fin sizes and flap geometry are not public in detail. They come from the user's CAD and are estimates.

### Decisions for the user

| # | Decision | Recommendation |
|---|---|---|
| D1 | Stay on three 180 and WebGL2? | Yes. The takram `three-atmosphere` 0.19.1 changelog mentions three >= 0.182 for its WebGPU entry [S], and it is npm/TypeScript, unusable without a build step. |
| D2 | Launch epoch (UTC date and time) | **DECIDED:** a scenario parameter (`sim_server --epoch <ISO 8601 UTC>`), default `2026-11-26T12:30:00Z`, about the start of civil twilight at Starbase Pad 2 (dawn). Sun and Earth rotation derive from it. A twilight launch gives the best demo (twilight plume). Placeholder to be re-derived with the ephemeris module. |
| D3 | Body roll reference (which side the flaps and belly face) | **DECIDED:** body +x = windward/belly side. Pins stay on body +-y (`truth_stream.md`, "Catch tower"). Recorded in `docs/vehicle_reference.md`. |
| D4 | Where large data lives | Not in git. `tools/earth/fetch_earth.py` into a gitignored `web/data/earth/`. |
| D7 | External network services | **DECIDED:** allowed. Use them for fetching source data at build time, and optionally for online imagery at runtime with an offline baked fallback (section 2). Check each service's terms of use before shipping; the licences in section 2 still apply. |
| D5 | Plume realism vs cost | Stylised, physically shaped plumes (section 4). |
| D6 | Starbase ground look | Stylised ground with a NAIP-derived base. The site changes monthly, so do not chase accuracy. |

## 1. Scale and precision

Use ECEF doubles on the wire and an Earth-fixed render world with an explicit floating origin.

- JS numbers are doubles and the interpolator already lerps doubles. Keep f64 ECEF position and velocity in the stream (f64 resolves about 1e-9 m at 6.4e6 m).
- **Render world = ECEF mapped to three with the existing M** `(x,y,z) -> (x,z,-y)`. Add `ecefToThree`, `ecefQuatToThree` and similar to `frames.js`, which stays the only conversion point. The Earth mesh, pad, tower and terrain tiles are static in this world. Sun, moon and stars rotate with Earth Rotation Angle (ERA).
- **Floating origin.** Each frame the camera sits at (0,0,0) with rotation only. One `world` group holds every object, each at `p_ecef - p_cam_ecef` computed in double. Do this explicitly even though three computes `modelViewMatrix` in doubles, because `modelMatrix`, `cameraPosition`, fog and atmosphere uniforms reach shaders as float32, `InstancedMesh` matrices are float32, and a vertex 6.4e6 m from the origin has only about 0.4 m of float32 resolution.
- **Meshes use local-origin vertices.** Each Earth tile mesh is built relative to its own double-precision centre, and each vehicle is metres around its base.
- **Depth range.** Near 0.1 m and far 1e8 m cannot share one buffer. Use two-layer rendering: a far pass (sky, globe, stars, far tiles) with near 1e3 and far 3e7, then clear depth and a near pass (vehicles, pad, plumes, close tiles) with near 0.2 and far 2e4. Both passes write one HDR target with autoclear off. Layer assignment is by distance, in a pure module.
- **Earth shape.** Use the WGS-84 ellipsoid (a = 6378137 m, f = 1/298.257223563, from `Geodesy.hpp`) as an anisotropically scaled sphere, so heights match GNSS and the stream. Pad ellipsoidal height is -22 m.
- **Atmosphere sphere.** Hillaire's model assumes a sphere. Use the osculating sphere at the vehicle's sub-point (radius equal to the local radius of curvature, centre on the local up axis, refitted every few seconds). At 26 N the mean radius differs from the local radius by several km. [J, known risk]
- **Interpolator.** `interpolator.js` already lerps position and slerps the quaternion. It needs a per-vehicle map and an ECEF-aware dead-reckoning check. Do not interpolate attitude after rebasing to a local frame.
- **Stream v5 carries:**
  - `hello`: site geodetic, `epochUtcJd`, `ut1MinusUtc` (0 by default), per-vehicle model ids and engine tables, planet constants.
  - Snapshot: per-vehicle ECEF pose, an environment block, actuator blocks.
  - ERA, sun and moon are not in the snapshot. The client derives them from `epochUtcJd + simTime`: deterministic and free.
- **Ephemeris** (pure modules, checked against known equinox, solstice and sidereal-time values): Sun by Meeus low-precision series (about 0.01 degrees) [R]; Moon by truncated Meeus; ERA = 2 pi (0.7790572732640 + 1.00273781191135448 (JD_UT1 - 2451545.0)) [R].
- **Hop compatibility.** Until item 2 lands, the sim does not rotate the Earth and its ENU frame is fixed, so ECEF derived from ENU is exact. Sim results are untouched; only the wire encoding changes.

## 2. Earth

Strategy: a baked global texture first, then a pre-baked static tile pyramid for the region the trajectories cover, then a small hand-authored pad area. External services are allowed (decision D7), so the tile tier can optionally stream online imagery or terrain from a provider whose terms permit it, falling back to the baked tiles when offline. Keep that optional so a LAN session without internet still works. No Cesium by default (section 0, item 1).

| Tier | What | Data | Budget |
|---|---|---|---|
| T0 orbit | Ellipsoid, 8192x4096 equirectangular colour, night lights, water mask, optional cloud shell | See licences | about 15 to 30 MB, one draw call |
| T1 regional | Quadtree of 256 px WebP tiles with screen-space-error selection, 33x33 tile meshes with skirts relative to each tile centre | Sentinel-2 or NASA imagery at 250 m down to about 30 m over the Gulf/Texas/Caribbean corridor | about 100 MB |
| T2 pad | About 5x5 km at 0.6 to 1 m, hand-built pad, tower and ground, ocean shader | NAIP, existing `towerView.js` | about 30 MB |

Terrain can be skipped locally: South Texas coastal terrain is within a few metres of sea level, so T1 can be an ellipsoid draped with imagery. A DEM only helps T0 relief shading and far coasts. [J]

**Licences (check each before shipping):**
- **NASA Blue Marble Next Generation with topography and bathymetry:** monthly 21600x10800 JPEG (about 25 MB each), 500 m source [S]. NASA says its insignia and imagery are not automatically public domain, but the Earth Observatory image-use policy allows re-use including commercial, except where a copyright is indicated [S]. Credit "NASA Earth Observatory" and record the source page of each file.
- **Black Marble night lights:** no explicit policy found and sizes not verified. Confirm terms on the NASA page. Fallback: Natural Earth rasters (public domain [R], not fetched).
- **USGS NAIP:** public domain, mostly 0.6 m, 4-band [S]. The pages found showed no 2024 Texas release, so confirm the year in EarthExplorer. Do not use the Texas Imagery Service, a licensed subscription product [S].
- **Copernicus DEM GLO-30:** free worldwide licence with a required attribution notice [S]. The full licence PDF was not read.
- **Sentinel-2:** free and open with attribution [R]. Avoid third-party "cloudless" mosaics, which often carry non-commercial terms [R].
- **Avoid** Google, Bing and Mapbox imagery.

**Serving.** `sim_server` already serves static files from `web/` with `.glb`, `.json` and `.wasm` types (`TruthServer.cpp:90`). Tiles are plain files at `web/data/earth/{level}/{x}/{y}.webp`. The client fetches lazily over the LAN with a concurrency cap and an LRU of about 300 textures. Tile selection is a pure, unit-tested module.

**Minimum viable slice:**
1. Site and epoch in `hello`.
2. A flat-shaded WGS-84 ellipsoid with the 8k Blue Marble.
3. Two-layer depth.
4. Sky and ground cameras (section 5).
5. A `?demo=ascent` mode with a scripted fake ECEF track, so the whole altitude range can be viewed without sim ECEF.

This gives a pad-to-orbit fly-up quickly.

## 3. Atmosphere

Recommendation: port Hillaire 2020 (LUT-based multiple scattering) to GLSL in-repo, using the sebh MIT reference code.

- Paper: Hillaire, "A Scalable and Production Ready Sky and Atmosphere Rendering Technique", EGSR 2020. Reference `sebh/UnrealEngineSkyAtmosphere` is MIT, Copyright (c) 2020 Epic Games [S]. Its README says the code is as is without support and that Eric Bruneton's parts were copied with his authorisation, so keep that notice in the source.
- Alternative: Bruneton's precomputed scattering, BSD 3-clause, Copyright (c) 2017 Eric Bruneton [S]. Heavier to precompute (4D tables), designed for ground to space. Hillaire's per-frame LUTs trade a little accuracy for dynamic parameters.
- takram/three-geospatial (`@takram/three-atmosphere`) is MIT, Copyright (c) 2024 Shota Matsuda [S]. A Bruneton implementation for three.js: good to read, but npm/TypeScript.
- **LUTs** (sizes recalled from the paper [R], verify): transmittance 256x64, multi-scatter 32x32, sky-view 192x108, aerial-perspective froxels 32x32x32 (`WebGL3DRenderTarget`). Only sky-view and aerial perspective change per frame.
- **Cost:** about 1 ms on an integrated GPU [J, unmeasured].
- **Matching the simulator:**
  - Rayleigh density comes from a 1D table baked from the same US76 profile as `StandardAtmosphere1976` (`sim_core/include/sim/env/Atmosphere.hpp`). Write a pure `us76.js` and test it against a golden table of C++ values at about 20 altitudes. No exponential approximation above 30 km.
  - Mie (aerosol) stays exponential with a 1.2 km scale height; ozone is a tent layer around 25 km [R, Hillaire defaults]. US76 contains neither.
  - The sim's atmosphere stops at 86 km (an exponential placeholder above). The renderer's shell is 100 km with a negligible tail.
- **Compositing:** a post pass after the two scene layers. Render to a half-float HDR target (`EXT_color_buffer_float`); add sky, aerial perspective on scene depth and limb glow; then bloom (dual-filter written in-repo, or a vendored `UnrealBloomPass`); then tone mapping; then the existing HUD canvas. The recorder canvas uses the same pass, and the fixed-size path in `cameraRig.js` must resize the render targets.
- **Sun, moon, stars:** sun disc analytic; moon from ephemeris plus a small optional texture; stars from a bright-star catalogue (Yale BSC style, about 9,000 stars) as point sprites. HYG is CC BY-SA, so avoid it [R]. A Milky Way map from NASA SVS is optional and unverified.
- **Day/night:** city lights are the night map times `(1 - dayFactor)`. The terminator and twilight come from the atmosphere LUT and the Earth shadow.
- **Clouds:** a static global cloud shell plus a procedural near-field layer. The weather model (`Weather.hpp`) has wind profile, gusts and turbulence but no humidity or cloud cover. Cloud cover would be a new visual-only scenario value in `hello`; do not claim it comes from the physics. Volumetric clouds are not worth the laptop cost; defer.
- **Ocean:** a shader with a normal map, Fresnel and sun glint, wave amplitude from the surface wind in `hello`.

## 4. Vehicle rendering and effects

Vehicles load from GLB, and part nodes are driven by node name (appendix A).

- A pure `rigSpec.js` maps each stream field to a node name and defines the rest pose of each articulated node.
- Gimbals keep the current approach (`vehicleView.js`): nozzle quaternion from the exhaust direction vector (`exhaustDirBody`), with the zero-gimbal axis at node-local -Y.
- Fins and flaps in new assets rotate about node-local +X from their rest quaternion: `q = rest * Rx(angle)`.
- The four flap nodes of the current `ship.glb` do not follow that convention: they have a pivot translation, no rotation and a posed mesh. `SHIP_FLAPS` in `web/js/modelRig.js` therefore names each hinge axis in the model frame (+Y, which is body +z, for L; -Y for R) and each rest angle measured from the mesh (forward 34.6 deg, aft 4.7 deg), and the node turns by `angle - restAngle` about that axis. A re-export to the +X convention with a zero-deflection rest pose can replace those entries.
- The current mesh's forward flap root edges slant about 15 deg to the body axis (they follow the nose taper), but the sim and the rig hinge them parallel to body z, so the drawn forward flap root cuts up to about 0.5 m into the hull near fold angle 0 (about 0.2 m at the mesh pose), with no new gap over about 0.15 m. A hinge slanted along the root edge reduces this only a little (about 0.4 m at 0). A new asset should settle the real hinge direction.
- Never use commanded values; actual angles come from the stream (`web/CLAUDE.md` rule).

**Configurations.** Ship and Booster are separate roots. The Booster has an `attach_ship_base` anchor, so the stacked pose is two poses from the sim (no baked assembly). Hot staging: the Ship's plume enters the open interstage region and depth testing clips it against the Booster dome. A deflection glow emitter sits at `fx_hotstage_deflect`. The Booster's `interstage_actuator_*` (retracting after separation per `vehicle_reference.md`) are a node group driven by a stream value.

**Plume and effect techniques:**

| Effect | Technique | Budget |
|---|---|---|
| Booster 33 plumes | One `InstancedMesh` of a plume shell (about 2k vertices each) with a custom ShaderMaterial. Per-instance attributes: throttle, running, length, radius. Instance matrices are float32, so use vehicle-local space parented to the vehicle group. | 1 draw call, under 3 ms |
| Ship 6 plumes | Same shader, six instances | 1 call |
| Sea-level vs vacuum shape | Width and length from `p_e / p_ambient`: under-expanded (high altitude) widens strongly, over-expanded narrows. A faint wide halo as pressure falls. | shader only |
| Mach diamonds | Axial intensity modulation, cell length about `1.3 D sqrt(M_e^2 - 1)` [R, rule of thumb, check], strength proportional to abs(ln(p_e/p_a)) | shader only |
| Condensation / vapor cone | Transonic only: 30 to 60 camera-facing sprites near the aft end, driven by Mach and humidity | under 1 ms |
| Contrails and smoke trail | Ground-fixed ECEF double ring buffer (2,000 particles) as camera-relative billboards. Time from interpolated sim time, never wall clock. | under 1 ms |
| Entry plasma and tile glow | Thin additive shell plus an emissive blackbody ramp indexed by a coarse temperature texture on UV1 | under 1 ms |
| Pad dust and steam | Ground-hugging billboard ring at the plume-ground impingement point (ray along the exhaust). Deluge and fire need pad state. | about 1 ms |
| Sunlit plume (twilight "jellyfish") | Ray-sphere test of plume points against the Earth shadow cone in the plume shader | free |

Half resolution for far-field plume overdraw. Total effects budget about 5 ms on integrated graphics [J, unmeasured].

**Stream fields each effect needs:**

| Effect | Fields | In stream today? |
|---|---|---|
| Plume intensity and gimbal | per-engine throttle, running, gimbal (6 engines) | Yes (v2/v3), Ship only |
| Booster plumes | 33 throttles, running mask, 13 gimbal pairs | No (items 9, 7) |
| Plume shape | ambient pressure | No; add `ambientPressure` (the sim has `AtmosphereSample`) |
| Condensation | Mach, humidity, dynamic pressure | No (Mach and dynamic pressure derivable by the client; humidity not modelled) |
| Entry glow | heat flux, per-tile temperature | No (items 22, 23); interim client-side from rho v^3, labelled placeholder |
| Flaps | 4 flap angles (actual) | Yes (v4), Ship only, drawn in the outside view |
| Fins | 3 fin angles (actual) | No (items 18, 19) |
| Staging | stack state, ring and actuator state, two poses | No (item 41) |
| Pad effects | deluge flow, fire state, clamp state | No (item 39) |
| Tower | arm angles, tower state | Yes (v3) |

## 5. Cameras and console feeds

- **Modes:** chase, tower, onboard, ground tracking, orbital. Each is a pure function producing a camera pose in ECEF doubles plus a field of view. The renderer rebases (section 1).
- **Chase:** keep `OrbitControls` for close orbiting. It cannot cover 5 m to 3e7 m, so an orbital mode needs a small log-distance controller. Today `cameraRig.js` caps `maxDistance` at 1500 and `far` at 5000 (`visualParams.js`).
- **Tower and ground tracking:** fixed sites with a long lens and smoothed slew toward the interpolated vehicle. Onboard mounts are `cam_*` empties defined in the GLB (`cam_ship_nose`, `cam_booster_engines`, `cam_flap_L` and so on).
- **Console camera panels (item 37).** Architecture says they render from a degraded feed, never truth.
  - Define a `SceneState` struct: camera pose in the vehicle frame, vehicle poses relative to the camera, effect states, ambient values, time. Both the truth view and a future `/ws/camfeed` fill it, so the renderer is stream-agnostic.
  - The feed is produced server-side through the video-downlink model (frame rate, latency, dropout, blackout) and carries view-spec data, not the full snapshot.
  - Panels share one `WebGLRenderer` with scissored viewports and copy to panel canvases, limiting GL contexts. Cap resolution and render at the feed rate.
  - Needs its own protocol doc and an architecture update. Not in scope for the first slices.

## 6. Truth stream v5 and sim prerequisites

**Layout [J]:**
- A 32-byte header (as v4, plus `recordCount`), then self-describing records `{type u16, length u16, body}`. Clients ignore unknown record types, as the protocol requires today.
- Record types: Ship, Booster, Tower, Pad, later others.
- Common vehicle part, about 108 bytes: id, kind, flags, stage state, ECEF position f64x3, velocity f64x3, quaternion f64x4, body rate f32x3, mass and propellant f32x2.
- Environment, about 24 bytes: ambient pressure, density, Mach, dynamic pressure, heat flux, angle of attack.
- Booster extras, about 260 bytes: 33 throttles (f32), running mask u64, 13 gimbal pairs, 3 fin angles.
- Ship extras, about 70 bytes: 6 throttles, 3 gimbal pairs, 4 flaps.

Total about 680 bytes at 100 Hz, so about 68 kB/s (0.54 Mbit/s) per client, against 32.8 kB/s today (v4). Fine on a LAN; quantise throttles to u8 if needed.

**Can start now:**
- `site`, `epochUtcJd` and `planet` in `hello`, with ECEF derived from ENU in `sim_server/src/WireFormat.cpp`. No dynamics change.
- Earth, atmosphere, sun, stars, depth layers, post processing, the GLB loader, rig mapping, plume shader and camera modes all work on Ship-only data.

**Blocked on sim work:**
- ECEF dynamics and gravity (items 2, 3).
- 33-engine Booster, Booster dynamics, stacked configuration and mass properties (items 7, 8, 9).
- Staging events (item 41), flaps and fins (items 18, 19), heating (item 22), pad state (item 39).

Until those exist, Booster and orbital views run from the JS demo generator, clearly labelled as scripted.

## 7. Testing

- **Pure-math harness (no GPU), as `towerGeometry.js`:** ECEF rebasing, ERA, sun position, US76 table versus C++ golden values, tile selection, layer assignment, rig mapping, plume shape functions, camera modes. Each work package adds its own `web/tests/unit_<area>.js` and a one-line import in `unit.js`, to avoid merge collisions.
- **No-change proof for flight results:** a C++ determinism test that runs the hop with a fixed seed and checks that the final state hash and a CSV excerpt are identical before and after the snapshot encoder and `hello` changes. Plus `decodeSnapshot` golden-bytes tests for v5 and a JS cross-check against Python-packed bytes (as `run_web_tests.py` does for v4).
- **Draw-call and triangle budgets:** assert `renderer.info` (calls, triangles, textures) in Playwright. GPU-independent and deterministic.
- **Visual regression:** a test hook (`?testScene=<name>&t=<s>`) fixes camera, epoch and injected snapshot. Playwright takes 640x360 screenshots with software GL and compares with a per-pixel and area tolerance. Goldens regenerate only deliberately. Small set: pad day, pad twilight, 100 km, orbit, plume.
- **Performance monitor:** reuse the `gnc/perfMonitor.js` idea (frame times, long tasks) on the 3D view behind `?debug=1`.
- **Docs:** `docs/protocol/truth_stream.md` v5, `docs/architecture.md` rendering plan, `web/README.md`, `web/CLAUDE.md` (module list and the GNC no-three test scope).

## 8. Work packages (ordered; effort in rough solo-agent days; owned files do not overlap)

| WP | Content | Owns | Effort / risk |
|---|---|---|---|
| 1 | Frames and precision: `ecefToThree`, floating origin, two-layer depth, geodesy and ephemeris pure modules | `web/js/frames.js`, new `web/js/render/{floatingOrigin,layers,geo,ephemeris}.js`, `web/tests/unit_frames.js` | 3 d, low |
| 2 | Protocol v5 and the sim encoder | `docs/protocol/truth_stream.md`, `sim_server/src/{WireFormat,JsonMessages}.cpp`, `TruthSnapshot.hpp`, `web/js/protocol.js`, `web/js/interpolator.js` | 4 d, medium (multi-vehicle) |
| 3 | Globe T0 and demo track | `web/js/render/earthView.js`, `tools/earth/fetch_earth.py`, `web/js/render/demoTrack.js` | 4 d, medium (data licences) |
| 4 | Atmosphere port, sun, stars, post | `web/js/render/atmosphere*.js`, `post.js`, `us76.js` | 8 d, high (shader debugging) |
| 5 | Model loader, rig binding, vendor loaders | `web/js/render/{modelLoader,rigSpec,vehicleRig}.js`, `web/vendor/three/addons/*` | 4 d, low |
| 6 | Plumes and effects | `web/js/render/{plumes,particles}.js` | 6 d, medium |
| 7 | Cameras | `web/js/cameraRig.js`, `web/js/render/cameraModes.js` | 3 d, low |
| 8 | Regional tiles and pad ground | `web/js/render/tiles.js`, `tools/earth/bake_tiles.py`, `web/js/towerView.js` | 8 d, high (data size) |
| 9 | Sim: Booster, stacking, staging, ECEF | out of scope here | large, blocks the real launch |
| 10 | Console camera feeds | later, own protocol | large |

**Recommended first slice (WP1, WP3 and a small part of WP4):** a day-lit globe with a simple analytic atmosphere shell and the scripted fly-up, rendered from the existing hop data. Visibly better in about a week.

## Appendix A: CAD asset checklist (act on this now)

1. **Format.** One GLB per vehicle per LOD (`ship_lod0.glb`, `ship_lod1.glb`, `ship_lod2.glb`, same for `booster_`). All LODs keep the same node names and pivots.
2. **Units and axes.**
   - 1 unit = 1 metre.
   - Vehicle standing upright, glTF +Y up = nose direction.
   - Origin on the centreline at the base plane (the sim's "base", `z = 0`).
   - Body +x maps to GLB +X and body +y maps to GLB -Z (the existing M in `frames.js`). An engine at azimuth theta from body +x toward +y is at `(r cos theta, 0, -r sin theta)`.
   - Scale 1 and identity rotation on every non-articulated node (apply all transforms).
3. **Node names (lowercase, ASCII).**
   - Hull parts: `hull`, `hull_*`.
   - Engines: `engine_B01` to `engine_B33` (Booster), `engine_SL1..3` and `engine_RV1..3` (Ship). Provide a CSV mapping each name to its sim index, ring and azimuth. Each engine node origin sits at its gimbal pivot, with the nozzle axis along -Y at rest. Children: `nozzle`, and an empty `fx_plume_<engine>` at the nozzle exit centre (local -Y is exhaust).
   - Booster: `gridfin_1..3`, `hotstage_ring`, `interstage_actuator_*`, `catch_pin_*` or `catch_lug_*` (pivot at the hardpoint axis), `attach_ship_base` (where the Ship's base origin sits when stacked), `fx_hotstage_deflect`.
   - Ship: `flap_fwd_L/R`, `flap_aft_L/R`, `ship_aft_skirt`, an optional hidden group `hyp_catch_pins` (the sim's pins are hypothetical, see `vehicle_reference.md`, so off by default), `fx_rcs_*`, camera mounts `cam_*`.
   - Each articulated node: origin on the hinge axis, hinge axis = node-local +X, rest pose = zero deflection. For flaps, zero is the sim's fold angle 0 (fully extended in the body y-z plane, positive toward body -x). The current `ship.glb` flap nodes do not meet this (no node rotation, posed mesh); see section 4.
4. **Do not model individual tiles, or 33 engine internals at LOD1 and below.** Model tiles as normal and albedo texture detail, with a second UV set (UV1) on the heat-shield area unwrapped as a cylindrical grid (azimuth, height) for the per-tile temperature texture.
5. **LOD budgets [J].** Triangles: LOD0 up to 300k per vehicle, LOD1 about 40k, LOD2 about 3k. LOD1 and LOD2 may merge engines into a cluster but must keep every `fx_*` and `cam_*` empty and the pivots of fins and flaps.
6. **Materials.** glTF PBR metal-rough only: baseColor, packed occlusion-roughness-metallic, normal, and an emissive mask. Stainless steel is high metallic with moderate roughness. Max texture size 2048. At most 4 materials per vehicle. No custom shaders or vertex colours.
7. **Textures.** WebP in the first pass (the loader supports `EXT_texture_webp`), KTX2 later. Target: LOD0 up to 15 MB per vehicle after compression, about 25 MB total download.
8. **Normals and smoothing.** Split normals by angle (about 30 degrees), no flipped faces, no coplanar overlapping geometry (z-fighting at distance).
9. **Leave out** trademarks, stickers and proprietary CAD you are not entitled to redistribute. SpaceX internal data is not public, so label anything estimated.

## Appendix B: CAD to GLB pipeline

1. In the CAD tool keep each moving part as its own component or body at its pivot. Export STEP (AP214), and for convenience STL or OBJ per part. Fusion exports OBJ/STL/FBX natively [R].
2. **Tessellate.** FreeCAD (LGPL) or OpenCascade-based tools can mesh STEP. Chordal tolerance about 1 to 2 mm on the hull, angular tolerance about 0.5 degrees. Verify the exact tool options yourself; not researched online.
3. **Blender.** Import the meshes, set each part's origin to its pivot, apply scale and rotation, clean and weld, unwrap UVs, bake normal and AO from the high mesh to LOD0, export glTF Binary (+Y up).
4. **Optimise with glTF-Transform** (`npm i -g @gltf-transform/cli`; pin the 4.x version at install and record it). It offers `optimize`, `dedup`, `prune`, `weld`, `simplify`, `resize`, `webp`, `meshopt`, `draco` and `quantize` [S, https://gltf-transform.dev/cli]. LOD1 and LOD2 come from `simplify` with a target ratio, checked visually.
5. **Compression.** Use meshopt (`EXT_meshopt_compression` plus quantisation). It needs only the single-file `meshopt_decoder.module.js` from three's examples for 0.180.0. Draco also works but needs a wasm decoder and its loader.
6. **Vendoring.** Add `GLTFLoader.js`, `BufferGeometryUtils.js` (a GLTFLoader dependency) and the meshopt decoder from the three 0.180.0 tag, unmodified, and update `web/vendor/three/VERSION.txt` with the URLs. The importmap in `web/index.html` already maps `three/addons/`. The server already serves `.glb` and `.wasm`.
7. **Instancing.** Shared meshes (all 33 engines referencing one nozzle mesh) are fine. Do not use `EXT_mesh_gpu_instancing` for gimballed or fin parts, because each needs its own transform.
8. **Check before sending the file:** nodes named as above; scale 1; origin on the base plane; bounding-box height about 72.3 m (Booster) and about 52 m (Ship, matches `VISUAL.shipHeight`); the GLB validates with the Khronos glTF validator.

## Appendix C: documentation to update after the work lands

- Root `CLAUDE.md`: status paragraph and the "Frames" bullet (ECEF in the stream).
- `web/CLAUDE.md`: add the `render/` modules to the three-importing list (or a rule that only `render/` and the four existing files may import three), scope the "GNC never loads three" test, note the vendor additions.
- `docs/build_order.md`: item 2 (ECEF stream and client), item 6 (site geometry, pad, ocean), item 4 (US76 mirrored in the renderer), item 37 (SceneState, feed), item 41 (hot-staging visuals), plus a rendering note.
- `docs/architecture.md`: replace "Rendering plan (not started)" (remove the Cesium sentence; add depth layering, atmosphere and tile decisions).
- `docs/vehicle_reference.md`: add the Booster public figures (72.3 m, 33 engines, 3 fins) with sources.

## Appendix D: sources

- Hillaire paper: https://diglib.eg.org/handle/10.1111/cgf14050
- Reference code (MIT, Epic Games 2020): https://github.com/sebh/UnrealEngineSkyAtmosphere
- Bruneton precomputed scattering (BSD-3, 2017): https://github.com/ebruneton/precomputed_atmospheric_scattering and https://ebruneton.github.io/precomputed_atmospheric_scattering/
- takram three-geospatial (MIT): https://github.com/takram-design-engineering/three-geospatial and https://app.unpkg.com/@takram/three-atmosphere@0.19.1/files/CHANGELOG.md
- A WebGPU Hillaire port (MIT per a search-result listing, not opened): https://awesome.ecosyste.ms/projects/github.com%2Fjolifantobambla%2Fwebgpu-sky-atmosphere
- NASA media guidelines: https://www.nasa.gov/multimedia/guidelines/index.html
- Earth Observatory image use: https://earthobservatory.nasa.gov/ImageUse
- Blue Marble Next Generation: https://science.nasa.gov/earth/earth-observatory/blue-marble-next-generation/base-topography-bathymetry
- Copernicus DEM licence: https://documentation.dataspace.copernicus.eu/APIs/SentinelHub/Data/DEM/resources/license/License-COPDEM-30.pdf and https://registry.opendata.aws/copernicus-dem/
- NAIP: https://www.usgs.gov/centers/eros/science/usgs-eros-archive-aerial-photography-national-agriculture-imagery-program-naip
- Super Heavy: https://en.wikipedia.org/wiki/SpaceX_Super_Heavy
- Starship V3 overview: https://www.space.com/space-exploration/launches-spacecraft/the-worlds-biggest-rocket-how-spacexs-new-starship-v3-differs-from-its-predecessors
- SpaceX vehicle page: https://www.spacex.com/vehicles/starship/
- glTF-Transform CLI: https://gltf-transform.dev/cli
