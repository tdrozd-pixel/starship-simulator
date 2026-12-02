# sim_vehicle

Vehicle models, sensors and the flight software bridge. Namespace `sim::vehicle`. Depends on `sim_core` and `flight_sw` only. Used by the apps `sim_cli`, `sim_server` and `aero_sweep` (offline aero trim study, `docs/aero_trim_study.md`; no networking).

- `HopperDynamics`: 6DOF rigid body (quaternions) about the CG for the Ship V3 hop: three sea-level Raptors at their gimbal points, per-engine throttle and gimbal actuators, thrust vs ambient pressure, axial plus cross-flow drag with a center-of-pressure moment, ground contact at the base. `state().position` is the CG; use `basePosition()` / `pointWorld()` for the base, sensors and the truth stream. A `ContinuousSystem`.
- `HopperParams.hpp`: every vehicle and site number with its source or "estimate" (see `docs/vehicle_reference.md`). `LaunchSite` puts the sim ENU origin on the landing target in WGS-84.
- `Sensors`: `ImuModel` (500 Hz, at the CG), `RadarAltimeterModel` (50 Hz, slant range from the base), `GnssModel` (100 Hz model, 10 Hz solutions in WGS-84 with latency, antenna lever arm, RTK or standalone errors, placeholder satellite counts on their own RNG stream), `GimbalFeedbackModel` (measured gimbal positions, one-sample latency), `FlapFeedbackModel` (100 Hz, one-sample latency, `failed[4]` switches). Each has an `ideal` switch and its own RNG stream from `deriveSeed`.
- Aerodynamics: `HopperParams::aeroModel` selects `SimpleDrag` (default; the hop; flaps have no effect) or `Component` (`aero/ComponentAero` behind `AeroModel`: strip crossflow, nose-first slender-body term, flat-plate flaps; pure, no allocation; every number in `aero/AeroParams.hpp` is an estimate). Any added force term must stay dissipative. The base-first potential term of NASA TR R-474 is omitted (see `docs/aero_component_model_plan.md`).
- Flaps: four actuators in the order fwd L, fwd R, aft L, aft R (fold 0 = fully extended). They hold `flapDefaultAngle` unless `ActuatorCommandMsg::flapsCommanded`. No torque limit.
- `DropScenario`: component aerodynamics, engines off, open-loop flaps, no sensors or flight software (`sim_cli --scenario drop`).
- `FlightSoftwareModel`: `SimHal` (implements `fsw::Hal` over the bus) and runs the flight computer at 100 Hz. This is the hardware-in-the-loop seam; keep truth out of it.
- `Messages.hpp`: bus message structs.
- `Downlink`: `DownlinkQueue` (fixed ring the flight computer's packets go into via `SimHal::downlink`) and `DownlinkModel` (placeholder link: bit rate, latency, jitter, loss; FIFO) delivering to a `TelemetrySink` (`TelemetrySink.hpp`). Consoles only ever get data through this path.
- `TelemetryLogger`: truth vs flight software beliefs to CSV at 100 Hz. Columns are append-only.
- `TruthSnapshotPublisher`: 100 Hz snapshots into a `TruthSnapshotSink`. No networking here; `sim_server` provides the sink.
- `CameraParams.hpp`, `VideoLink`: camera catalog and video link specs (all estimates) and `VideoLinkModel` (100 Hz model, 25 Hz capture, own RNG stream per link, only reads truth). World camera mounts must stay clear of the flown trajectory (a test checks the Ship hull and tower mast).
- `HopScenario`: wires the hop and hands the flight software its vehicle knowledge (mass properties, engine model, antenna and IMU positions) and the target coordinates. Model order: sensors, gimbal, engine and flap feedback, flight software, downlink, loggers.

Rules that bite here: publish actual actuator positions (from the actuator state), never commanded ones; no allocation in `update()`/`derivatives()`; repeated parts (engines, tiles) as structure of arrays.
