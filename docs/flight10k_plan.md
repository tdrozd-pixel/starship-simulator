# 10 km flight plan (launch, belly-flop glide, flip, catch)

Status: plan, not started. Builds on [aero_component_model_plan.md](aero_component_model_plan.md), whose slices B, C and D must land first. All vehicle numbers are estimates from rough 1D and planar calculations and probes of `ComponentAero`. SpaceX vehicle data is not public.

**Owner decision (2026-11-30):** the first version flies the **285 t case with a two-engine landing** (section 2). The 135 t of landing propellant is a labeled surrogate. The H20A10 alternative is not pursued. The other defaults in section 9 stand until changed. **Later owner request: the RCS is now in scope**, with the owner's thruster locations ([rcs_design.md](rcs_design.md), section 10 here). It replaces the earlier "no RCS" default.

## 1. Findings that shape the design

1. **Banking gives no crossrange.** Body strips are isotropic crossflow and flap side force is at most 2.9% of weight with the full yaw and roll budgets. Horizontal steering comes from tilting the long axis (`a_h = g * tan(theta)` at terminal q, theta = nose below horizontal), so crossrange needs heading changes. How long a tilt can be held is limited by alpha (section 3).
2. **Heading (M_x) authority reverses** near 43 deg mean flap fold at CG 23.81 m. **Keep the mean fold at 55 deg or more**: there it keeps one sign with little pitch coupling. At a mean of 55 to 60 deg, 0.9 to 1.4% of aero dispersion draws have under half the nominal gain.
3. **Flaps are limited to 25 to 80 deg by flight software** (load peaks near 14 deg). The nominal trim CG window at alpha 90 is then 20.63 to 26.54 m. The window common to 2000 dispersion draws is only 23.49 to 23.87 m, and it shrinks with more draws (23.64 to 23.87 m for 5000).
4. **Add the base-first potential force** (NASA TR R-474) as `AeroParams::baseFirstPotentialScale`, default 0, set to 1 for this flight and dispersed 0 to 1.5 from its own RNG stream. Near alpha 100 deg it is comparable to flap authority, and it acts at the end of the flip. Form to verify against the report, applied at `V_body / A_base` above the base (about 5.2 m), with `u_p` the local velocity there and `c` its lateral part: `F = -rho * scale * A_base * max(-u_p.z, 0) * cos(a'/2) * smoothstep(0, noseGate, -cos(alpha)) * c`, `a' = pi - alpha`. It stays dissipative.
5. **The fixed hop mass model cannot fly this** (CG 13 m). A minimal item 8 is required.
6. **The throttle floor sets the landing mass.** Two engines at 40% give 207.5 tf, so a thrust-to-weight floor of 0.9 or less needs 231 t or more at contact. One engine has no independent roll control.
7. **Navigation breaks:** the radar altimeter is invalid above 500 m and near 90 deg tilt, and it is the only vertical correction. GNSS height and vertical velocity aiding is mandatory.
8. **Mach passes the model's 0.5 limit.** In the trim study a nominal fall from rest at 10 km peaks at 0.516 (0.62 at most over 5000 draws, 0.55 holding -15 deg of tilt), and 60.7% of draws exceed 0.5. Climb-out and wind were not run.

Open-loop drop results from aero slice C (header-tank drop case, 170 t, CG 24.71 m; estimated parameters, without the base-first term; rerun with the 16.5 m^2 forward flap as `sim_cli --scenario drop --fast --altitude 10000 --flaps F`, adding `--aero-dispersions --seed N` for the dispersed runs):

- With equal folds the Ship does not hold 90 deg. Alpha ends near 67 deg at 14 deg fold, 76 at 45, 82.5 at 65 and 84.6 at 85. Reaching about 90 needs a fore and aft differential, and the glide trim depends strongly on the nose slender-body term.
- Folds below about 10 deg are unstable in roll (linear analysis in the trim study, section 12: marginal at 10, damped from 12). This supports a minimum fold well above that.
- At 45 deg with dispersion seeds 1 to 10, nine settle (alpha about 64 to 82 deg) and seed 1 swings tail first. The trim study (section 12) traces this to the +1.10 m body load height shift together with a weak aft pair, and finds that with the base-first term seed 1 settles at alpha 97.8.
- A left/right differential excites a lightly damped roll with a period of about 8 s.
- Hinge moments reach about 450 kN m in these dispersed runs (170 t; 452 at most from 10 km). At 285 t allow more: 306 / 516 kN m forward / aft nominal and up to 629 / 1060 with all flap factors high (trim study, section 9).

### Corrections from the trim study

[aero_trim_study.md](aero_trim_study.md) (aero slice B, estimates only) is newer than the first version of this plan. Sections 1, 2, 3 and 6 now include its results (rerun with the 16.5 m^2, 1.71 m forward flap). **Where they still differ, the study wins.** The numbers below are for the 285 t case (G285) unless noted.

- **Alpha limit:** flight software limits alpha to about 70 to 105 deg, not only theta. The theta range of -8 to +15 deg cannot be held as a sustained command. In the G285 held-tilt runs, nominal pitch trim is missing for part of the time at +8 (6%) and +15 (55%), and with the base-first term also at -8 (15%) and -15 (61%). The H20A10 figures are 35%, 70%, 45% and 77%.
- **M1 gate:** the gate states its alpha range (section 6). At CG 23.81, 99% trim is met at alpha 90 only among the tested 60, 70, 80, 90, 100 and 105. With the base-first term, the best tested CG (23.81) reaches 97.5% over all of 80, 90 and 100 (97.8% before the forward flap change).
- **Base-first term:** at alpha 100 it is about a third of nose-up authority and overtakes it near 117 (H20A10). With it, the share of H20A10 draws that trim falls to 82% at 110 and 49% at 120 (G285: 84% and 52%).
- **285 t case:** CG 23.81. 24.0 is not reachable with the tank law of section 2. Izz computes to 3.96e6 rather than 4.4e6 (4.4e6 assumes a 4.5 m header radius). Yaw gain is 1590 m^3/rad at mean fold 58 (1319 is at 55; 1603 and 1327 before the forward flap change). Keep the mean fold at 55 or more. The common trim window over 2000 draws is 23.49 to 23.87 and shrinks with more draws. Side force reaches 2.90% of weight.
- **Mach:** a nominal fall from rest peaks at 0.516 (0.62 maximum; 0.55 holding -15 deg), yet 60.7% of draws exceed 0.5. Climb-out and wind were not run.
- **Mass alternative (not pursued, owner decision):** the study recommends H20A10 (180 t, 20 t in the header, 10 t aft, CG 23.89) within its 20 to 50 t brief. It trims about as well, with lower hinge moments and Mach. Two engines at 40% give 207.5 tf, so it needs a one-engine catch leg with no roll control, which needs an RCS model. Its roll authority is lower and gusts are larger relative to its authority. Its roughly 30 t of propellant looks thin (rough estimate: 27 t before reserve).
- **Inertia:** the plant needs two propellant lumps. `hopperMassProperties` uses one propellant column, which gives transverse inertia 52% low for the 285 t case.

## 2. Mass and propulsion

Two tanks, one propellant state. With `L = 135 t` and remaining propellant `P`: if `P > L`, header = H and main = P - H, otherwise header = H P / L and main = P - header. CG and inertia are live (neglected: Idot, jet damping, slosh). **The inertia needs two separate propellant lumps**, one per tank, each about its own height: merging them into one column puts the 285 t transverse inertia 52% low.

| Item | Value (estimate) |
|---|---|
| Dry | 150 t at 22 m |
| Nose surrogate tank H | 61 t at 45 m, column 4 m |
| Main tank | 209 t at 10 m, column 4 m |
| Liftoff | 270 t propellant, 420 t total, CG about 19.5 m |
| Glide | about 285 t, CG 23.81 m, Ixx 7.8e7, Izz about 3.96e6 kg m^2 |
| Contact | about 231 to 245 t |

The 135 t of landing propellant is far more than a real header tank holds. Label it a surrogate.

- **Ascent:** 3 engines, thrust to weight 2.0, climb capped at 100 m/s, 3 to 2 engines near 4 to 5 km (floor), MECO near t = 111 s at 9.5 km and 98 m/s, about 134 t used, Mach 0.33.
- **Engines {1, 2}** are used late in ascent and for landing (about 2.1 deg common pitch trim, differential y gimbal gives roll).
- **Pitch authority:** about 0.33 rad/s^2 on 2 engines, 0.5 on 3 (13 deg gimbal, 20 m lever, full throttle; about 0.12 on 2 at the throttle floor).
- **Flip:** all three relight (1 s delay), drop engine 0 once upright. Start failures, ullage and slosh are not modeled, so results are optimistic. Ignition near 1500 m, upright about 5 s later, 300 to 400 m of eastward travel. Leaning back past vertical is essential: the mast face is 12 m east of the seat.
- **Catch leg:** seat base altitude 36.65 m, about 18 s from 300 m. Hover throttle about 0.455 on 2 engines leaves only about 1.3 m/s^2 of downward authority. This is the main tuning risk.

## 3. Flight software (only `fsw::Hal`)

One `HopFlightComputer` with `FlightProfile {Hop, Flight10k}`, so the catch sequence is reused. New pure, allocation-free classes under `flight_sw/{include/fsw,src}/ship/`. All new behavior sits behind the profile, and hop floating-point expressions are not moved.

New modes (existing values unchanged, and numbers are **not** ordered by phase): 11 AscentPitchover, 12 Coast, 13 Glide, 14 Flip, 15 LandingBurn. Order: Prelaunch, Ignition, Ascent, 11, 12, 13, 14, 15, Descent, CatchApproach, CatchHold, CatchFinal, Caught.

| Phase | Law and exit |
|---|---|
| Prelaunch | 20 s gyro bias calibration, RTK required |
| Ascent | Climb `min(100, sqrt(1.6 g (10000 - h)), ramp)`, steer to the MECO point, tilt 8 deg or less, 3 to 2 engines after 0.5 s at the floor, never relight |
| AscentPitchover | Pitch toward nose east at 0.05 to 0.1 rad/s on gimbals, MECO near 45 deg. A residual rate is no longer critical: the RCS can remove 0.1 rad/s in about 7 s |
| Coast | Capture the belly attitude: flaps (about trim, with a floor on dynamic pressure for the gains) cancel most of the aero moment and the RCS makes the rest ([rcs_design.md](rcs_design.md), section 4.1: at MECO the air exceeds RCS authority with the flaps at trim), until q > 2 kPa and attitude error < 20 deg |
| Glide | Predict the flip point with forecast wind; command heading (+/-35 deg) and theta, inside the alpha limit below (no fixed theta range); never turn around; settle both before the trigger |
| Flip trigger | `h_ign = sink * 1.5 s + dh_flip + (v_after^2 - vGate^2) / (2 aPlan) + hGate`. Go/no-go first (RTK, propellant, position box, 3 engines). No-go goes to the pad abort |
| Flip | Rate and acceleration limited profile (35 deg/s or less), quaternion PD plus feedforward on gimbals, flaps fwd 25 / aft 80 then 58, exit at tilt < 20 deg and rate < 10 deg/s |
| LandingBurn | Braking profile to `hGate = 300 m`, zero-effort horizontal law toward the seat, tilt 20 to 8 deg, east keep-out. At hGate need horizontal speed < 5 m/s, error < 25 m, tilt < 8 deg, then `Descent`, otherwise pad abort |
| Descent to Caught | Existing code with Flight10k `CatchConfig` overrides (defaults untouched) |

- **Alpha limit:** flight software limits **alpha**, the angle between the long axis and the air-relative velocity, to about 70 to 105 deg. Clamping theta alone is not enough, because alpha moves away from 90 as horizontal speed builds (about `alpha = 90 - theta - atan(v / sink)`). Estimate it from GNSS velocity and the wind forecast. When a held theta would take alpha out of the range, the limit wins and theta is reduced or reversed. **A theta range of -8 to +15 deg is not sustainable.** In the trim study's G285 runs (fall from rest at 10 km, theta held from t = 20 s to 1500 m), +/-4 deg keeps nominal pitch trim throughout, while +8, +15, and with the base-first term -8, lose it for part of the time. Larger tilts may be used as pulses; how long a pulse may last has not been studied.
- **Open problems with the glide, not solved by this plan:**
  - The 70 to 105 range is not trimmable for every dispersion. With the base-first term scaled 0 to 1.5, 89.7% of draws trim at 70, 94.6% at 105, and 84.2% at all of 70, 80, 90, 100 and 105. The nominal model trims at the tested angles across the range, with and without the term. Flight software gets no knowledge of which draw it is flying.
  - Reach is unverified. At +/-4 deg the study's G285 runs cover only about 0.65 to 0.70 km from t = 20 s to 1500 m, and end with about 30 m/s of horizontal speed. Arriving slow means accelerating and then braking, which covers less. The planned apogee about 1.1 km west of the seat (section 9) and the flip's eastward travel (section 2) must be checked together in guidance simulations before M3. They are planar, still-air runs with ideal attitude hold, not a guidance result.
  - Much of the glide is above Mach 0.5, where the coefficients are not valid (section 1).
- **Attitude reference:** `Rz(heading) Ry(beta) Rz(roll)`, beta from vertical, heading 0 = body +x east. Beta 90 is nose east, belly down, so no roll maneuver is needed.
- **Flap allocation** in order (fwd L, fwd R, aft L, aft R), trim mean about 58 deg and **never below 55** (heading authority reverses near 43 deg):

| Command (+) | Pattern | Effect | Moment per rad per Pa of q [m^3/rad] |
|---|---|---|---:|
| pitch | (+,+,-,-) | +M_y, nose down | about 2640 |
| yaw | (-,+,+,-) | +M_x | about 1590 at mean 58 (1319 at 55); also -292 in M_z |
| roll | (-,+,-,+) | +M_z | about 860; also -478 in M_x |

  Budgets: pitch 10, yaw 7, roll 5 deg. Priority pitch, roll, yaw. Yaw and roll are coupled, so invert the 2 by 2 yaw and roll matrix. At q 8.11 kPa, 10 deg gives about 0.048 rad/s^2 pitch, 0.029 yaw, 0.31 roll (the cross term of the yaw pattern is about -0.10 in roll). Bandwidth 0.3 rad/s or less.
- **Dynamic pressure** without air data: `q = m * |specific force normal to body z| / CdA_fsw`, filtered, 0.5 kPa floor.
- **FSW aero knowledge** is only CdA, three gains and the two yaw and roll cross gains, trim folds and the nominal flip displacement, as constants derived from `aero_sweep`. Never the sim's `AeroParams`.
- **Navigation:** vertical GNSS filter (a second `HorizontalEstimator` instance, delayed fusion), radar blended only below 300 m and 20 deg tilt with innovation gating; GNSS levelling scaled by world-up specific force and disabled below 0.5 g, above 0.1 rad/s and in Flip; heading stays gyro-only (watch the 3 sigma, 1.5 deg limit); IMU at a fixed 23.8 m body height with the rigid-body terms, because the CG now moves.
- **Mass and engines:** FSW keeps its own copy of the tank split; propellant bookkeeping uses engine feedback; an engine mask replaces the constant count. New `MaskedEngineAllocator`; the existing allocator is not edited.

## 4. Traps in the current code

- `SimRunnerConfig::maxSimTime` is 120 s, `sim_cli` 200 s, scenario tests 150 s. This flight takes about 240 s.
- `sim_cli`'s `TimingProbe`, `HopFlightComputer.cpp` (`mode_ >= CatchApproach`) and `test_catch_scenario` compare mode numbers.
- `kSeaLevelEngineCount` is assumed in propellant bookkeeping and thrust helpers.
- `HopScenarioOptions()` adds a 100 m/s gust at 8 s. This flight clears it.
- Ground contact tests only the base, so a belly impact would pass through the ground.
- `JsonMessages.cpp` hardcodes `"scenario": "hop"`.
- The root `CLAUDE.md` says the hop climbs 50 m; `HopConfig::targetAltitude` is 250 m.
- Camera work (other session): the 8000 m far clip hides things near apogee (suggest 20000, pinned in two tests and `camera_stream.md`); pin cameras still aim at 31 m. Camera frames already carry the four actual flap angles (`f32[4] flapAngle` at offset 136 in `camera_stream.md`, version 1), so showing flaps in the camera views needs no new protocol version.
- New telemetry packet `ship_status` (APID about 368, 10 Hz) is emitted only in Flight10k, so the hop golden does not move because of it. Propellant limits need new values (suggest yellow 90 t, red 80 t).

## 5. Work packages

One owner per shared file. W1 to W5 run in parallel after W0.

| WP | Content |
|---|---|
| W0 | Interfaces and stubs in `fsw/ship`, test stubs, CMake; new `catch_mode_flight_unchanged` pins recorded **before** any dynamics or FSW edit |
| W1 | Plant: `MassModel` (two tanks, two-lump inertia), live CG in `HopperDynamics`, mounted IMU, hull impact, base-first term, glide mass case, RCS physics, gas supply, sensor and scenario wiring |
| W2 | Navigation: `MassEstimate`, `VerticalNavFilter`, `AttitudeAiding` |
| W3 | `FlapAllocator`, `BellyAttitudeController`, `GlideGuidance` with the alpha limit |
| W4 | `MaskedEngineAllocator`, ascent, flip and landing burn guidance |
| W5 | Dictionary, generated files, `GncTelemetry` |
| W6 | Single integrator: `HopFlightComputer`, `HopScenario` (`flight10kOptions()`, labeled start-state hooks), `Dispersions`, `sim_cli` (`--flight tenk\|hop`, `--start`, `--summary-json`) |
| W7 | `tools/mc/run_batch.py` |
| W8 to W10 | GNC console (glide and flip regimes, 10 km scales, 300 s history), server (`--flight`, 400 s, scenario string), outside view |
| W11 | Docs and build order |

## 6. Milestones

| M | Run | Gate (from `sim_cli`, not unit tests) |
|---|---|---|
| M0 | Baseline | Full suite, saved CSVs, new pins |
| M1 | Open-loop drop with the glide mass, sweep with base term and 25 to 80 deg | Trim in 99% or more of draws **at alpha 90** (term scaled 0 to 1.5), yaw sign map, speed and Mach. The share over a glide alpha range is below 99% (see below). **Owner checks CG, Mach and the range gate** |
| M2 | Belly attitude hold | 60 s with alpha and heading error < 5 deg, 20 deg heading step settles < 15 s, saturation < 10% |
| M3 | Glide steering from apogee | Within 100 m of the flip point, with alpha held to about 70 to 105 deg |
| M4 | Flip from pre-flip state | Upright within 8 s, no contact; at hGate sink about 30 m/s or less, speed < 5, error < 25 m |
| M5 | Flip through catch | Caught in T0 and T1 |
| M6 | Pad to apogee (can run beside M2 to M4) | 10 km +/- 150 m, belly attitude without tumble |
| M7 | Full flight | Batches below |
| M8 | Apps default to the new flight | Full suite, end-to-end, watched live run |

**M1 alpha range.** Trim study, G285, folds 25 to 80, 5000 draws, share with pitch trim in percent (base-first term scaled by a uniform draw 0 to 1.5):

| CG m | 70 | 80 | 90 | 100 | 105 | all of 80, 90, 100 | all of 70, 80, 90, 100, 105 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 23.81 | 89.7 | 98.8 | 100.0 | 98.7 | 94.6 | 97.5 | 84.2 |

99% is met at alpha 90 only. No tested CG (23.6 to 24.2) reaches 99% over all of 80 to 100, so a range gate at 99% fails as things stand, and no change that would fix it has been identified.

**Proposal for the owner, not adopted:** keep 99% or more at alpha 90, and add a second number, 97% or more of draws trimming at all of 80, 90 and 100 at CG 23.81 (measured 97.5%). The 97% figure is chosen from the measured result: it would catch a regression, but it does not show that this authority is enough, and it leaves up to 3% of draws without trim somewhere in that range. It says nothing about the rest of the 70 to 105 flight software limit (84.2%). Until the owner decides, the range part of M1 is open.

## 7. Verification

Tests cover physics, interfaces and determinism only. The old hop must stay bit-identical. Flight success is measured by `sim_cli --summary-json` and seeded batches, tuned on one seed range and reported on a held-out range.

| Tier | Conditions | Target (placeholder) |
|---|---|---|
| T0 | ideal sensors, no wind | 1 seed caught |
| T1 | modeled sensors, default wind and turbulence | 100 seeds, 98% caught |
| T2 | T1 + aero dispersions | 500 seeds, 90% |
| T3 | T2 + vehicle dispersions, forecast error, 8 m/s crosswind | 500 seeds, 80% |
| T4 | standalone GNSS and dropouts | clean abort, no tower strike |

No tower strikes in T0 to T2, under 1% overall; contact mass 231 t or more in 99%.

## 8. Risks

Heading authority may be a model artifact. The trim window rests on an estimated dry CG. At apogee only the RCS makes torque: its estimated authority and gas supply are untested in simulation, and the capture window (about 20 s) fits about 45 deg, not 90. The flip is optimistic without slosh, plume effects, unsteady aero, flap torque limits or start failures. The catch needs retuning for the new mass, lever arm and engine count. Exact-value pins may differ on MSVC.

## 9. Owner decisions (defaults let work proceed)

| Decision | Default |
|---|---|
| Old hop | Keep as `--flight hop`; apps switch to the new flight at M8 |
| Landing propellant | 135 t surrogate, two-engine landing. Alternative: one engine with the RCS for roll (not pursued) |
| Item 8 scope | Two-tank split with moving CG only |
| Mach above 0.5 | Accept, flag and report; keep 10 km |
| Base-first term | On at 1.0, dispersed 0 to 1.5 |
| RCS | In scope with the owner's thruster locations plus an estimated aft quad (section 10) |
| Heading sensor | Pad gyro calibration only |
| Wind | No gust; default profile as truth and forecast |
| Abort | Placeholder pad abort 42 m west of the seat (the Ship has no legs) |
| Apogee | About 1.1 km west of the seat, nose east throughout |
| Success targets | Section 7 |

## 10. RCS (added after the owner's request)

Design, thruster table, effectiveness and sizing: [rcs_design.md](rcs_design.md). Everything except the owner's thruster locations is an estimate. Where this section and the text above differ, this section and the design win.

- **Layout:** four tangential thrusters below the payload bay (25 kN), two header nose vents (10 kN, heading only), two on the LOX tank (10 kN) and an aft quad (25 kN; the count is an estimate). Pure couples of both signs on all three axes with any one thruster failed (net force free). Without the aft quad there is no pure nose-down couple.
- **Authority at 285 t:** about 1.17 MN m pitch (0.86 deg/s^2), 1.31 heading, 0.45 roll, falling with supply pressure. No axial thrust.
- **Apogee:** captures about 45 deg in the roughly 20 s coast (about 16 s, 1.4 t of gas). At MECO (about 2 kPa, leeward side into the flow) the aero pitch moment with trim flaps is about +2.8 MN m, so Coast must coordinate flaps and RCS.
- **Glide:** heading assist about 0.8 times the flap heading budget at terminal q, more at lower q, and roll damping. It cannot hold a pitch trim shortfall (about 0.4 m of CG at most, and about 40 s of gas), so the M1 alpha range problem stands.
- **Flip:** negligible (about 4 to 17% of flap or gimbal authority). The flip must work without it.
- **Abort:** no translation or braking abort; the pad abort is unchanged.
- **Gas:** estimated use 3.3 to 5.0 t of 6.0 t usable in the main supply. M2, M3, M6 and M7 should report gas used and supply pressure, and T2 and T3 batches should include a stuck-off thruster.
- **Mass:** the initial gas is counted inside the dry and propellant figures; vented gas lowers the mass (watch the 231 t contact floor). CG effect neglected.
- **Arbitration:** unpowered, `BellyAttitudeController` (flaps first, RCS the rest); powered, `PoweredAttitudeController` (gimbals first, RCS the rest). One `RcsAllocator`.
- **Interfaces:** the W0 headers are in `flight_sw/include/fsw/ship/` and `sim_vehicle/include/sim/vehicle/{RcsParams,Rcs,MassModel}.hpp`. This plan never listed the flight software interfaces; the headers are now their definition.
