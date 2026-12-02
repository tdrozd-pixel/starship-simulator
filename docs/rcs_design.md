# Reaction control system design (build order item 15)

Status: **design and interfaces only.** The headers, parameters, bus messages and HAL calls exist; the plant physics, sensor and allocator are stubs, and `HopperDynamics` refuses `rcs.enabled = true` until the physics lands. RCS is off by default, and the hop does not have one.

**Provenance.** The project owner gave this thruster layout, as locations only:

| Group | Owner's description |
|---|---|
| Forward | "Below the payload bay. Four thrusters sit just beneath the payload section on the upper forward hull." |
| Nose | "Nosecone and header tank area. Two vents connected to the header tanks are positioned near the top of the nosecone." |
| Mid | "Main tank section. Two thrusters are mounted on the liquid oxygen tank section to provide mid-body and rotational control authority." |
| Aft | "Aft base. Additional vents and thrusters sit around the base of the vehicle to balance pitch, yaw, and roll torque at the opposite end from the nose" |

**Everything else here is this project's estimate:** every height, azimuth, radius and exhaust direction, the number of aft thrusters, every thrust, valve, gas and sensor figure, and every result computed from them. SpaceX vehicle data is not public, and nothing here describes the real vehicle.

Parameters live in `sim_vehicle/include/sim/vehicle/RcsParams.hpp`. The flight software's own copy is `fsw::ship::ShipRcsConfig` in `flight_sw/include/fsw/ship/ShipConfig.hpp`; `tests/test_ship_contracts.cpp` checks that they agree.

## 1. Heights chosen

Body frame: +z toward the nose, +x toward the belly (windward side), +y toward the left flaps. Heights are above the base.

Reference heights already in the sim (estimates): catch pins at 38.6 m, forward flaps at about 41.5 to 48 m, nose taper from about 38 to 41 m (the aero strips narrow above 40 m), tip at 52 m. CG 23.81 m in the 285 t glide, 23.34 m at 231 t contact.

- **Payload section:** its lower edge is taken to be about 36 m, so the **forward quad is at 35.0 m**, 3.6 m below the catch pins and clear of the forward flaps. The catch arms close under the pins near there; their interaction with the jets is not modeled.
- **Nose vents: 49.0 m**, where the hull radius is about 2.45 m, just above the forward flaps.
- **LOX tank pair: 18.0 m**, in the upper part of the aft (LOX) tank. A higher position gives less pitch coupling.
- **Aft quad: 2.0 m**, in the engine skirt.

## 2. Thruster table

Index is the order in `fsw/Hal.hpp`. Azimuth is from body +x toward +y. The exhaust direction is a body unit vector, and the force on the vehicle is the thrust times minus that vector. `c` = 0.7071. Thrust is at the supply reference pressure with the valve fully open.

| Index | Id | Group | Height m | Azimuth deg | Radius m | Exhaust (x, y, z) | Thrust kN | Supply |
|---:|---|---|---:|---:|---:|---|---:|---|
| 0 | F1 | forward | 35.0 | 45 | 4.5 | (+c, -c, 0) | 25 | main |
| 1 | F2 | forward | 35.0 | 135 | 4.5 | (-c, -c, 0) | 25 | main |
| 2 | F3 | forward | 35.0 | 225 | 4.5 | (-c, +c, 0) | 25 | main |
| 3 | F4 | forward | 35.0 | 315 | 4.5 | (+c, +c, 0) | 25 | main |
| 4 | N1 | nose | 49.0 | 90 | 2.45 | (0, +1, 0) | 10 | header |
| 5 | N2 | nose | 49.0 | 270 | 2.45 | (0, -1, 0) | 10 | header |
| 6 | L1 | LOX tank | 18.0 | 90 | 4.5 | (-1, 0, 0) | 10 | main |
| 7 | L2 | LOX tank | 18.0 | 270 | 4.5 | (-1, 0, 0) | 10 | main |
| 8 | A1 | aft | 2.0 | 45 | 4.5 | (+c, -c, 0) | 25 | main |
| 9 | A2 | aft | 2.0 | 135 | 4.5 | (-c, -c, 0) | 25 | main |
| 10 | A3 | aft | 2.0 | 225 | 4.5 | (-c, +c, 0) | 25 | main |
| 11 | A4 | aft | 2.0 | 315 | 4.5 | (+c, +c, 0) | 25 | main |

Why these directions:

- **Quads, tangential with alternating sense.** The four give the four sign combinations of (F_x, F_y), with alternating roll sign. So two of them make pure pitch or pure heading torque (their roll torques cancel), and two opposite ones make a pure roll couple with no net force. No jet points into the hull.
- **Aft count of four** (estimate) is the smallest set that does the same at the other end. Forward and aft together then make pure pitch and heading couples with no net force.
- **Nose vents** point sideways (±y). They give heading torque only (M_x, no pitch or roll) on the longest lever. Heading is the weakest flap axis. Sideways also keeps the jets off the windward heat shield.
- **LOX pair** both exhaust to leeward (-x). One alone gives roll torque of one sign (45 kN m) with pitch coupling (58 kN m); the two fired differentially trade the roll sign; fired together they add nose-up pitch (-M_y, the flip direction).

**Layout caveats.** F1, F4, A1 and A4 sit on the windward (tiled) half, which a real vehicle would likely avoid; a layout using only the leeward half and the sides cannot push toward -x as well. Plume impingement on the flaps, the hull, the heat shield and the tower is not modeled. The nose vents are modeled as commandable thrusters; any pressure relief use of header vents is not modeled.

## 3. Control effectiveness

Torque and force of each thruster fully on at reference pressure, about the CG. Sign conventions as in the aero study: +M_x is heading (body x points down in the belly flop), +M_y pitches the nose toward the flow (raises beta, the tilt of the nose from vertical), +M_z rolls about the long axis.

**285 t, CG 23.81 m** (kN m and kN):

| | F1 | F2 | F3 | F4 | N1 | N2 | L1 | L2 | A1 | A2 | A3 | A4 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| M_x | -197.8 | -197.8 | +197.8 | +197.8 | +251.9 | -251.9 | 0 | 0 | +385.5 | +385.5 | -385.5 | -385.5 |
| M_y | -197.8 | +197.8 | +197.8 | -197.8 | 0 | 0 | -58.1 | -58.1 | +385.5 | -385.5 | -385.5 | +385.5 |
| M_z | +112.5 | -112.5 | +112.5 | -112.5 | 0 | 0 | -45.0 | +45.0 | +112.5 | -112.5 | +112.5 | -112.5 |
| F_x | -17.7 | +17.7 | +17.7 | -17.7 | 0 | 0 | +10.0 | +10.0 | -17.7 | +17.7 | +17.7 | -17.7 |
| F_y | +17.7 | +17.7 | -17.7 | -17.7 | -10.0 | +10.0 | 0 | 0 | +17.7 | +17.7 | -17.7 | -17.7 |

**231 t contact, CG 23.34 m:** only M_x and M_y change.

| kN m | F1 | F2 | F3 | F4 | N1 | N2 | L1 | L2 | A1 | A2 | A3 | A4 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| M_x | -206.1 | -206.1 | +206.1 | +206.1 | +256.6 | -256.6 | 0 | 0 | +377.2 | +377.2 | -377.2 | -377.2 |
| M_y | -206.1 | +206.1 | +206.1 | -206.1 | 0 | 0 | -53.4 | -53.4 | +377.2 | -377.2 | -377.2 | +377.2 |

F_z is zero for every thruster: **there is no axial thrust.** The torque rows have rank 3, and the six force and torque rows rank 5.

**Method.** For each axis and sign, a linear program maximizes the torque with the other two torques exactly zero and every duty between 0 and 1 (`scipy.optimize.linprog` on the matrix above; optionally with F_x = F_y = 0, which is a "pure couple"). `ship_rcs_layout_gives_pure_couples_on_every_axis` pins the four-thruster couples.

**Largest torque, other axes zero, kN m (angular acceleration in deg/s^2).** Inertia from the two-lump law: transverse 7.80e7 and axial 3.96e6 at 285 t, 6.10e7 and 3.55e6 at 231 t.

| Case | +M_x | -M_x | +M_y | -M_y | +M_z | -M_z |
|---|---:|---:|---:|---:|---:|---:|
| 285 t, net force free | 1419 (1.04) | 1419 (1.04) | 1167 (0.86) | 1283 (0.94) | 478 (6.9) | 478 (6.9) |
| 285 t, no net force | 1307 (0.96) | 1307 (0.96) | 1167 (0.86) | 1167 (0.86) | 450 (6.5) | 450 (6.5) |
| 231 t, net force free | 1423 (1.34) | 1423 (1.34) | 1167 (1.10) | 1274 (1.20) | 479 (7.7) | 479 (7.7) |
| 231 t, no net force | 1307 (1.23) | 1307 (1.23) | 1167 (1.10) | 1167 (1.10) | 450 (7.3) | 450 (7.3) |

With torque held at zero, the RCS can also make a small lateral force: at 285 t +68 / -54 kN in x and ±75 kN in y (0.19 to 0.26 m/s^2), at 231 t 0.24 to 0.33 m/s^2.

**Weak axis.** Relative to its inertia, **pitch is the weakest** (0.86 deg/s^2), then heading, and roll is strong.

**The owner's three groups alone** (eight thrusters, no aft group) are weak, which is why the aft group matters:

| 285 t, without A1 to A4 | M_x | +M_y | -M_y | M_z |
|---|---:|---:|---:|---:|
| Net force free | 648 | 396 | 512 | 237 |
| No net force | 140 | **0** | 340 | 225 |
| Worst single thruster stuck off (net force free) | 252 | **21** | 137 | **12** |

Without the aft group there is no pure nose-down couple, and one failure can leave almost no roll or nose-down pitch. No thrusters were added to the owner's groups.

### 3.1 Single failures (full layout, 285 t, pure torque, net force free, kN m)

| Failed | Stuck off: +x / -x / +y / -y / +z / -z | Stuck on: +x / -x / +y / -y / +z / -z |
|---|---|---|
| F1 | 1419 / 1090 / 1167 / 908 / 342 / 478 | 1023 / 1419 / 792 / 1283 / 478 / 308 |
| F2 | 1419 / 1023 / 792 / 1283 / 478 / 308 | 1090 / 1419 / 1167 / 908 / 342 / 478 |
| F3 | 1023 / 1419 / 792 / 1283 / 308 / 478 | 1419 / 1090 / 1167 / 908 / 478 / 342 |
| F4 | 1090 / 1419 / 1167 / 908 / 478 / 342 | 1419 / 1023 / 792 / 1283 / 308 / 478 |
| N1 | 1167 / 1419 / 1167 / 1283 / 478 / 478 | 1419 / 1167 / 1167 / 1283 / 478 / 478 |
| N2 | 1419 / 1167 / 1167 / 1283 / 478 / 478 | 1167 / 1419 / 1167 / 1283 / 478 / 478 |
| L1 | 1419 / 1419 / 1167 / 1167 / 478 / 450 | 1352 / 1352 / 1051 / 1283 / 416 / 478 |
| L2 | 1419 / 1419 / 1167 / 1167 / 450 / 478 | 1352 / 1352 / 1051 / 1283 / 478 / 416 |
| A1 | 648 / 1419 / 600 / 1283 / 253 / 478 | 1419 / 764 / 1167 / 717 / 478 / 287 |
| A2 | 764 / 1419 / 1167 / 717 / 478 / 287 | 1419 / 648 / 600 / 1283 / 253 / 478 |
| A3 | 1419 / 764 / 1167 / 717 / 287 / 478 | 648 / 1419 / 600 / 1283 / 478 / 253 |
| A4 | 1419 / 648 / 600 / 1283 / 478 / 253 | 764 / 1419 / 1167 / 717 / 287 / 478 |

**Every axis keeps both signs with any one thruster failed.** The worst case keeps 648 (M_x), 600 (+M_y), 717 (-M_y) and 253 kN m (M_z). At 231 t the worst values are 669, 612, 719 and 254. Torque alone can null any stuck-on thruster, but **gas is the problem**: nulling a stuck-on quad thruster holds up to about 94 kN of thrust (about 137 kg/s), which empties the main supply's usable gas in under a minute. No isolation valve is modeled (`TODO(phase 2, item 15)`), so a stuck-on quad thruster is a loss of the main supply.

## 4. Sizing from the needs

Glide aero figures are from [aero_trim_study.md](aero_trim_study.md) (G285 where it gives them) and from `aero_sweep`. Times are rigid-body estimates with no aero moment, lag or damping unless stated, not simulation results. A 25 kN thruster uses 36.4 kg/s at 70 s Isp, a 10 kN one 14.6 kg/s.

### 4.1 Apogee: pitchover and attitude capture

The ascent ends near 9.5 km at about 98 m/s upward with the nose about 45 deg east of vertical. The belly flop needs beta near 90 deg before dynamic pressure builds on the way down. That window is about 10 s up plus about 10 s down to 2 kPa: **about 20 s**. With the pure +M_y couple (1167 kN m, 0.0150 rad/s^2):

| Maneuver | Time | Thruster impulse | Gas |
|---|---:|---:|---:|
| 45 deg, bang-bang | 14.5 s | 1.45 MN s | 2.1 t |
| 45 deg, rate limited to 0.07 rad/s | 15.9 s | 0.93 MN s | 1.4 t |
| 90 deg, bang-bang | 20.5 s | 2.05 MN s | 3.0 t |
| Stop a residual 0.1 rad/s | 6.7 s | 0.67 MN s | 1.0 t |

So 25 kN quads are about the smallest that capture 45 deg inside the window with some margin. A 90 deg capture does not fit: the gimbal pitchover to about 45 deg stays. The gimbals no longer have to leave an exactly tuned residual rate.

**The RCS cannot overpower the air at MECO by itself.** At 2.11 kPa (98 m/s at 9.5 km, G285, leeward side into the flow while climbing, aero roll 180 deg), the aero pitch moment in MN m is:

| Flaps fwd / aft | alpha 45 | 60 | 75 | 90 |
|---|---:|---:|---:|---:|
| 58 / 58 (trim) | +2.76 | +2.23 | +1.16 | -0.06 |
| 80 / 25 | +0.92 | -0.05 | -1.32 | -2.57 |
| 25 / 80 | +4.22 | +4.06 | +3.18 | +2.00 |

(`aero_sweep sweep --case G285 --alpha 30:90:15 --roll 180 --fwd F --aft A --speed 98 --altitude 9500`; positive raises beta.) With flaps at trim the air pushes toward the belly attitude with more than twice the RCS authority, which helps the capture but can overshoot it. **The coast law must use the flaps to cancel most of the aero moment and the RCS for the rest.** The dynamic pressure then falls to near zero at apogee, where only the RCS acts.

### 4.2 Glide: heading and roll

At the 8.11 kPa terminal dynamic pressure the flap budgets give about 3.74 MN m pitch, 1.57 MN m heading (7 deg) and 0.61 MN m roll (5 deg).

- **Heading assist is significant.** The RCS pure-couple M_x of 1.31 MN m is about 0.8 times the flap heading budget at terminal q, and 3.4 times it at 2 kPa. A 20 deg rest-to-rest heading step on the RCS alone takes about 9 s and 1.3 t of gas (about 0.13 t of it from the small header supply, through a nose vent). This is also the fallback if the flap heading authority is a model artifact.
- **Roll damping fits.** The lightly damped roll mode (about 6.4 s, damping ratio 0.05 in the study's H20A10 case; not computed for G285) needs about 0.2 MN m to add a damping ratio of 0.3 at 5 deg amplitude. In the H20A10 case a 10 m/s lateral gust disturbs roll by about 0.33 MN m (6.0 deg/s^2 on 3.16e6 kg m^2, at its 5.13 kPa); G285 flies at a higher q and was not computed. The pure roll couple is 0.45 MN m, so there is little margin against such a gust on the RCS alone.
- **The nose vents are a small share and drain fast:** 10 kN each from a supply with 300 kg usable, about 20 s of firing.

### 4.3 Flip assist

The RCS gives -M_y 1.17 MN m pure (1.28 with net force). The flaps give about -7.7 MN m at the belly terminal q, and two gimbaled engines about 11 MN m at 40% throttle to 29 MN m at full. **That is only about 4 to 17% of either: negligible for the flip.** In the 1 s engine start delay it adds under 1 deg/s of pitch rate. It can help damp roll and heading while the engines start, and take roll if only one engine runs.

### 4.4 What the RCS cannot do

- **Trim the belly flop.** 1.17 MN m is about 12 to 15% of the flap pitch envelope at terminal q (about +9.9 / -7.7 MN m), or the aero force (about 2.8 MN) acting over a **0.4 m CG offset**. Holding that continuously burns about 146 kg/s, which empties the main supply in about 40 s. It does not close the dispersion gap of the M1 gate except for small, brief shortfalls.
- **Overpower the air at MECO** without the flaps (section 4.1).
- **Fly the flip** (section 4.3).
- **Settle propellant:** there is no axial thrust, and ullage settling is not modeled (item 14).
- **Steer the trajectory.** Its 0.2 to 0.3 m/s^2 of lateral force could trim a few meters near the tower, but no guidance here uses it, and it cannot stop or redirect a fall.

### 4.5 Gas budget

| Use (main supply, rough estimate) | Gas |
|---|---:|
| Attitude capture at apogee | 1.4 to 2.1 t |
| Glide heading assist and roll damping | 1.5 to 2.5 t |
| Flip and engine start | about 0.4 t |
| **Total** | **3.3 to 5.0 t of 6.0 t usable** |

**Authority falls as gas is used,** because thrust follows pressure: after 3 t the main thrusters give 70% of rated thrust, after 5 t 50%. The tables in section 3 are at full pressure. The control law must use the measured pressure, and the budget margin is thin at the upper end. The glide line is the least certain: it is an assumption about duty, not a guidance result.

## 5. Gas supply (placeholder)

Two lumped ullage gas supplies, both estimates:

| Supply | Feeds | Gas at reference | Reference / cutoff pressure | Usable | Repressurization (engines running) |
|---|---|---:|---|---:|---:|
| Header | N1, N2 | 500 kg | 6.0 / 2.4 bar | 300 kg | 5 kg/s |
| Main | F1 to F4, L1, L2, A1 to A4 | 10 000 kg | 6.0 / 2.4 bar | 6 000 kg | 40 kg/s |

- Pressure `p = p_ref * m_gas / m_ref` (isothermal, fixed volume; the ullage growing as the tanks drain, cooling and collapse are ignored).
- Thrust scale `s = clamp(p / p_ref, 0, 1)`, and 0 at or below the cutoff.
- Per thruster, `F = rated * s * open` and `mdot = F / (Isp g0)` with Isp 70 s (cold gas, estimate). `open` is the actual valve opening.
- Ambient back pressure is neglected, which overstates thrust near sea level.
- **Repressurization:** while any engine runs, each supply refills at its rate up to `m_ref`, taking the gas from the liquid propellant (a stand-in for autogenous pressurization, items 11 and 12). With engines off there is none (no boil-off).

**Mass bookkeeping.** The gas supplies are part of the vehicle mass, and the initial charge is counted **inside the existing dry mass and propellant figures**, so enabling the RCS does not change a mass case:

```
vented       = sum(initialGasMass) - sum(gasMass)
vehicle mass = dryMass + liquidPropellant - vented
```

A thruster firing lowers `gasMass` and therefore the vehicle mass. Repressurization moves mass from `liquidPropellant` to `gasMass`: the vehicle mass does not change, but the usable propellant does. In the two-tank law the repressurization draw comes out of the single propellant state. The **CG and inertia effect of the vented gas is neglected** (as if removed at the CG; a few tonnes of 285 t, under about 0.1 m of CG). The 10.5 t of initial gas is a placeholder and large enough that item 10 or 11 work should revisit it. Flight software mirrors this bookkeeping from the valve switches (`MassEstimator`).

## 6. Valves, sensors and failures

**Valve model.** Two parts, run by `HopperDynamics`:

1. Discrete, in `prepare()` (`RcsValveDriver`, like engine ignition): the command becomes the valve drive after a **20 ms opening** or **15 ms closing delay**. Once driven open, the drive stays open for at least **50 ms** (hardware minimum on time). A command pulse that ends before the opening delay elapses does not open the valve.
2. Continuous state `HopperState::rcsValve` (0 to 1), integrated by RK4 with the rigid body: first order toward the drive with a **10 ms** time constant. After the step it is clamped to [0, 1] and set to 0 when the drive is closed and the opening is below 0.001.

The delay and minimum on time are event logic, and the opening is continuous so that force, torque and mass flow are consistent within each 1 kHz step. Minimum impulse bit: 1.25 kN s for a 25 kN thruster (0.5 kN s for 10 kN). One 50 ms pulse of the four-thruster pitch couple changes the rate by about 0.04 deg/s, and of the two-thruster roll couple by about 0.16 deg/s.

**Sensors** (`RcsFeedbackModel`, 100 Hz, one sample of latency, RNG stream `rcs_feedback`, `ideal` switch): a position switch per thruster (open when the actual opening is above 0.5, with a failed switch reporting invalid and closed) and a pressure transducer per supply (1.5 kPa noise, 3 kPa turn-on bias, 12 bits over 10 bar, a failed one reporting invalid and 0 Pa). `fsw::Hal::readRcsFeedback()`.

**Failure modes** (`RcsFault`, initial value in `RcsParams::fault`, changed with `HopperDynamics::setRcsFault`):

- **Stuck off:** the drive stays closed.
- **Stuck on:** the drive stays open whatever is commanded; it drains its supply.

Not modeled: leaks, partial thrust, slow valves, isolation valves, plume impingement, thrust dispersions and two-phase flow.

## 7. Command path and who decides what

- `fsw::ActuatorCommand::rcsCommanded` (default false: all closed) and `rcsOpen[16]`, one on/off per thruster per 10 ms cycle.
- `fsw::ship::RcsAllocator` turns a **wanted average torque** into those bits: pulse modulation with a 50 ms minimum pulse, a deadband, supply pressure scaling and a reserve below which only essential requests are served. One instance, called exactly once per cycle, because it holds the pulse timers.
- **Arbitration:** in every cycle exactly one attitude controller is active, and it alone splits torque between effectors. The allocator only realizes the RCS request.

| Engines | Arbiter | Order | Flaps | RCS gets |
|---|---|---|---|---|
| Off (Coast, Glide) | `BellyAttitudeController` | flaps first, within budgets | allocated about the belly trim | what the flaps cannot make (everything below their minimum q) |
| Running (Ascent, Pitchover, Flip, LandingBurn) | `PoweredAttitudeController` | gimbals and differential throttle first | guidance preset or trim, not allocated | the gimbal allocator's residual (all roll with one engine; everything while no engine is running yet) |

In both rows the RCS is used only when the guidance command sets `rcsEnabled`. Guidance modules never command thrusters.

## 8. Effect on the 10 km flight plan

See also [flight10k_plan.md](flight10k_plan.md), section 10. The owner's earlier "RCS: not now" default is replaced.

- **Apogee:** the "almost no torque at apogee" risk is covered. The pitchover still takes the nose to about 45 deg on the gimbals; MECO no longer needs a precisely swept residual rate. Coast needs flap and RCS coordination (section 4.1). The M6 gate should include gas used.
- **Glide:** heading gets an RCS assist about as large as the flap budget, and a fallback if flap heading authority is a model artifact. Pitch trim and the alpha limit are unchanged. M2 and M3 should report gas used and remaining pressure.
- **Flip:** essentially unchanged (section 4.3). The flip must work with the RCS off.
- **Abort:** the placeholder pad abort is unchanged. The RCS gives no translation or braking abort. A gas or thruster failure during the glide degrades heading and roll control back to flaps only.
- **Mass and trim:** unchanged at full gas by the bookkeeping rule above; vented gas lowers contact mass by a few tonnes, which must be counted against the 231 t contact floor.
- **Hop:** unchanged. `HopFlightComputer` never sets `rcsCommanded`, and the exact-value pins in `tests/test_flight_pins.cpp` hold.
