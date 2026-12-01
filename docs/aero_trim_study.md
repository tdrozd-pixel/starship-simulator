# Aero trim and authority study (slice B)

Date: 2026-11-29, numbers rerun 2026-11-30 after the forward flap estimate changed from 17 m^2 and 1.66 m to 16.5 m^2 and 1.71 m (`aero/AeroParams.hpp`). All tables come from that rerun, with the same dispersion draws as before. Follows [aero_component_model_plan.md](aero_component_model_plan.md), slice B, and serves the 10 km flight (ascent, belly-first glide, flip, landing burn, tower catch) in [flight10k_plan.md](flight10k_plan.md).

**Every number here rests on estimates**: body and flap geometry (partly measured from a third-party 3D mesh), aero coefficients, their dispersion ranges, masses, CG heights, tank positions and inertias. SpaceX vehicle data is not public. The model is subsonic, quasi-steady, without wake, interference between surfaces or plume effects. Nothing below says anything about the real vehicle.

## Reproducing

```bash
cmake --build build --config Release --target aero_sweep
aero_sweep study                 # H20A10, folds 25 to 80, mean 58, 5000 draws (several minutes)
aero_sweep study --case G285     # the 10 km plan's glide mass
aero_sweep sweep --help          # CSV of forces, moments and hinge moments over alpha, roll, flaps
aero_sweep cases                 # the mass cases
sim_cli --scenario drop --fast --altitude 10000 --flaps F   # "Drop run" column of section 12 (F = fold, deg)
```

Conventions: alpha is 0 nose first, 90 deg belly first, 180 tail first. Fold angle 0 is fully extended. +M_x is heading (rotation about body x, which points down in the belly flop), +M_y pitches the nose toward the flow (alpha down), +M_z rolls about the long axis. Dispersion draw `N` is `drawDispersions(deriveSeed(N, "aero"))`, as in the drop scenario. Unless stated, "terminal q" is weight divided by the trimmed drag area. It does not depend on altitude, so flap moments at terminal speed are the same at every height (damping and Mach are not).

## 1. Decision gate verdict

**Passed, with conditions.** There is a mass case and flap range with pitch trim and margin in both directions.

**Owner decision (2026-11-30): the 10 km flight uses the 285 t case G285 with a two-engine landing**, not the H20A10 case recommended below. The table below stays as this study's recommendation for its 20 to 50 t landing propellant brief. It is not the flight configuration. What the choice accepts is listed in section 11.

| | Recommendation |
|---|---|
| Mass case | **H20A10**: 150 t dry at 22 m, 20 t in a nose header tank at 45 m, 10 t in the aft tanks at 10 m. **180 t, CG 23.89 m**, I transverse 4.68e7, I axial 3.16e6 kg m^2 |
| CG target | 23.9 m. At least 99% of draws trim from about 23.0 to 24.5 m |
| Usable flap range | **25 to 80 deg**, trim mean **58 deg** (belly trim fwd 56.8, aft 59.2) |
| Pitch margin at alpha 90, nominal | 3.26 m of CG nose-down, 2.65 m nose-up. 7.85 deg/s^2 nose-down, 5.79 nose-up (all four flaps used, q 5.13 kPa) |
| Over 5000 draws at alpha 90 | 100.0% trim (rounded), 99.4% keep 0.5 m both ways, 5th percentile margin 1.05 m |
| Over 128 range-end corners | 93.8% trim. **The worst corner is 0.49 m short** |

Conditions:

1. **The verdict is for alpha near 90 deg.** Trim in draws falls to 99% at alpha 80, 91% at 70 and 68% at 60 (section 5). Flight software must limit alpha (the angle to the velocity), not only the tilt to the horizon (section 7).
2. **No single CG trims every possible vehicle.** Over 5000 draws a CG that trims all of them must lie in 23.64 to 23.87 m. That window is a sample extreme: it shrinks as draws are added (23.49 to 23.87 m for the first 2000). Use the trim fraction, not this window.
3. **The dry CG estimate matters as much as the aero.** With the dry CG anywhere from 21 to 23 m, 98% or more of draws still trim (99% at 21 m, 98% at 23 m). At 20 or 24 m it drops to 95% and 88%.
4. **Propulsion is not settled by this study** (section 2).
5. **Mach.** 8.1% of H20A10 draws pass the model's 0.5 limit in a belly-first fall from 10 km (nominal peak 0.43). For G285 it is 60.7%.

**Yaw (heading) authority: usable but weak and model-dependent.** See section 6.

## 2. Mass cases

| Case | Header t | Aft t | Mass t | CG m | I transverse 1e6 | I axial 1e6 | CG margin down / up m | Draws trim % | 0.5 m % | Corners trim % |
|---|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| A20 (aft only) | 0 | 20 | 170 | 20.59 | 38.0 | 3.24 | -0.04 / 5.95 | 62.9 | 47.8 | 59.4 |
| H20 (drop "header" case) | 20 | 0 | 170 | 24.71 | 44.7 | 3.06 | 4.08 / 1.83 | 98.4 | 93.6 | 83.6 |
| H15A15 | 15 | 15 | 180 | 22.92 | 45.4 | 3.20 | 2.29 / 3.62 | 98.9 | 96.2 | 87.5 |
| **H20A10** | 20 | 10 | 180 | 23.89 | 46.8 | 3.16 | 3.26 / 2.65 | 100.0 | 99.4 | 93.8 |
| H25A5 | 25 | 5 | 180 | 24.86 | 47.9 | 3.12 | 4.23 / 1.68 | 97.3 | 91.1 | 82.0 |
| H30 | 30 | 0 | 180 | 25.83 | 48.6 | 3.08 | 5.21 / 0.70 | 81.0 | 67.3 | 71.1 |
| H20A20 | 20 | 20 | 190 | 23.16 | 48.7 | 3.26 | 2.53 / 3.38 | 99.4 | 97.6 | 90.6 |
| H25A15 | 25 | 15 | 190 | 24.08 | 50.0 | 3.22 | 3.45 / 2.46 | 99.9 | 99.0 | 90.6 |
| H25A25 | 25 | 25 | 200 | 23.38 | 52.0 | 3.32 | 2.75 / 3.16 | 99.8 | 98.8 | 90.6 |
| H35A15 | 35 | 15 | 200 | 25.12 | 54.2 | 3.25 | 4.50 / 1.41 | 94.7 | 85.8 | 81.2 |
| G285 (10 km plan, glide) | 61 | 74 | 285 | 23.81 | 78.0 | 3.96 | 3.18 / 2.73 | 100.0 | 99.4 | 93.0 |
| C231 (10 km plan, contact) | 36.6 | 44.4 | 231 | 23.34 | 61.0 | 3.55 | 2.71 / 3.20 | 99.8 | 98.6 | 90.6 |
| HOP (450 t aft) | 0 | 450 | 600 | 13.00 | 54.4 | 7.59 | cannot trim | 0 | 0 | 0 |

Inertia in kg m^2. Folds 25 to 80 deg, alpha 90.

**Inertia assumptions.** Dry mass is a thin cylindrical shell, 9 m by 52 m, at the dry CG. Each propellant lump is a separate solid cylinder 4 m long, rotating with its tank: aft radius 4.5 m, header radius set by 833 kg/m^3 bulk density (about 1.4 m at 20 t, 2.4 m at 61 t). Tanks on the axis. Flap mass and slosh are neglected.

**`hopperMassProperties` cannot represent a split load.** It has one propellant column. Merging the lumps at their combined CG gives a transverse inertia of 38.7e6 instead of 46.8e6 for H20A10 (17% low) and 37.2e6 instead of 78.0e6 for G285 (52% low). Single-lump cases (H20, A20) agree. A split case needs two lumps in the plant before its pitch and heading rates mean anything.

**Choosing within 20 to 50 t.** Trim depends on CG, not on total mass. To hold 23.9 m with header mass `h` and total landing propellant `p` (both in tonnes): `h = 8.1 + 0.40 p`, so 20 t splits 16 + 4, 30 t splits 20 + 10, 40 t splits 24 + 16 and 50 t splits 28 + 22.

**Sensitivity of H20A10** (draws that trim at alpha 90):

| Variation | CG m | Draws trim % |
|---|---:|---:|
| Dry CG 20 / 21 / 23 / 24 m | 22.22 / 23.06 / 24.72 / 25.56 | 95 / 99 / 98 / 88 |
| Dry mass 130 / 170 t | 24.12 / 23.70 | 100 / 100 |
| Header tank at 42 / 48 m | 23.56 / 24.22 | 100 / 100 |
| 5 / 15 t extra residual aft (from ascent) | 23.51 / 22.82 | 100 / 99 |
| Header burned first: 15 t left / empty | 23.29 / 21.25 | 100 / 80 |

The same variations for **G285**, the flight case:

| Variation (G285) | CG m | Draws trim % |
|---|---:|---:|
| Dry CG 20 / 21 / 23 / 24 m | 22.75 / 23.28 / 24.33 / 24.86 | 98 / 100 / 100 / 97 |
| Dry mass 130 / 170 t | 23.94 / 23.69 | 100 / 100 |
| Header tank at 42 / 48 m | 23.16 / 24.45 | 99 / 99 |
| 5 / 15 t extra residual aft | 23.57 / 23.12 | 100 / 99 |
| Header burned first with 74 t left aft: 15 t left / empty | 19.73 / 18.04 | **38 / 8** |

G285 depends much less on the dry CG and much more on the header: if its 61 t header drained before the main tank, the glide would lose its pitch trim. The 10 km plan's tank law keeps the header full while the remaining propellant is above 135 t. The tank law itself is not run by this tool.

During the powered phases the gimbals dominate, but the header must not be drained before the glide.

**Propulsion conflict (not an aero result).** Two sea-level engines at the 40% floor give 207.5 tf, more than 180 t, so H20A10 cannot descend on two engines. One engine covers 104 to 280 tf, so it can hover H20A10 at about 65% throttle, gimbaled about 4 deg through the CG, but it gives no roll control, and no RCS is modeled. A rough hand estimate (not a tool result) puts flip, braking and an 18 s catch leg near 27 t before reserve, so 30 t is thin. H25A15 (40 t, CG 24.08) trims just as well if more is needed, and it still needs the one-engine leg. G285 solves the two-engine problem and trims equally well. The choice between them is a propulsion and Mach decision (section 11).

## 3. Pitch trim window and flap effectiveness

Center of pressure range at alpha 90, nominal. The CG must lie inside it.

| Fold range deg | Lowest m | Highest m |
|---|---:|---:|
| 0 to 85 | 20.37 | 26.77 |
| 20 to 75 | 20.59 | 26.45 |
| **25 to 80** | **20.63** | **26.54** |
| 30 to 70 | 21.08 | 25.95 |
| 35 to 70 | 21.37 | 25.76 |

**Effectiveness reversal.** Folding a flap does not reduce its load monotonically:

| Load that peaks | Nominal fold deg | Over 5000 draws |
|---|---:|---|
| Drag, so pitch moment (both pairs) | 14 | 5 to 22 |
| Side force, so heading moment | 44 | 39 to 48 |
| Hinge moment | 20 | 8 to 30 |

Below the drag peak, folding a flap *increases* its pitch moment, so a pitch controller has the wrong sign there. A 25 deg minimum is above the peak in every draw.

**One dispersion at a time** (H20A10, nominal CG margins 3.26 down and 2.65 up). The largest effects:

| Dispersion | cp window m |
|---|---|
| nominal | 20.63 to 26.54 |
| body crossflow Cd 0.4 / 1.0 | 18.68 to 27.84 / 21.58 to 25.95 |
| body load height -1.5 / +1.5 m | 19.43 to 25.22 / 21.83 to 27.86 |
| aft interference 0.7 / 1.5 | 21.61 to 26.58 / 19.23 to 26.47 |
| forward interference 0.7 / 1.5 | 20.61 to 25.91 / 20.66 to 27.50 |
| plate Cd 0.9 / 1.6 | 21.22 to 26.16 / 19.91 to 27.02 |

## 4. Static stability and rate damping

Flaps fixed at the belly trim, still air, H20A10, trim mean 58.

| Motion | Static behavior | Over draws |
|---|---|---|
| Pitch below 90 | **Restoring**: -0.61 deg/s^2 at alpha 85 | 100% |
| Pitch above 90, model | **Neutral**: +0.003 deg/s^2 at alpha 95. The sign is restoring in only 64% of draws and the size is negligible | 64% |
| Pitch above 90, with base-first term | Restoring: +0.50 deg/s^2 at alpha 95 | 100% |
| Roll about the long axis | **Restoring**: +4.85 deg/s^2 at 5 deg of aero roll | 100% |
| Heading (about the velocity) | **No static moment.** Neutral by symmetry in any aero model. A 5 deg roll error also gives -0.29 deg/s^2 in M_x | n/a |

Why pitch is flat at 90: the crossflow loads scale with sin^2(alpha), so the center of pressure does not move there, and the nose slender-body term is gated to zero slope at exactly 90. A linearization at 90 therefore shows pitch attitude as neutral to first order. Pitch moment with fixed trim flaps (deg/s^2): -7.5 at alpha 30, -6.8 at 60, -4.8 at 70, -2.4 at 80, -0.61 at 85, 0 at 90, +0.01 at 100, +0.17 at 150 in the model, against +2.0 at 100 and +6.5 at 150 with the base-first term.

**Free-fall modes** (linearized 3-D velocity, rates and gravity direction, sea level, 91.5 m/s):

| Block | Modes |
|---|---|
| Longitudinal | pitch attitude neutral to first order; two real decays, time constants 5.5 and 4.7 s |
| Lateral | **roll oscillation, period 6.4 s, damping ratio 0.05**; two real decays, 9.3 and 8.0 s |

All lateral modes decay in 100% of 4995 trimmable draws at mean 58. At 10 km density the roll period is unchanged and its damping ratio falls to 0.03.

**Rate damping from strips and flaps:**

| Axis | Sea level: N m s | I/D s | 10 km density: I/D s | Source |
|---|---:|---:|---:|---|
| Pitch | 8.5e6 | 5.5 | 9.5 | strips mostly |
| Heading | 6.0e6 | 7.8 | 13.5 | strips mostly |
| Roll | 2.4e5 | 13.3 | 23.0 | flaps only (the body strips are axisymmetric) |

The strips give useful pitch and heading damping. Roll has strong stiffness and little damping, so the flight software must damp it actively. Near apogee the speed is close to zero and there is almost no stiffness, damping or control: from rest at 10 km, q reaches half of terminal only after 13 s (9.2 km; G285: 16 s, 8.8 km). The model has no other torque source there (no RCS).

## 5. Pitch capability versus angle of attack

H20A10, folds 25 to 80, nominal, as angular acceleration at q 5.13 kPa. Trim exists when the range brackets zero.

| Alpha | Model: range deg/s^2 | cp window m | Draws trim % | With base-first term: range | cp window m | Draws trim % |
|---:|---|---|---:|---|---|---:|
| 50 | -12.5 to -1.8 | 24.8 to 31.3 | 35 | same | same | 35 |
| 60 | -11.9 to +0.3 | 23.7 to 29.9 | 68 | same | same | 68 |
| 70 | -10.3 to +2.8 | 22.7 to 28.7 | 91 | same | same | 91 |
| 80 | -8.1 to +5.4 | 21.7 to 27.5 | 99 | same | same | 99 |
| 90 | -5.8 to +7.8 | 20.6 to 26.5 | 100 | same | same | 100 |
| 100 | -5.7 to +7.8 | 20.6 to 26.6 | 100 | -3.8 to +9.8 | 19.9 to 25.6 | 98 |
| 110 | -5.5 to +7.6 | 20.4 to 26.7 | 100 | -1.5 to +11.6 | 19.0 to 24.6 | 82 |
| 120 | -5.1 to +7.2 | 20.1 to 26.9 | 100 | +0.6 to +12.8 | 18.0 to 23.6 | 49 |
| 150 | -2.5 to +3.9 | 18.4 to 28.1 | 100 | +3.8 to +10.2 | 14.1 to 19.9 | 0 |
| 180 | none (no crossflow) | | | none | | |

**Disturbance scale:** a 10 m/s step of wind along the nose axis turns the flow 6.2 deg and costs up to about 1.0 deg/s^2 in pitch. A 10 m/s lateral step costs 6.0 deg/s^2 in roll and 0.37 in heading.

## 6. Control authority and yaw

**Per combination** (deg/s^2 for +10 deg from the belly trim, H20A10; positive pattern entries fold the flap; q 5.13 kPa):

| Combination | Heading x | Pitch y | Roll z |
|---|---:|---:|---:|
| fwd L alone | -0.37 | +0.48 | -2.23 |
| aft L alone | +0.71 | -0.77 | -4.15 |
| fwd pair | 0 | +0.95 | 0 |
| aft pair | 0 | -1.55 | 0 |
| pitch: fwd +, aft - | 0 | +2.92 | 0 |
| roll: L -, R + | -0.57 | +0.11 | +13.51 |
| fore roll: fwd L -, fwd R + | +0.56 | -0.10 | +4.48 |
| aft roll: aft L -, aft R + | -1.13 | +0.21 | +9.02 |
| diagonal (heading): fwd L and aft R -, fwd R and aft L + | +1.68 | +0.11 | -4.54 |

The diagonal makes more roll acceleration than heading acceleration, so an allocator must cancel its roll with the roll pattern. Mirrored deflections are not exactly opposite (see the pairs at -10 deg in the tool output).

**Pure single-axis envelope** (other two axes held within 0.15 deg/s^2, 0.3 for roll; all four flaps free in 25 to 80):

| Axis | Nominal deg/s^2 | Flaps at + (fL fR aL aR) | Smaller side over 200 draws: 5th pct / median |
|---|---|---|---|
| Heading | +/-2.31 | 40 80 70 51 | 0.95 / 2.43 |
| Pitch | +7.85 / -5.79 | 80 80 25 25 | 2.15 / 5.75 |
| Roll | +/-20.2 | 30 80 45 68 | 10.3 / 23.0 |

All 200 draws had authority of both signs on all three axes.

**Heading authority map**: largest pure |M_x|, smaller of the two signs, alpha 90, nominal, deg/s^2 at q 5.13 kPa with H20A10 transverse inertia.

| CG m | 0-85 | 10-80 | 20-75 | 25-70 | 35-75 | 45-80 | 0-40 | 20-45 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 22.5 | 4.12 | 2.80 | 1.51 | 0.90 | 1.04 | 1.14 | 3.53 | 1.42 |
| 23.0 | 2.62 | 1.62 | 1.30 | 0.98 | 1.30 | 1.60 | 2.62 | 0.97 |
| 23.5 | 2.26 | 1.96 | 1.62 | 1.24 | 1.62 | 1.96 | 1.57 | 0.71 |
| 24.0 | 2.78 | 2.42 | 1.99 | 1.56 | 1.99 | 2.34 | no trim | 0.45 |
| 24.5 | 3.53 | 2.94 | 2.28 | 1.47 | 2.28 | 2.71 | no trim | no trim |
| 25.0 | 2.59 | 2.03 | 1.41 | 0.80 | 1.37 | 1.60 | no trim | no trim |
| 25.5 | 1.69 | 1.23 | 0.73 | 0.29 | 0.67 | 0.61 | no trim | no trim |

**Where the sensitivity changes sign.** dM_x per degree of diagonal command, about the pitch trim:

| Mean fold | 25 | 30 | 35 | 40 | 45 | 50 | 55 | 60 | 65 | 70 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| deg/s^2 per deg | -0.103 | -0.100 | -0.070 | -0.025 | +0.028 | +0.086 | +0.144 | +0.196 | +0.239 | +0.268 |
| Draws with negative sign % | 100 | 89 | 84 | 66 | 10 | 0 | 0 | 0 | 0 | 0 |

The nominal sign change is at a **42.5 deg mean fold** (G285: 43.0). Among draws that show a change, the median is 42.5, the 95th percentile 46 and the largest 54.5 deg (G285: 42.5, 46.5 and 51.0).

**Versus alpha** (pure envelope): +/-0.16 at 60, 1.08 at 75, 2.31 at 90, 2.23 at 105, 1.99 at 120, 1.15 at 150, 0 at 180.

**Written view of yaw authority.**

- It exists in the model, and at a mean fold of 55 to 60 deg it has one sign with little pitch coupling. **Keep the mean fold at 55 or more** and never let a controller pass through 35 to 50 deg while commanding heading.
- It is the weakest axis. With the 10 km plan's 7 deg diagonal budget it is about 1.2 deg/s^2 at mean 58. A 20 deg heading change then takes roughly 8 s as a bang-bang estimate, ignoring lag, damping and roll coupling. A flight software bandwidth of 0.3 rad/s or less will be slower.
- It beats the heading disturbance from a 10 m/s lateral gust (0.37 deg/s^2), but the same gust disturbs roll by 6.0 deg/s^2, and roll takes the same flaps first.
- It fades fast below alpha 75.
- At a mean of 55 to 60 deg, about 1% of draws have less than half the nominal gain and 0.1% less than a quarter (G285 figures, section 11).
- **Do not trust it further than that.** All of it comes from the side force of flat plates, with no wake, no interference between surfaces and a load point that moves with fold by assumption. It is the first thing to check with CFD, and a flight design should have a fallback (gimbals after relight, or an RCS, item 15).
- **Banking is not a substitute.** Rolling about the long axis gives a lateral lift-to-drag ratio of only 0.04 at 10 deg and 0.08 at 30 deg, because the body strips are isotropic crossflow. Horizontal steering needs the long axis tilted, so cross-range needs heading changes.

## 7. Glide capability

**Steady trimmed glide** (flaps trimmed, force balancing gravity, H20A10, speeds at sea level density):

| Alpha | Trim fwd / aft | Nose above horizon deg | L/D, + toward the nose | Speed m/s | With base-first term: trim |
|---:|---|---:|---:|---:|---|
| 60 | 78.9 / 27.1 | -2.1 | +0.53 | 91.5 | same |
| 70 | 74.9 / 41.1 | -1.0 | +0.35 | 89.8 | same |
| 80 | 65.1 / 50.9 | -0.2 | +0.17 | 89.7 | same |
| 90 | 56.8 / 59.2 | 0 | 0 | 91.5 | same |
| 100 | 56.8 / 59.2 | +0.3 | -0.17 | 92.9 | 49.5 / 66.5 |
| 115 | 56.6 / 59.4 | +1.8 | -0.43 | 100.5 | 30.4 / 79.6 |
| 130 | 56.2 / 59.8 | +5.8 | -0.68 | 117.8 | no trim (from 120) |

No trim exists at alpha 55. In steady glide the long axis stays nearly level whatever the L/D, because the force is almost all normal to the body and axial drag is small. **So steady glide is the wrong picture of this vehicle**: horizontal speed along the axis builds under tilt, decays very slowly, and is removed only by tilting the other way. These steady states take far longer to reach than the descent lasts.

**What steering actually does:** fall from rest at 10 km, hold the nose `theta` below the horizon from t = 20 s, down to 1500 m. Planar point mass, ideal attitude hold, trimmed flaps, still air, H20A10.

| theta deg | Term | Horizontal accel at 20 s m/s^2 | Travel m | Horizontal speed at 1500 m | Alpha range deg | Time without nominal trim |
|---:|---|---:|---:|---:|---|---:|
| -15 | off | -1.83 | -2567 | -87 | 105 to 140 | 0% |
| -15 | on | -1.96 | -3139 | -95 | 105 to 147 | **77%** |
| -8 | off | -1.05 | -1819 | -60 | 98 to 127 | 0% |
| -8 | on | -1.08 | -2060 | -64 | 98 to 131 | **45%** |
| -4 | off | -0.54 | -1047 | -35 | 94 to 113 | 0% |
| -4 | on | -0.54 | -1107 | -36 | 94 to 114 | 0% (margin down to 0.7 deg/s^2) |
| 0 | either | 0 | 0 | 0 | 90 | 0% |
| +4 | either | +0.55 | +1156 | +37 | 65 to 86 | 0% (margin down to 1.7) |
| +8 | either | +1.11 | +2115 | +64 | 49 to 82 | **35%** |
| +15 | either | +2.06 | +3171 | +95 | 33 to 75 | **70%** |

- Horizontal acceleration is about `g tan(theta)` at terminal q. At t = 20 s the H20A10 runs reach about 70 to 80% of it (q is 0.8 of terminal), and the G285 runs about 57 to 66% (q 0.66 of terminal).
- **A sustained tilt beyond about +/-4 deg runs out of pitch trim** (nose-down side with either model, nose-up side with the base-first term), because alpha moves away from 90 as horizontal speed builds: about `alpha = 90 - theta - atan(v / sink)`. Larger tilts are fine for short pulses.
- Flight software should **limit alpha to about 70 to 105 deg**, estimated from GNSS velocity and the wind forecast, not clamp `theta` alone. A fixed -8 to +15 deg command range is not usable as sustained values.
- The H20A10 +4 deg run ends with 37 m/s of horizontal speed after 1.2 km. Arriving slow means accelerating and then braking, which covers much less ground. Check the planned apogee offset in guidance simulations.
- Mach stays at 0.43 to 0.46 in the H20A10 runs. The G285 runs peak at 0.51 to 0.55, outside the model's range.

The same runs for **G285**, the flight case (the first tilt table is H20A10):

| theta deg | Term | Horizontal accel at 20 s m/s^2 | Travel m | Horizontal speed at 1500 m | Alpha range deg | Time without nominal trim |
|---:|---|---:|---:|---:|---:|---:|
| -15 | off | -1.51 | -1779 | -83 | 105 to 133 | 0% |
| -15 | on | -1.61 | -2108 | -91 | 105 to 139 | **61%** |
| -8 | off | -0.87 | -1184 | -54 | 98 to 119 | 0% |
| -8 | on | -0.89 | -1296 | -56 | 98 to 122 | **15%** |
| -4 | off | -0.45 | -652 | -30 | 94 to 107 | 0% |
| -4 | on | -0.45 | -676 | -30 | 94 to 107 | 0% (margin down to 2.5 deg/s^2) |
| 0 | either | 0 | 0 | 0 | 90 | 0% |
| +4 | either | +0.45 | +698 | +31 | 72 to 86 | 0% (margin down to 3.2) |
| +8 | either | +0.91 | +1352 | +57 | 58 to 82 | **6%** |
| +15 | either | +1.70 | +2147 | +92 | 41 to 75 | **55%** |

G285 builds horizontal speed more slowly relative to its sink rate, so alpha moves less and the same tilt is lost for a smaller share of the time. The conclusion does not change: -8 to +15 deg cannot be held. It also covers less ground at the same tilt (about 0.65 to 0.70 km at +/-4 deg against 1.05 to 1.16 km).

## 8. Terminal speed and Mach, belly first

Trimmed flaps, US76, still air. Speed m/s (Mach).

| Altitude km | H20A10, 180 t | G285, 285 t |
|---:|---|---|
| 10 | 157.5 (0.53) | 198.1 (0.66) |
| 8 | 139.7 (0.45) | 175.7 (0.57) |
| 6 | 124.7 (0.39) | 156.8 (0.50) |
| 4 | 111.9 (0.34) | 140.7 (0.43) |
| 2 | 101.0 (0.30) | 127.0 (0.38) |
| 0 | 91.5 (0.27) | 115.1 (0.34) |

Over the draws, H20A10 sea level speed is 78.5 (5th percentile), 91.1 (median) and 112.3 m/s (95th). Folding both pairs from 20 to 75 deg changes it only from 82 to 96 m/s, so flaps are a weak speed brake.

**A fall from rest at 10 km never reaches the 10 km terminal speed:**

| | H20A10 | G285 |
|---|---|---|
| Nominal peak | 134.8 m/s, Mach 0.435 at 7.6 km | 161.7 m/s, Mach 0.516 at 6.8 km |
| Draws: Mach median / 95th / max | 0.433 / 0.507 / 0.529 | 0.514 / 0.595 / 0.619 |
| Draws above Mach 0.5 | 8.1% | 60.7% |
| Ground | 93 s at 93.6 m/s | 78 s at 119.5 m/s |

## 9. Hinge moments

Positive pushes toward folding. Flap weight and inertia are neglected, and the actuators have no torque limit.

| kN m per flap, forward / aft | H20A10 (q 5.13 kPa) | G285 (q 8.11 kPa) |
|---|---|---|
| At the belly trim | 115 / 178 | 178 / 288 |
| Worst, folds 25 to 80, alpha 0 to 180, roll +/-30, nominal | 194 / 326 | 306 / 516 |
| Worst, folds 0 to 85, all flap factors at their upper ends | 398 / 670 | 629 / 1060 |

These are at the belly terminal q. Gusts, tilted dives and the flip entry can raise q. A torque limit (item 19) should be sized with margin above 1.1 MN m for the heavy case.

## 10. Starting the flip

Aero pitch moment in MN m, H20A10, q 5.13 kPa. Negative raises the nose toward tail first.

| Alpha | Nose-up flaps (fwd 25, aft 80) | with term | Nose-down flaps (fwd 80, aft 25) | with term |
|---:|---:|---:|---:|---:|
| 90 | -4.7 | -4.7 | +6.4 | +6.4 |
| 100 | -4.7 | -3.1 | +6.4 | +8.0 |
| 120 | -4.1 | +0.5 | +5.9 | +10.5 |
| 150 | -2.1 | +3.1 | +3.2 | +8.4 |
| 180 | 0 | 0 | 0 | 0 |

- The flaps can start the rotation: about -4.7 MN m, or -5.8 deg/s^2, from the belly (G285: -7.7 MN m).
- With flaps alone, the flow held and no damping (optimistic), 180 deg is reached in 5.8 s in the model. With the base-first term the rotation stops at 150 deg (G285: 5.9 s, and 153 deg with the term).
- **The engines dominate.** At 15 deg of gimbal on a 20.4 m lever, two engines give 10.7 MN m at 40% and 29 MN m at full throttle, three give 16 to 43 MN m. The largest opposing aero moment with the nose-up setting is about 3.1 MN m (4.8 for G285).
- Tail first at an off-axis angle, the term pushes the vehicle back toward belly first. By itself it reaches about 5.8 MN m near 135 to 140 deg at this q (net 3.1 MN m with the nose-up flaps). During the landing burn this is a disturbance the gimbals must hold, and the model without the term does not show it.
- The model's quasi-steady loads are least valid exactly here (no unsteady aero, no plume interaction).

## 11. Check against flight10k_plan.md

The first column is the plan as first written, before this study. The plan has since been revised to the values on the right.

| Plan statement (as first written) | This study |
|---|---|
| Glide about 285 t, CG 23.8 to 24.0 m | CG **23.81** m. With its own two-tank law the CG is at most 23.81 around the glide and falls on both sides (23.34 at 231 t contact; adding main propellant above 135 t also lowers it), so **24.0 is not reachable** |
| Ixx 7.8e7, Izz 4.4e6 | Ixx agrees (7.80e7). I get **Izz 3.96e6**. 4.4e6 corresponds to both tanks at 4.5 m radius; 61 t in a 4 m column is about 2.4 m radius. About 10% in roll rate |
| Folds 25 to 80, nominal window 20.63 to 26.60 m | **20.63 to 26.54**. The plan's upper end agreed with the old forward flap estimate; the smaller flap lowers it by 0.06 m |
| Load peaks near 14 deg | Agrees (drag; 5 to 22 over draws) |
| Window common to 2000 draws 23.45 to 24.23 m | I get **23.49 to 23.87** (draws seeded as the drop scenario seeds them) and 23.64 to 23.87 for 5000. It depends on the sample, so do not design to its upper end. G285 (23.81) is 0.06 m below that upper end |
| Trim mean about 58 | Agrees: 57.4 / 58.6 at 90 deg |
| Heading reverses near 43 deg at CG 24 | Agrees (43.0 for G285 at 23.81, 42.5 for H20A10 at 23.89) |
| 1 to 2% of draws have too little heading gain at 55 to 60 | Agrees if "too little" means under half of nominal: 1.4% at 55, 1.1% at 58, 0.9% at 60. No sign reversals at 55 and above in these figures |
| Gains pitch 2600, yaw 1300, roll 850 m^3/rad | Pitch 2641 and roll 859 agree. **Yaw at mean 58 is 1590** (1319 is the value at 55). The yaw pattern also gives -292 in roll and the roll pattern -478 in yaw, so invert the 2 by 2 |
| At q 8.2 kPa, 10 deg: 0.047 pitch, 0.025 yaw, 0.27 roll rad/s^2 | At 8.11 kPa: 0.048, 0.029, 0.31 (0.28 with Izz 4.4e6) |
| Flap side force under 2% of weight | **2.90%** with the full yaw 7 and roll 5 budgets. The conclusion (no useful bank steering) stands |
| `a_h = g tan(theta)` | Agrees at terminal q. See section 7 for the alpha limit |
| theta command -8 to +15 deg | **Disagree as sustained values** (section 7, both cases). Limit alpha instead |
| Base-first term comparable to flap authority near alpha 100 | At 100 it is about 2 deg/s^2, a third of the 5.8 deg/s^2 nose-up authority (H20A10). It overtakes that authority near 117 deg |
| Mach 0.55 to 0.6 nominal, up to 0.68 dispersed | I get lower: fall from rest peaks at **0.516** nominal and 0.62 over draws (0.55 holding -15 deg of tilt). Climb-out and wind are not in these runs |
| Hinge moments about 450 kN m in dispersed drops (170 t) | Consistent for that case (452 kN m at most, seeds 1 to 10 at fold 45 from 10 km). At 285 t allow more (section 9) |
| M1: trim in 99% or more of draws with the term and 25 to 80 | **Met at alpha 90 (100%), not over a glide range.** See below |

M1 detail: G285, base-first term scaled uniformly 0 to 1.5 from its own stream (`aero_base_first`).

| CG m | alpha 60 | 70 | 80 | 90 | 100 | 105 | all of 80 to 100 | all of 70 to 105 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 23.60 | 59.3 | 86.5 | 97.8 | 100.0 | 99.5 | 96.4 | 97.3 | 82.8 |
| 23.81 | 65.5 | 89.7 | 98.8 | 100.0 | 98.7 | 94.6 | 97.5 | 84.2 |
| 24.00 | 70.5 | 92.2 | 99.2 | 100.0 | 97.5 | 92.2 | 96.7 | 84.5 |
| 24.20 | 76.0 | 94.8 | 99.8 | 99.9 | 95.9 | 89.6 | 95.7 | 84.4 |

The M1 gate should state the alpha range. With 99% required over all of 80 to 100 deg, no CG in this table passes: the best, 23.81, reaches 97.5% (97.8% before the forward flap change). The "all of" columns test only the listed alphas.

**H20A10 against G285.** Aerodynamically almost the same: same CG within 0.1 m, same trim statistics, and nearly the same pitch and heading angular accelerations (7.85 / 5.79 against 7.27 / 5.66, heading 2.31 against 2.10), because q and inertia both grow. G285 has more roll authority per inertia and smaller gust effects relative to its authority, but about 1.6 times the hinge moments, speeds 1.26 times higher, and most draws leave the model's Mach range. **Within the 20 to 50 t brief, this study recommends H20A10** (or H25A15 for 40 t). If the flight keeps a two-engine landing, G285 is acceptable for pitch trim at alpha 90.

**The owner chose G285 with a two-engine landing.** That avoids the one-engine catch leg and the RCS model it needs (section 2). It does not settle the following, which stay open:

- Its 135 t of landing propellant is a labeled surrogate that no real header tank holds.
- 60.7% of draws exceed Mach 0.5 in a fall from rest, so many of its glide results use subsonic coefficients outside their stated range. Climb-out and wind were not run.
- Hinge moments are about 1.6 times those of H20A10, up to 1.06 MN m with all flap factors high, and no torque limit is modeled.
- At a sustainable tilt of +/-4 deg it covers only about 0.65 to 0.70 km in the section 7 runs. Whether the planned apogee offset can be flown is not shown.
- Trim depends on the header staying full during the glide (section 2).
- The M1 gate is not met over an alpha range: 97.5% of draws trim at all of 80, 90 and 100, and 84.2% at all of 70, 80, 90, 100 and 105.

## 12. Cross-check of the open-loop drop runs

Case H20 (170 t, CG 24.71 m), all flaps at one fold. The study's static and linear analysis against the nonlinear drop scenario. "Drop run" is the final alpha at 100 m from `sim_cli --scenario drop --fast --altitude 10000 --flaps F` (the default header mass case, no initial roll). The default release altitude of 3000 m is too short for the pitch motion to settle: it ends at 67.3, 67.5, 67.7, 75.1, 81.4 and 83.6 deg for the six folds.

| Fold deg | Stable alpha here | Drop run | Largest lateral eigenvalue 1/s | Lateral oscillation period s |
|---:|---:|---|---:|---:|
| 5 | 66.4 | 66.4 | +0.033 (unstable) | 42.7 |
| 10 | 66.7 | 66.7 | -0.002 (marginal) | 27.3 |
| 14 | 67.2 | 67.2 | -0.023 | 19.8 |
| 45 | 75.9 | 76.0 | -0.050 | 7.1 |
| 65 | 82.4 | 82.6 | -0.044 | 6.6 |
| 85 | 84.8 | 84.6 | -0.024 | 9.3 |

The agreement is close: both come from the same aero model, so it checks the analysis, not the physics. The roll period of "about 8 s" lies in the 6.6 to 9.5 s range found for folds 30 to 85.

**Why equal folds do not hold 90 deg.** At equal folds the CG (24.71) is above the center of pressure at 90 deg (23.27 m at 45/45), so the vehicle pitches nose-down until the nose slender-body force, which grows below 90, balances it. Holding 90 needs a fore and aft differential: 50.5 / 65.5 for this case at mean 58.

**Seed 1 swings tail first.** At 45/45 its center of pressure at 90 deg is 25.23 m, *above* the CG, so the moment is nose-up at every alpha. This is a trim offset, not an instability of the model: seed 1 still has a pitch window of 23.24 to 27.10 m (folds 0 to 85), so a fore and aft differential trims it.

| Seed 1 parameters that differ most | M_y / abs(F_x) at 90 deg, fold 45, m (+ is nose-down) | Stable alpha |
|---|---:|---|
| nominal everything | +1.43 | 75.9 |
| full seed 1 | -0.52 | none |
| only body load height **+1.10 m** | +0.54 | 83.2 |
| only aft and forward interference (**aft 0.72**) | +0.76 | 81.9 |
| only flap slopes (**aft K_p 0.56**) | +1.10 | 79.4 |
| seed 1 with load shift nominal | +0.46 | 83.2 |
| seed 1 with interference nominal | -0.07 | 128.8 (does not return to the belly) |
| seed 1 with flap slopes nominal | -0.30 | 149.0 (does not return to the belly) |

With the base-first term on, the same seed 1 run has a stable equilibrium at **alpha 97.8** and does not swing tail first (`aero_sweep sweep --seed 1 --case H20 --alpha 95:99:0.2 --fwd 45 --aft 45 --base-first-term`). So the tail-first outcome also depends on the omitted term.

**Cause: the +1.10 m body load height shift together with a weak aft pair (interference 0.72, slope 0.56).** No parameter does it alone. The load shift is the largest contributor (0.89 m) and the only one whose removal restores a belly equilibrium. Body Cd, plate Cd and axial coefficients are not involved.

## 13. The omitted base-first term

The sim model drops Jorgensen's potential force for base-first flow (plan section 3.1). The reference does not support dropping it. `aero_sweep --base-first-term` adds a lumped reconstruction at `V_body / A_base` below the nose apex (5.1 m above the base), in the form the 10 km plan proposes, faded in over the model's `noseGate`. It is a sensitivity case, not a validated model.

| Result | Effect of the term |
|---|---|
| Belly trim, mass case, flap range, terminal speed at 90 | **None** (zero at 90) |
| Heading and roll authority | None (a centerline force makes no M_x or M_z at zero roll) |
| Pitch trim above 90 | Window moves aft. H20A10 draws that trim: 98% at 100, 82% at 110, 49% at 120 (model: 100%) |
| Pitch static stability above 90 | Neutral becomes clearly restoring. It helps passive stability |
| Glide with nose raised (moving belly-away from the nose) | Loses trim at -8 deg sustained; steady trim ends near alpha 115 |
| Glide with nose lowered, and the equal-fold drop alphas (all below 90) | None |
| Dispersion seed 1 at fold 45 (section 12) | **Settles at alpha 97.8 instead of going tail first** |
| Flip | Opposes the rotation above about 117 deg; flaps alone stop at 150 deg |
| Tail-first landing burn | Adds up to about 5.8 MN m (at 5.13 kPa) toward belly first |

**It must be settled (reference data or CFD) before any result above alpha 100 is relied on.** Designs should pass with the term both off and on.

## 14. Limits

- All inputs are estimates; dispersion ranges are guesses, and uniform draws over them are not probabilities about a real vehicle. Percentages describe the ranges.
- Draws vary the aero model only. Mass property uncertainty is shown one at a time (section 2), not combined with the draws.
- Left and right flaps of a pair always get the same draw, so these studies show no aerodynamic asymmetry trim.
- Authority and trim are steady values: no actuator rate, lag or torque limit.
- Section 7's tilt runs are a planar point mass with ideal attitude hold, no wind and no guidance. Sections 8 and 10 are simpler still.
- The pure-envelope search uses a 1 deg grid and holds the other axes within a tolerance, not exactly at zero.
- Mach above 0.5 is computed with subsonic coefficients and is not valid.
- `TODO(phase 3, item 17)`: compressibility and CFD corrections. Priority checks: base-first body force, flap side force (heading), body load height, aft flap interference.
