# Component aerodynamic model plan (flaps and flip)

Status: slices A (model), B (trim study, done: [aero_trim_study.md](aero_trim_study.md)) and C (dynamics) are implemented, and the sim, flight software and server parts of slice D (data path). What the implementation showed is in section 10. Covers the first fidelity level for build order items 17 and 19: strip crossflow on the body plus flat-plate flaps, valid for subsonic flight at any angle of attack. A later CFD correction (OpenFOAM) plugs in behind the same interface.

Out of scope: flip guidance, flap control allocation, the flight software's own aero model, CFD, compressibility, plume interaction, unsteady aerodynamics, slosh and header tanks.

## 1. First finding: pitch trim depends on the CG

A hand calculation for the belly flop (flow along body +x), using the parameters in section 4, nominal coefficients and no rotation. The vehicle trims in pitch only when the CG is at the center of pressure.

| Flaps | Center of pressure above base |
|---|---:|
| Aft fully extended, forward folded away | 20.6 m |
| Both fully extended | 22.8 m |
| Body only | 24.4 m |
| Forward fully extended, aft folded away | 26.7 m |

"Fully extended" is fold 0. "Folded away" means the pair carries no load, which the model gives at a fold of 90 deg (outside the actuator range). Reproduce with `aero_sweep sweep --case H20 --alpha 90 --fwd F --aft A`, using 0 or 90 for `F` and `A`: the center of pressure is `cg_m + my_nm / fx_n`. This is not the usable trim window. With both pairs limited to folds of 25 to 80 deg and set independently, the nominal window is **20.63 to 26.54 m** ([aero_trim_study.md](aero_trim_study.md), section 3).

So the CG must sit inside about 20.6 to 26.7 m, with margin at both ends for control.

| Mass case (150 t dry at 22 m) | CG | Result |
|---|---:|---|
| Current hop load, 450 t at 10 m | 13.0 m | Cannot trim |
| 20 t landing propellant at 10 m | 20.6 m | On the limit, no pitch-down margin left |
| 20 t at 45 m (stands in for a nose header tank; invented split) | 24.7 m | Trims, about 2 m forward margin |

Consequences:

- The flip scenario needs its own mass case. `dryCgHeight`, `initialPropellant` and `propellantCgHeight` are already parameters, so a fixed CG case works before item 8.
- The CG estimates matter as much as the aero coefficients. Item 8 (header tanks, moving CG) is likely needed for a credible flip.
- The window moves with the body coefficient: a larger one narrows it, a smaller one widens it. Slice B repeats this study across the dispersions before any dynamics integration.

These numbers rest on estimated geometry and coefficients. They say nothing about the real vehicle.

## 2. Interface

New files: `sim_vehicle/include/sim/vehicle/aero/{AeroParams,ComponentAero}.hpp` and `sim_vehicle/src/aero/ComponentAero.cpp`. The model is a pure function of its inputs: no bus, no state, no RNG, no allocation.

```cpp
namespace sim::vehicle::aero {

constexpr int kFlapCount = 4;   // 0 fwd L (+y), 1 fwd R, 2 aft L, 3 aft R
constexpr int kMaxStrips = 32;

struct AeroInput {
    Eigen::Vector3d airVelocity;  // CG velocity minus wind, body [m/s]
    Eigen::Vector3d angularRate;  // body [rad/s]
    double cgHeight;              // [m] above base, passed per call (ready for item 8)
    double density;               // [kg/m^3]
    double speedOfSound;          // [m/s]
    double flapAngle[kFlapCount]; // ACTUAL fold angle [rad]
    double flapRate[kFlapCount];  // ACTUAL [rad/s]
};

struct AeroOutput {
    Eigen::Vector3d force;              // body [N]
    Eigen::Vector3d moment;             // about the CG, body [N m]
    double hingeMoment[kFlapCount];     // [N m], positive pushes toward folding
    double angleOfAttack;               // [rad] 0 nose first, pi/2 belly first, pi tail first
    double aeroRoll;                    // [rad] atan2(u_y, u_x), 0 = belly into the flow
    double mach;
    double dynamicPressure;             // [Pa]
    bool outsideValidity;               // mach > machLimit
};

class AeroModel {
public:
    virtual ~AeroModel() = default;
    virtual void evaluate(const AeroInput& in, AeroOutput& out) const noexcept = 0;
};

class ComponentAero final : public AeroModel {
public:
    ComponentAero(const AeroParams& params, const AeroDispersions& dispersions);
    // evaluate() as above
};

}
```

`ComponentAero` builds its strip arrays (center height, diameter, area change; structure of arrays) in the constructor. A table model for CFD corrections later implements the same `AeroModel`, normally by wrapping `ComponentAero` and adding increments.

## 3. Equations

Notation: `u` is `airVelocity`, `w` is `angularRate`, `r_cg = (0, 0, cgHeight)`, `rho` is density. Points are measured from the base. Any term with a local speed below 1e-6 m/s is zero.

### 3.1 Body strips

For strip `k` with center height `z_k`, length `dz` and diameter `d_k`:

```
r_k = (0, 0, z_k) - r_cg
u_k = u + w x r_k                      local velocity relative to the air
c_k = (u_k.x, u_k.y, 0)                crossflow part
a_k = u_k.z                            axial part
```

**Viscous crossflow** (dominates the belly flop):

```
F_cross,k = -1/2 rho * Cdn_eff * d_k * dz * |c_k| * c_k
```

`Cdn_eff` is the product of the finite-length factor and the section drag coefficient. They are one parameter because we cannot separate them with the data we have.

**Slender-body (potential) term**, after Jorgensen's extension of Allen and Perkins ([NASA TR R-474](https://ntrs.nasa.gov/citations/19770026166); nose-first form checked against eq. 2.9 and 2.12):

Diameters are given at strip centers. An edge diameter is the mean of the two neighboring centers, the base edge takes the first strip's value and the tip edge is zero. Diameter must not increase toward the nose (the constructor rejects it), so the `dS_k` add up to the base area.

```
S(z)          = pi * d(z)^2 / 4
dS_k          = S(lower edge) - S(upper edge)          nonzero on the nose only
cosAlpha_k    = a_k / |u_k|
cosHalfAlpha  = sqrt((1 + cosAlpha_k) / 2)
g_k           = smoothstep(0, noseGate, cosAlpha_k)
F_slender,k   = -rho * max(a_k, 0) * cosHalfAlpha * g_k * dS_k * c_k
```

Summed over a uniform flow this gives `C_N = sin(2 alpha) cos(alpha/2)` on the base area. The model applies it to nose-first flow only. The gate keeps the force and its slope continuous at 90 degrees. The gate is our numerical addition, not part of the reference. It also reduces the term from about 80 to 90 degrees.

**Known difference from the reference, base-first flow.** TR R-474 does not drop the term there. Eq. 2.12 (and Fig. 11) give, for 0 to 180 degrees, `C_N = (A_b/A_r) sin(2 a') cos(a'/2) + viscous term`, with `a' = alpha` below 90 degrees and `180 deg - alpha` above. Eq. 2.14 puts the base-first potential force at `V_body/A_b` from the nose apex (`V_body` is the body volume), about 5 m above the base for this geometry. The report gives only these totals for base-first flow, not a distribution along the body, and its distributed eq. 2.9 taken with the unmirrored alpha has the opposite sign above 90 degrees. There is no unambiguous strip form, so the model keeps the term at zero. This is a modelling choice that the reference does not support. It is not small: tail first at 10 degrees off the axis, the omitted total is larger than the modelled body normal force. The report's comparisons with data up to 180 degrees are at Mach 2.9 only. Settle this (a lumped base-first force, or CFD) before relying on `Component` for tail-first flight.

### 3.2 Axial force

Applied on the centerline, so it gives no moment. `V = |u|`.

```
s   = smoothstep(-axialBlend, +axialBlend, u.z / V)
C_A = C_A_base + (C_A_nose - C_A_base) * s
F_axial = (0, 0, -1/2 rho * C_A * A_base * |u.z| * u.z)
```

### 3.3 Flaps

Each flap folds about a hinge **parallel to body z** (simplification: the forward hinges on a tapering nose are probably inclined). `side = +1` for L (+y) and `-1` for R. Fold angle `delta = 0` means fully extended, in the body y-z plane. Increasing `delta` folds toward the leeward side (-x).

```
s_hat = (-sin delta, side * cos delta, 0)      hinge to outboard edge
n_hat = ( cos delta, side * sin delta, 0)      plate normal, +x at delta = 0
p     = hinge + arm * s_hat                    load point (hinge.z = load point height)
u_f   = u + w x (p - r_cg) - arm * deltaDot * n_hat
```

The last term follows from `d(s_hat)/d(delta) = -n_hat`.

```
q_n = u_f . n_hat                              normal component
t   = |u_f - q_n n_hat|                        in-plane speed
t_s = sqrt(t^2 + (eps |u_f|)^2) - eps |u_f|    smoothed, eps = 0.05
F_i = -1/2 rho * A * kappa * (C_Np * |q_n| * q_n + K_p * t_s * q_n) * n_hat
```

With incidence `sigma` to the plate this is about `C_N = K_p sin(sigma) |cos(sigma)| + C_Np sin(sigma) |sin(sigma)|`: a linear slope at small incidence (needed tail first, where the flaps are nearly edge-on) and bluff-plate drag at 90 degrees. `K_p` starts at the slender-wing value `pi * AR / 2`. Using the total in-plane speed, whatever its direction, is a simplification.

`kappa` is one interference factor each for the forward and aft pair. It stands for body-flap interference and is the least known number in the model. The model has no wake shielding and no forward-to-aft interference.

### 3.4 Totals and hinge moments

```
force  = sum(F_cross,k + F_slender,k) + F_axial + sum(F_i)
moment = sum(r_k x (F_cross,k + F_slender,k)) + sum((p_i - r_cg) x F_i)
H_i    = -arm * (F_i . n_hat)
```

`H_i` is the generalized force on `delta` (virtual work), so flow on the windward face gives a positive value. Flap weight, flap inertia and their reaction on the body are neglected and labelled as such.

### 3.5 What the model predicts for control

Belly flop signs, used as tests:

| Input | Effect |
|---|---|
| Extend the aft pair | +M_y, nose toward the flow (nose down) |
| Extend the forward pair | -M_y (nose up) |
| Extend the L pair, fold the R pair | +M_z (roll about the long axis) |
| Differential on diagonals (fwd L with aft R against fwd R with aft L) | M_y cancels to first order, and so does M_z if the fore and aft amounts are sized for it. What remains is side force acting on M_x |

**Control risk:** M_x (heading in the belly flop) comes from flap side forces, which scale with `side * cos^2(delta) * sin(delta)`. That peaks near `delta = 35 deg`, so its sensitivity changes sign there. Moving the load point also changes the lever arms. Map yaw authority in slice B and do not assume it is usable. This could be a property of the simple model rather than of a real vehicle, so make it an early CFD check.

## 4. Parameters

All live in `AeroParams.hpp` with a source comment. "Mesh" means measured by projecting the third-party model `web/assets/models/ship.glb` (CC-BY, Clarence365) onto the body y-z plane. It is not SpaceX data.

### Geometry

| Name | Default | Source |
|---|---|---|
| Strip count | 26 (2 m each) | numerical choice |
| Diameter, 0 to 38 m | 9.0 m | public diameter. The mesh is about 9.9 m wide below 14 m (fairings), ignored |
| Nose diameters at 39, 41, 43, 45, 47, 49, 51 m | 9.0, 8.82, 8.7, 7.55, 6.38, 4.91, 2.22 m | mesh, rounded and capped at 9 |
| Base area | pi * 4.5^2 | derived |
| Aft flap area, each | 31.7 m^2 | mesh projected |
| Aft hinge (x, abs y), load height | (0, 4.86) m, 5.2 m | mesh pivot (x rounded from -0.17) and centroid |
| Aft arm | 1.5 m | mesh centroid minus hinge |
| Forward flap area, each | 16.5 m^2 | estimate: mesh projected onto the flap plate plane at its mid fold of about 35 deg (34.6 and 35.1 measured two ways); about 16.7 allowing for the 9 deg nose lean |
| Forward hinge (x, abs y), load height | (-1.16, 3.55) m, 44.35 m | mesh pivot and centroid |
| Forward arm | 1.71 m | estimate, same plate plane projection |

An earlier forward estimate (17 m^2, 1.66 m) assumed a rest fold of about 29 deg. Dividing the y-z silhouette (14.8 m^2) by the cosine of the true fold is not a valid replacement: plate thickness inflates the silhouette, so it overcorrects (17.98 m^2 at 34.6 deg). The same plate plane projection on the aft flap gives 32.1 m^2 and 1.49 m, close to the 31.7 m^2 and 1.5 m in the table, which are kept.

### Coefficients

| Name | Default | Dispersion range (estimate) |
|---|---:|---|
| `Cdn_eff` | 0.7 (current value) | 0.4 to 1.0 |
| `C_A_nose`, `C_A_base` | 0.8, 0.8 (current value) | 0.4 to 1.0, 0.6 to 1.3 |
| `axialBlend` | 0.2 | fixed |
| `noseGate` | 0.17 | fixed |
| `C_Np` | 1.2 | 0.9 to 1.6 |
| `K_p` aft, forward | 1.0, 1.0 (aft AR about 0.65; forward value assumed equal) | 0.5 to 1.5 |
| `kappa` forward, aft | 1.0, 1.0 | 0.7 to 1.5, independent |
| `machLimit` | 0.5 | validity flag only |

`AeroDispersions` holds multipliers on these (flap factors per flap, so asymmetry can be tested) and a body load height shift in meters (-1.5 to +1.5) applied to the strip forces. The default is nominal. Monte Carlo draws use `sim::Rng` seeded with `deriveSeed(masterSeed, "aero")`, once at scenario build, outside the model.

The ranges are engineering guesses chosen to be wide. Tighten them only with data.

With 170 t and flaps about half exposed, belly-first terminal velocity at sea level comes out near 86 m/s (Mach 0.25).

### Actuators (slice C)

| Name | Default (all estimates) |
|---|---:|
| Fold angle limits | 0 to 85 deg |
| Rate limit | 20 deg/s |
| Time constant | 0.1 s |
| Fold angle when nothing commands the flaps | 45 deg |

Real flaps are electric with a torque limit. Slice C records hinge moments only. Torque-limited stall and power draw stay in items 19 and 27. Flip results are optimistic until then.

## 5. Integration into the simulation

- **Selection:** `HopperParams::aeroModel` is `SimpleDrag` (default) or `Component`. The existing drag expressions stay untouched in their branch, so the hop stays bit-identical. Making `Component` the default is a later, separate change, because new wind loads will move guidance and catch tuning (the default scenario has a 100 m/s gust).
- **State:** add `flapAngle` and `flapRate` to the model inputs, with `flapAngle` as a four-element fixed vector in `HopperState` and `flapDot` in `HopperDeriv`. Update `operator+`, `operator*` and `addScaled`. Inside `derivatives()`, compute the actuator rate first (same `firstOrderRate` as the gimbals) and pass it as `flapRate`. Clamp angles to their limits after the RK4 step.
- **Aero call:** inside `derivatives()`, so it is evaluated four times per step with the RK4 substate. The cost is about 30 small loop passes per call.
- **Output:** `prepare()` already evaluates `derivatives(x_, command_)`. Keep that call's `AeroOutput` (hinge moments, alpha, Mach) for sensors and logging. The RK4 substages must not overwrite it.
- **Command:** add `flapsCommanded` and `flapAngle[4]` to `ActuatorCommandMsg`. While `flapsCommanded` is false the flaps hold the default angle, so the current flight software needs no change.
- **Unchanged:** ground contact, hold constraint (flap actuators keep integrating), wind (one sample for the whole vehicle, with no gradient along it).

## 6. Slices

Each slice ends with all tests passing and its own commit.

**Before starting:** commit or set aside the uncommitted work now in the tree, so the aero changes can be reviewed alone. Save a `sim_cli --fast --seed 1 --log` CSV as the baseline. `build/` is currently configured as Debug.

| Slice | Content | Done when |
|---|---|---|
| A. Model | `AeroParams`, `ComponentAero`, `tests/test_aero.cpp`. Not wired into the dynamics | Tests in section 7.1 pass. No flight change |
| B. Trim study (**done**: [aero_trim_study.md](aero_trim_study.md); gate passed with conditions) | `aero_sweep/` app (links `sim_vehicle`): CSV of forces, moments and hinge moments over alpha, roll and flap angles. A trim and authority report across the mass cases and dispersions | **Decision gate:** a mass case and flap range with pitch trim and margin in both directions, and a written view of yaw authority |
| C. Dynamics | Actuators, command, model switch, CSV log columns, a drop-test scenario with fixed or scripted flaps starting in the belly flop at altitude | Tests in 7.2 pass. Existing CSV columns match the baseline exactly |
| D. Data path | Flap position sensor (item 33), `fsw::Hal` flap command and feedback, `flap_status` packet in the dictionary, truth stream v4, flaps drawn in the outside view | Protocol docs, generated files, C++ and web tests updated |

Slice D is only needed once flight software flies the flaps or someone needs to watch them. Flip guidance can be planned after B and developed after C and D.

Notes for slice D:

- Decided and implemented: truth stream v4 appends four `f64` actual flap angles (296 to 328 bytes). The record-based redesign of [launch_rendering_plan.md](launch_rendering_plan.md) is v5. The flap angles are downlinked in the `flap_status` packet (APID 305, 10 Hz).
- That plan expects each hinge on node-local +X. The four flap nodes in the current `ship.glb` have no rotation, so the exporter must orient them or the rig must name each axis. The mesh rest pose also needs its offset from `delta = 0` (the forward pair is already partly folded).
- A new packet changes the downlink schedule. Check whether the golden in `tests/test_telemetry.cpp` moves, and update it only if the wire bytes are meant to change.

## 7. Tests

Physics, interfaces and determinism only, as `tests/CLAUDE.md` requires. Trim margins and flip behavior belong to the sweep tool and sim runs.

### 7.1 `tests/test_aero.cpp` (slice A)

Cases that isolate one term set the other coefficients to zero.

| Test | Setup | Expectation |
|---|---|---|
| `aero_zero_flow_gives_zero` | all velocities zero | all outputs finite and zero |
| `aero_cylinder_crossflow` | uniform 9 m x 52 m cylinder, `Cdn_eff` 0.7, rho 1.225, u = (50, 0, 0), CG at 26 m | Fx = -501.6 kN (0.1%), no other force, no moment |
| `aero_crossflow_moment_arm` | same, CG at 20 m | M_y = Fx * 6 m |
| `aero_rotation_damping` | cylinder, CG at 26 m, u = 0, w = (0, q, 0) | M_y = -rho Cdn d q abs(q) L^4 / 64 (1%), zero net force; also opposes -q |
| `aero_slender_term_total` | nose profile, crossflow and axial off, nose-first alpha of 20 and 45 deg | normal force = q_dyn * A_base * sin(2a) cos(a/2) |
| `aero_slender_term_off_base_first` | alpha of 90, 120, 180 deg | zero |
| `aero_axial_ends` | u = (0, 0, +V) and (0, 0, -V) | opposes motion with `C_A_nose` and `C_A_base` |
| `aero_flap_normal_flow` | one flap, delta 0, u along +x | F = -1/2 rho A kappa C_Np V^2 along x |
| `aero_flap_folded` | delta 0, 30, 60 deg, u along +x, `K_p` 0 | magnitude scales with cos^2(delta), direction -n_hat |
| `aero_flap_small_incidence` | `C_Np` 0, eps 0, sigma 5 deg | magnitude = 1/2 rho V^2 A K_p sin cos |
| `aero_hinge_moment_virtual_work` | arbitrary u, w, delta | H equals the finite-difference work of F through dp/d(delta) with F held fixed; positive for windward flow |
| `aero_flap_motion_adds_load` | u = w = 0, deltaDot nonzero | force opposes the plate's motion |
| `aero_control_signs` | belly flop, each of the first three rows of the table in 3.5 | moment signs as listed |
| `aero_mirror_symmetry` | arbitrary state; mirror in y (negate u.y, w.x, w.z; swap L and R) | F_y, M_x, M_z negate; others equal; hinge moments swap |
| `aero_density_and_speed_scaling` | scale rho by 2; scale u and w by 2 with zero flap rate | loads x2 and x4 |
| `aero_dissipative` | seeded random states, zero flap rate | force . u + moment . w <= 0 |
| `aero_continuity` | sweep alpha 0 to 180 deg and roll 0 to 360 deg in 0.1 deg steps | no jumps, including at alpha 90 and zero crossflow |
| `aero_validity_flag` | Mach 0.49 and 0.51 | flag changes |
| `aero_dispersions_apply` | each multiplier alone | only its own term changes |

`aero_dissipative` holds because every term opposes the local velocity at its load point. A future correction table must be checked against it separately.

No-allocation is checked in review: fixed arrays only, with `evaluate` declared `noexcept`.

### 7.2 `tests/test_aero_dynamics.cpp` (slice C)

| Test | Expectation |
|---|---|
| `flap_actuator_rate_and_limits` | rate and angle limits hold; settles on the command |
| `flaps_hold_default_when_uncommanded` | stays at the default angle |
| `simple_drag_ignores_flaps` | with `SimpleDrag`, flap commands do not change the vehicle trajectory bit for bit |
| `component_drop_reaches_force_balance` | engines off, still air, rotation held by a constructed trimmed case (symmetric flaps, CG set to the computed center of pressure): speed approaches the value solved from `abs(force) = m g` |
| `component_aero_deterministic` | same seed and commands give identical final state |
| `component_wind_relative` | vehicle moving with a uniform wind and not rotating sees zero aero force |

The existing determinism tests and the telemetry golden must pass unchanged. The baseline CSV comparison is a manual before-and-after check on one machine, not a committed test, because float output differs across compilers.

## 8. Docs to update when slices land

`docs/build_order.md` (items 17, 19, and 33 for slice D), `sim_vehicle/CLAUDE.md`, the "Not modeled yet" comment in `HopperParams.hpp`, `docs/vehicle_reference.md` (flap geometry as estimates, with the mesh attribution), and the protocol docs in slice D. Replace the drag placeholder comments with `TODO(phase 3, item 17)` for compressibility and CFD corrections.

## 9. Limits to state in the code

Subsonic only. Quasi-steady, so no wake history or dynamic stall during the flip. No plume interaction, which affects the flip once the engines relight. No wake shielding or forward-to-aft interference. Constant coefficients with no Reynolds number or roughness dependence. Rigid flaps on hinges parallel to the body axis. A passing test means the equations are implemented as written, not that they match a real vehicle.

## 10. Implementation findings

Properties of this model with its estimated geometry and coefficients. They say nothing about the real vehicle. Unless noted: nominal coefficients, the "header" mass case (CG 24.7 m), still air, flaps held open loop.

- **Flap load against fold angle.** In the belly flop the flap force component along the flow (body x, the part that makes the pitch moment) does not peak fully extended. It peaks near 14 deg of fold (about 7% above the value at 0 deg), because the in-plane `K_p` term grows faster than the normal-flow term falls. The full normal force, and so the hinge moment, peaks near 20 deg. Below the peak, extending a flap further reduces its pitch authority, so the sensitivity changes sign there.
- **Roll at small folds.** In a drop test released at 5000 m with 2 deg of aerodynamic roll (`sim_cli --scenario drop --fast --altitude 5000 --aero-roll 2 --flaps F`), equal folds of 0 deg let the roll grow to about 59 deg; folds of 5 to 12 deg let it grow to about 10 to 20 deg; at 15 deg it stayed under 5 deg. The figure at fold 0 depends strongly on the release altitude, because the divergence has more time to grow: about 16 deg from the default 3000 m and 87 deg from 10 km. Treat folds below about 10 deg as roll unstable in the drop.
- **Pitch trim is not at 90 deg.** With all four flaps at the same fold, the static pitch trim moves from alpha 66 deg (fold 0) to 85 deg (fold 85); it never reaches 90. An earlier implementation note gave 64 to 86 deg; that range was not reproduced for the nominal header case. With the "landing" mass case (CG 20.6 m) equal folds have no belly-first trim, only a tail-first one near 169 to 179.5 deg (up to fold 76) or none (from fold 77). These are static roots of the pitch moment from `aero_sweep sweep --case H20` (header) and `--case A20` (landing CG) over alpha.
- **Base-first potential term omitted** (section 3.1), so tail-first results are the least trustworthy.
- **Dispersions can remove the trim.** `sim_cli --scenario drop --fast --flaps 45 --aero-dispersions --seed 1` (3000 m) leaves the belly flop and ends nearly tail first (alpha about 175 deg). Seeds 2 and 3 stayed in the belly flop.
