// The 10 km flight (FlightProfile::Flight10k) inside HopFlightComputer: wires the fsw/ship modules,
// runs the mode sequence Prelaunch, Ignition, Ascent, AscentPitchover, Coast, Glide, Flip,
// LandingBurn and then hands over to the existing catch Descent. Nothing here runs for the Hop.
//
// Per 100 Hz cycle, in this order (docs/flight10k_plan.md section 3 and the module headers):
//   NavComposer, MassEstimator, AirDataEstimator, mode logic with the guidance of the mode, the
//   attitude controller of the mode (Belly unpowered, Powered with engines), RcsAllocator exactly once.
// The existing catch guidance (catchGeometry, catchVertical, ...) reads the legacy estimators and the
// legacy attitude array, so the navigation solution is mirrored into them every cycle.
#include <algorithm>
#include <cmath>

#include "ShipModules.hpp"
#include "fsw/ship/AirData.hpp"
#include "fsw/ship/AscentGuidance.hpp"
#include "fsw/ship/BellyAttitudeController.hpp"
#include "fsw/ship/FlipGuidance.hpp"
#include "fsw/ship/GlideGuidance.hpp"
#include "fsw/ship/LandingBurnGuidance.hpp"
#include "fsw/ship/NavComposer.hpp"
#include "fsw/ship/PoweredAttitudeController.hpp"
#include "fsw/ship/RcsAllocator.hpp"

namespace fsw {

namespace {

// ISA pressure [Pa] at a height [m], troposphere formula, held outside 0 to 11 km. Standard atmosphere
// knowledge, not the simulator's weather.
double standardPressure(double height) {
    const double h = std::clamp(height, 0.0, 11000.0);
    return 101325.0 * std::pow(1.0 - 2.25577e-5 * h, 5.25588);
}

}  // namespace

HopFlightComputer::~HopFlightComputer() = default;

void HopFlightComputer::initializeShip() {
    ship_ = std::make_unique<ShipModules>(config_);
    ShipModules& sm = *ship_;
    sm.mass.reset(config_.ship.mass.initialPropellant);
    propellantEstimate_ = config_.ship.mass.initialPropellant;
    shipStatus_.active = true;
    if (config_.shipStart.active) {
        const ShipStart& s = config_.shipStart;
        sm.nav.reset(ship::Quat{s.attitude[0], s.attitude[1], s.attitude[2], s.attitude[3]},
                     ship::Vec3{s.gyroBias[0], s.gyroBias[1], s.gyroBias[2]});
        sm.mass.reset(s.propellant);
        propellantEstimate_ = s.propellant;
        mode_ = static_cast<HopMode>(s.mode);
        if (mode_ == HopMode::LandingBurn || mode_ == HopMode::Flip) {
            activeEngines_ = ship::engineCountInMask(ship::kLandingEnginePair);
            enginesOn_ = true;
            // The pair is already running at the start (the plant hook): keep commanding it until navigation is valid.
            for (int i = 0; i < kSeaLevelEngineCount; ++i) {
                command_.engines[i].on = ship::engineInMask(ship::kLandingEnginePair, i);
                command_.engines[i].throttle = 0.5;
            }
            command_.flapsCommanded = true;
        }
    }
}

double HopFlightComputer::shipMass() const { return ship_->massEstimate.mass; }

void HopFlightComputer::tickShip(double t, double dt) {
    ShipModules& sm = *ship_;
    const ImuSample imu = hal_.readImu();
    const AltimeterSample alt = hal_.readAltimeter();
    const GnssSample gnss = hal_.readGnss();
    sm.rcsFeedback = hal_.readRcsFeedback();
    lastImu_ = imu;
    lastAltimeter_ = alt;
    if (alt.valid && alt.stamp > lastAltimeterStamp_) {
        lastAltimeterStamp_ = alt.stamp;
        lastAltimeterAcceptTime_ = t;
    }
    if (gnss.valid && gnss.stamp > lastGnssStamp_) {
        lastGnssStamp_ = gnss.stamp;
        lastGnssAcceptTime_ = t;
        lastGnss_ = gnss;
        gnssNew_ = true;
        gnssFixType_ = static_cast<int>(gnss.fixType);
        ++gnssFixCount_;
    }
    shipNavigation(t, dt, imu, alt, gnss);
    updatePinOffset(dt);
    shipModeLogic(t, dt);
    shipActuate(t, dt);
}

void HopFlightComputer::shipNavigation(double t, double dt, const ImuSample& imu, const AltimeterSample& alt,
                                       const GnssSample& gnss) {
    ShipModules& sm = *ship_;
    ship::NavComposer::Input in;
    in.time = t;
    in.imu = imu;
    in.gnss = gnss;
    in.altimeter = alt;
    in.padAlignment = mode_ == HopMode::Prelaunch;
    in.stationary = mode_ == HopMode::Prelaunch || mode_ == HopMode::Landed || mode_ == HopMode::Caught;
    in.levellingAllowed = mode_ != HopMode::Flip;
    sm.navState = sm.nav.update(in);
    const ship::NavState& nav = sm.navState;

    sm.mass.update(dt, engineFeedback_, command_, sm.rcsFeedback);
    sm.massEstimate = sm.mass.estimate();
    propellantEstimate_ = sm.massEstimate.propellant;

    sm.enginesRunning = false;
    for (int i = 0; i < kSeaLevelEngineCount; ++i) {
        sm.enginesRunning = sm.enginesRunning || (engineFeedback_.valid[i] && engineFeedback_.state[i] == EngineState::Running);
    }
    sm.airData = sm.air.update(nav, sm.massEstimate, sm.enginesRunning, dt);
    sm.ambient = standardPressure(nav.baseAltitude);

    // Mirror into the legacy estimators and attitude that the catch guidance reads.
    attitude_[0] = nav.attitude.w;
    attitude_[1] = nav.attitude.x;
    attitude_[2] = nav.attitude.y;
    attitude_[3] = nav.attitude.z;
    angularRateBody_[0] = nav.bodyRate.x;
    angularRateBody_[1] = nav.bodyRate.y;
    angularRateBody_[2] = nav.bodyRate.z;
    if (nav.valid) {
        estimator_.reset(nav.baseAltitude, nav.velocity.z);
        horizontal_.overrideState(nav.position.x, nav.position.y, nav.velocity.x, nav.velocity.y,
                                  nav.positionSigma.x, nav.velocitySigma.x);
    }

    ShipFlightStatus& st = shipStatus_;
    st.active = true;
    st.mass = sm.massEstimate.mass;
    st.cgHeight = sm.massEstimate.cgHeight;
    st.propellant = sm.massEstimate.propellant;
    st.rcsGasVented = sm.massEstimate.rcsGasVented;
    st.dynamicPressure = sm.airData.dynamicPressure;
    st.alpha = sm.airData.angleOfAttack;
    st.navPosition[0] = nav.position.x;
    st.navPosition[1] = nav.position.y;
    st.navPosition[2] = nav.position.z;
    st.navVelocity[0] = nav.velocity.x;
    st.navVelocity[1] = nav.velocity.y;
    st.navVelocity[2] = nav.velocity.z;
    st.navAttitude[0] = nav.attitude.w;
    st.navAttitude[1] = nav.attitude.x;
    st.navAttitude[2] = nav.attitude.y;
    st.navAttitude[3] = nav.attitude.z;
    st.navBaseAltitude = nav.baseAltitude;
    st.headingSigma = sm.nav.headingSigma();
}

void HopFlightComputer::shipModeLogic(double t, double dt) {
    ShipModules& sm = *ship_;
    const ship::NavState& nav = sm.navState;
    ShipFlightStatus& st = shipStatus_;
    sm.guidance = ship::GuidanceCommand{};
    sm.poweredPhase = false;
    sm.bellyPhase = false;
    sm.catchPhase = false;
    // A start hook begins in flight: until the filters have their first fixes there is no solution to fly on.
    sm.holdCommand = !nav.valid && mode_ != HopMode::Prelaunch && mode_ != HopMode::Ignition &&
                     mode_ != HopMode::Ascent && mode_ != HopMode::AscentPitchover && config_.shipStart.active &&
                     t < 5.0;
    if (sm.holdCommand) {
        return;
    }

    auto enter = [&](HopMode next) {
        mode_ = next;
        modeStartTime_ = t;
    };
    auto abortToPad = [&](CatchAbortReason reason) {
        st.abortKind = 2;
        abortCatch(reason, t);
        activeEngines_ = ship::engineCountInMask(ship::kLandingEnginePair);
    };

    switch (mode_) {
        case HopMode::Prelaunch:
            enginesOn_ = false;
            throttle_ = 0.0;
            if (t >= config_.ignitionTime && nav.valid && nav.gnssFix == GnssFixType::RtkFixed && nav.gnssAge >= 0.0 &&
                nav.gnssAge < 1.0) {
                horizontalTarget_[0] = nav.position.x;
                horizontalTarget_[1] = nav.position.y;
                enter(HopMode::Ignition);
            }
            break;

        case HopMode::Ignition:
        case HopMode::Ascent:
        case HopMode::AscentPitchover: {
            ship::AscentGuidance::Input in;
            in.nav = nav;
            in.mass = sm.massEstimate;
            in.engines = engineFeedback_;
            in.ambientPressure = sm.ambient;
            in.dt = dt;
            const ship::AscentGuidance::Output out = sm.ascent.update(in);
            sm.guidance = out.command;
            sm.poweredPhase = true;
            enginesOn_ = true;
            if (mode_ == HopMode::Ignition && nav.baseAltitude > config_.liftoffAltitude) {
                enter(HopMode::Ascent);
            }
            if (mode_ == HopMode::Ascent && out.phase == ship::AscentGuidance::Phase::Pitchover) {
                enter(HopMode::AscentPitchover);
            }
            if ((mode_ == HopMode::Ascent || mode_ == HopMode::AscentPitchover) &&
                out.phase == ship::AscentGuidance::Phase::Meco) {
                sm.glide.reset();
                sm.belly.reset();
                enginesOn_ = false;
                enter(HopMode::Coast);
            }
            break;
        }

        case HopMode::Coast:
        case HopMode::Glide: {
            enginesOn_ = false;
            throttle_ = 0.0;
            ship::GlideGuidance::Input in;
            in.nav = nav;
            in.mass = sm.massEstimate;
            in.air = sm.airData;
            in.flip = sm.flip.predict(nav, sm.massEstimate);
            in.attitudeError = sm.attitudeErrorPrev;
            in.dt = dt;
            const ship::GlideGuidance::Output out = sm.glide.update(in);
            sm.guidance = out.command;
            sm.bellyPhase = true;
            st.glideThetaCmd = out.status.theta;
            st.glideHeadingCmd = out.status.heading;
            st.glideCaptured = out.status.captured;
            st.alphaLimited = out.status.alphaLimited;
            if (mode_ == HopMode::Coast && out.status.captured) {
                enter(HopMode::Glide);
            }
            if (mode_ == HopMode::Glide) {
                const ship::FlipGuidance::GoNoGo trigger = sm.flip.checkTrigger(nav, sm.massEstimate, engineFeedback_);
                if (trigger.triggered) {
                    st.flipGo = trigger.go();
                    st.flipGoFlags = (trigger.rtkOk ? 1 : 0) | (trigger.propellantOk ? 2 : 0) |
                                     (trigger.positionOk ? 4 : 0) | (trigger.enginesOk ? 8 : 0);
                    st.flipTriggerAltitude = nav.baseAltitude;
                    st.flipStartTime = t;
                    if (!trigger.go()) {
                        // No go: there is no safe alternative to turning upright, so the flip is flown and the
                        // run records the no-go (the landing gate then decides between catch and pad).
                        st.abortKind = 1;
                    }
                    sm.flip.start(nav);
                    sm.belly.reset();
                    enginesOn_ = true;
                    enter(HopMode::Flip);
                }
            }
            break;
        }

        case HopMode::Flip: {
            ship::FlipGuidance::Input in;
            in.nav = nav;
            in.mass = sm.massEstimate;
            in.engines = engineFeedback_;
            in.ambientPressure = sm.ambient;
            in.dt = dt;
            const ship::FlipGuidance::Output out = sm.flip.update(in);
            sm.guidance = out.command;
            sm.poweredPhase = true;
            enginesOn_ = true;
            if (out.complete) {
                st.flipEndTime = t;
                enter(HopMode::LandingBurn);
            }
            break;
        }

        case HopMode::LandingBurn: {
            ship::LandingBurnGuidance::Input in;
            in.nav = nav;
            in.mass = sm.massEstimate;
            in.engines = engineFeedback_;
            in.ambientPressure = sm.ambient;
            in.dt = dt;
            const ship::LandingBurnGuidance::Output out = sm.landing.update(in);
            sm.guidance = out.command;
            sm.poweredPhase = true;
            enginesOn_ = true;
            if (out.atGate) {
                st.gateTime = t;
                st.gatePassed = out.gatePassed;
                st.gateSink = -nav.velocity.z;
                st.gateHSpeed = std::hypot(nav.velocity.x, nav.velocity.y);
                st.gateError = out.horizontalError;
                st.gateTilt = ship::tiltAngle(nav.attitude);
                if (out.gatePassed) {
                    // Hand over to the existing catch Descent (its estimators are mirrored from the navigation).
                    activeEngines_ = ship::engineCountInMask(ship::kLandingEnginePair);
                    translating_ = true;
                    horizontalTarget_[0] = stagingPoint_[0];
                    horizontalTarget_[1] = stagingPoint_[1];
                    velocityPid_.reset();
                    touchdownTimer_ = 0.0;
                    enter(HopMode::Descent);
                    updateModeLogic(t, dt);
                    sm.catchPhase = true;
                    sm.poweredPhase = false;
                } else {
                    abortToPad(CatchAbortReason::Corridor);
                    sm.catchPhase = true;
                    sm.poweredPhase = false;
                }
            }
            break;
        }

        case HopMode::Descent:
        case HopMode::FinalDescent:
        case HopMode::Landed:
        case HopMode::CatchApproach:
        case HopMode::CatchHold:
        case HopMode::CatchFinal:
        case HopMode::Caught:
            updateModeLogic(t, dt);
            sm.catchPhase = true;
            break;
    }
}

// Horizontal guidance of the legacy catch flight: the same law as updateTvc (acceleration command from the
// position and velocity loops, tilt that makes it), copied here so the Hop code is not touched. The result is
// the attitude target.
void HopFlightComputer::shipCatchCommand(double dt) {
    ShipModules& sm = *ship_;
    double desiredAccel[2] = {0.0, 0.0};
    if (mode_ != HopMode::Ignition && horizontal_.initialized()) {
        const double err[2] = {horizontalTarget_[0] - (horizontal_.east() + pinOffset_[0]),
                               horizontalTarget_[1] - (horizontal_.north() + pinOffset_[1])};
        const double distance = std::hypot(err[0], err[1]);
        const bool catchFlight = landingMode_ == LandingMode::Catch;
        const double accelLimit = catchFlight ? config_.catchConfig.maxHorizontalAccel : config_.maxHorizontalAccel;
        const double speedLimit = std::min(horizontalSpeedCap_, std::sqrt(accelLimit * distance));
        const double positionKp = catchFlight ? config_.catchConfig.horizontalPositionKp : config_.horizontalPositionKp;
        const double velocityKp = catchFlight ? config_.catchConfig.horizontalVelocityKp : config_.horizontalVelocityKp;
        const double velocityKi = catchFlight ? config_.catchConfig.horizontalVelocityKi : config_.horizontalVelocityKi;
        double velocitySetpoint[2] = {positionKp * err[0], positionKp * err[1]};
        const double setpointSpeed = std::hypot(velocitySetpoint[0], velocitySetpoint[1]);
        if (setpointSpeed > speedLimit && setpointSpeed > 1e-9) {
            velocitySetpoint[0] *= speedLimit / setpointSpeed;
            velocitySetpoint[1] *= speedLimit / setpointSpeed;
        }
        const double velocityError[2] = {velocitySetpoint[0] - horizontal_.velocityEast(),
                                         velocitySetpoint[1] - horizontal_.velocityNorth()};
        const bool integrate = !catchFlight || std::hypot(velocityError[0], velocityError[1]) <
                                                   config_.catchConfig.trimEnableSpeedError;
        for (int i = 0; i < 2; ++i) {
            if (integrate) {
                horizontalTrim_[i] = std::clamp(horizontalTrim_[i] + velocityKi * velocityError[i] * dt,
                                                -config_.maxHorizontalTrim, config_.maxHorizontalTrim);
            }
            desiredAccel[i] = velocityKp * velocityError[i] + horizontalTrim_[i];
        }
        const double accel = std::hypot(desiredAccel[0], desiredAccel[1]);
        if (accel > accelLimit) {
            desiredAccel[0] *= accelLimit / accel;
            desiredAccel[1] *= accelLimit / accel;
        }
    }
    accelCommand_[0] = desiredAccel[0];
    accelCommand_[1] = desiredAccel[1];

    const double desiredPitch = -std::atan2(desiredAccel[1], config_.gravity);
    const double desiredYaw = std::atan2(desiredAccel[0], config_.gravity);
    const ship::Quat qPitch{std::cos(desiredPitch * 0.5), std::sin(desiredPitch * 0.5), 0.0, 0.0};
    const ship::Quat qYaw{std::cos(desiredYaw * 0.5), 0.0, std::sin(desiredYaw * 0.5), 0.0};

    ship::GuidanceCommand g;
    g.valid = true;
    g.attitude = ship::normalized(qYaw * qPitch);
    g.engineMask = ship::kLandingEnginePair;
    g.rcsEnabled = true;
    g.flapPresetActive = true;
    for (double& angle : g.flapPreset) {
        angle = 58.0 * ship::kDeg;
    }
    // Total thrust from the common throttle of the legacy vertical loop.
    const ship::ShipEngineConfig& e = sm.cfg.engines;
    const double perEngine = std::max(0.0, throttle_ * e.vacuumThrust - sm.ambient * e.nozzleExitArea);
    g.totalThrust = ship::engineCountInMask(g.engineMask) * perEngine;
    sm.guidance = g;
}

void HopFlightComputer::shipActuate(double t, double dt) {
    ShipModules& sm = *ship_;
    ShipFlightStatus& st = shipStatus_;
    const ship::NavState& nav = sm.navState;
    (void)t;
    if (sm.holdCommand) {
        return;  // no navigation yet after a start hook: the previous command stands
    }

    for (int i = 0; i < kEngineCount; ++i) {
        command_.engines[i] = EngineCommand{};
    }
    for (GimbalCommand& g : command_.gimbals) {
        g = GimbalCommand{};
    }
    attitudeError_[0] = attitudeError_[1] = attitudeError_[2] = 0.0;

    ship::RcsRequest rcsRequest;
    rcsRequest.cgHeight = sm.massEstimate.cgHeight;
    rcsRequest.feedback = sm.rcsFeedback;
    for (int i = 0; i < kRcsThrusterCapacity; ++i) {
        // Unhealthy: no valid valve switch once the feedback exists (placeholder FDIR).
        rcsRequest.unhealthy[i] = sm.rcsFeedback.stamp > 0.0 && i < kRcsThrusterCount && !sm.rcsFeedback.thrusterValid[i];
    }

    const bool prelaunch = mode_ == HopMode::Prelaunch;
    command_.flapsCommanded = !prelaunch;
    const ship::ShipFlapConfig& fc = sm.cfg.flaps;
    const double trim[kFlapCount] = {fc.trimForward, fc.trimForward, fc.trimAft, fc.trimAft};
    for (int i = 0; i < kFlapCount; ++i) {
        command_.flapAngle[i] = trim[i];
    }

    if (sm.catchPhase && mode_ != HopMode::Landed && mode_ != HopMode::Caught) {
        shipCatchCommand(dt);
        sm.poweredPhase = enginesOn_;
    }
    if (sm.poweredPhase) {
        ship::PoweredAttitudeController::Input in;
        in.nav = nav;
        in.command = sm.guidance;
        in.mass = sm.massEstimate;
        in.engines = engineFeedback_;
        in.ambientPressure = sm.ambient;
        in.dt = dt;
        const ship::PoweredAttitudeController::Output out = sm.powered.update(in);
        for (int i = 0; i < kSeaLevelEngineCount; ++i) {
            command_.engines[i] = out.engines[i];
            command_.gimbals[i] = out.gimbals[i];
        }
        if (sm.guidance.flapPresetActive) {
            for (int i = 0; i < kFlapCount; ++i) {
                command_.flapAngle[i] = sm.guidance.flapPreset[i];
            }
        }
        rcsRequest.enabled = out.rcsEnabled;
        rcsRequest.torque = out.rcsTorqueRequest;
        rcsRequest.essential = out.rcsEssential;
        attitudeError_[0] = -out.attitudeError.x;  // downlinked with the hop's sign convention
        attitudeError_[1] = -out.attitudeError.y;
        attitudeError_[2] = -out.attitudeError.z;
        st.attitudeError[0] = out.attitudeError.x;
        st.attitudeError[1] = out.attitudeError.y;
        st.attitudeError[2] = out.attitudeError.z;
        st.flapsSaturated = false;
        st.engineMask = sm.guidance.engineMask;
        sm.attitudeErrorPrev = ship::Vec3{};
    } else if (sm.bellyPhase) {
        ship::BellyAttitudeController::Input in;
        in.nav = nav;
        in.command = sm.guidance;
        in.mass = sm.massEstimate;
        in.air = sm.airData;
        in.flaps = flapFeedback_;
        in.dt = dt;
        const ship::BellyAttitudeController::Output out = sm.belly.update(in);
        if (out.flapsCommanded) {
            for (int i = 0; i < kFlapCount; ++i) {
                command_.flapAngle[i] = out.flapAngle[i];
            }
        }
        rcsRequest.enabled = out.rcsEnabled;
        rcsRequest.torque = out.rcsTorqueRequest;
        rcsRequest.essential = out.rcsEssential;
        sm.attitudeErrorPrev = out.attitudeError;
        attitudeError_[0] = -out.attitudeError.x;
        attitudeError_[1] = -out.attitudeError.y;
        attitudeError_[2] = -out.attitudeError.z;
        st.attitudeError[0] = out.attitudeError.x;
        st.attitudeError[1] = out.attitudeError.y;
        st.attitudeError[2] = out.attitudeError.z;
        st.flapsSaturated = out.flapsSaturated;
        st.engineMask = 0;
    } else {
        sm.attitudeErrorPrev = ship::Vec3{};
        st.engineMask = 0;
    }

    // The RCS allocator runs exactly once per cycle (zero request when nobody wants torque).
    const ship::RcsAllocation allocation = sm.rcs.update(rcsRequest, dt);
    if (rcsRequest.enabled) {
        ship::RcsAllocator::apply(allocation, command_);
    } else {
        command_.rcsCommanded = true;
        for (bool& open : command_.rcsOpen) {
            open = false;
        }
    }
    st.rcsEnabled = rcsRequest.enabled;
    st.rcsTorque[0] = rcsRequest.torque.x;
    st.rcsTorque[1] = rcsRequest.torque.y;
    st.rcsTorque[2] = rcsRequest.torque.z;
    st.rcsGasFlow = allocation.gasFlow;
    int opened = 0;
    for (int i = 0; i < kRcsThrusterCapacity; ++i) {
        opened += command_.rcsOpen[i] ? 1 : 0;
    }
    st.rcsOpenCount = opened;
    for (int i = 0; i < kFlapCount; ++i) {
        st.leverFlapCommand[i] = command_.flapAngle[i];
    }
}

}  // namespace fsw
