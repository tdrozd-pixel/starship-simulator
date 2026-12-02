#pragma once

// Private to flight_sw: the modules and per-cycle signals of the 10 km flight inside HopFlightComputer
// (defined here so that HopFlightComputer.cpp can destroy the holder).
#include "fsw/HopFlightComputer.hpp"
#include "fsw/ship/AirData.hpp"
#include "fsw/ship/AscentGuidance.hpp"
#include "fsw/ship/BellyAttitudeController.hpp"
#include "fsw/ship/FlipGuidance.hpp"
#include "fsw/ship/GlideGuidance.hpp"
#include "fsw/ship/LandingBurnGuidance.hpp"
#include "fsw/ship/MassEstimate.hpp"
#include "fsw/ship/NavComposer.hpp"
#include "fsw/ship/PoweredAttitudeController.hpp"
#include "fsw/ship/RcsAllocator.hpp"

namespace fsw {

inline ship::NavComposer::Config navConfig(const HopConfig& config) {
    ship::NavComposer::Config c;
    c.attitude.calibrationTime = config.shipCalibrationTime;
    return c;
}

// Applies the tuning hook (HopConfig::shipTune): `name` (at most 15 characters) to a field, with a scale
// from the written unit to the field's unit. Unknown names are ignored by this function (the caller
// checks the count it consumed).
struct TuneTargets {
    ship::FlipGuidance::Config flip;
    ship::LandingBurnGuidance::Config landing;
    ship::GlideGuidance::Config glide;
    ship::AscentGuidance::Config ascent;
    ship::BellyAttitudeController::Config belly;
};

inline TuneTargets tunedConfigs(const HopConfig& c) {
    TuneTargets t;
    // Integration tuning of the 10 km flight on HopperDynamics (closed loop, seeds 1 to 100, held out on
    // 101 to 300). Starting point: the powered-guidance agent's isolated-plant hill climb; three of its
    // values sit at the search bounds, so this is probably overfit to the training plant. The module
    // defaults stay as the module authors left them. Placeholder tuning.
    t.flip.nominalDisplacementEast = 327.0;
    t.flip.displacementPerSpeed = 12.8;
    t.flip.leanBackTilt = 19.5 * ship::kDeg;
    t.flip.leanSpeedScale = 41.7;
    t.flip.thrustFraction = 0.815;
    t.flip.entryThrustFraction = 0.428;
    t.flip.ignitionMargin = 350.0;
    t.flip.triggerDelay = 2.16;
    t.landing.positionGain = 0.18;
    t.landing.brakingAccel = 2.14;
    t.landing.velocityGain = 0.541;
    t.landing.commandBandwidth = 1.28;
    t.landing.commandAuthorityShare = 0.834;
    t.landing.commandRateLimit = 22.7 * ship::kDeg;
    t.landing.tiltTaperHeight = 229.0;
    t.landing.tiltLimitGate = 5.97 * ship::kDeg;
    t.landing.gateSinkTarget = 18.0;
    t.landing.minBrakingDecel = 3.0;
    t.ascent.mecoEast = -1540.0;  // [m] aim: the MECO point reached is about 130 m further west (1.1 km in the plan)
    constexpr double d = ship::kDeg;
    struct Row {
        const char* name;
        double* field;
        double scale;
    };
    const Row rows[] = {
        {"f.td", &t.flip.triggerDelay, 1.0},          {"f.dh", &t.flip.nominalHeightLoss, 1.0},
        {"f.va", &t.flip.nominalExitSinkRate, 1.0},   {"f.disp", &t.flip.nominalDisplacementEast, 1.0},
        {"f.tf", &t.flip.thrustFraction, 1.0},        {"f.etf", &t.flip.entryThrustFraction, 1.0},
        {"f.lb", &t.flip.leanBackTilt, d},            {"f.ls", &t.flip.leanSpeedScale, 1.0},
        {"f.as", &t.flip.authorityShare, 1.0},        {"f.dps", &t.flip.displacementPerSpeed, 1.0},
        {"f.im", &t.flip.ignitionMargin, 1.0},        {"f.box", &t.flip.positionBox, 1.0},
        {"f.mr", &t.flip.maxRate, d},                 {"f.ma", &t.flip.maxAccel, d},
        {"l.vg", &t.landing.gateSinkTarget, 1.0},     {"l.bw", &t.landing.commandBandwidth, 1.0},
        {"l.crl", &t.landing.commandRateLimit, d},    {"l.cas", &t.landing.commandAuthorityShare, 1.0},
        {"l.mbd", &t.landing.minBrakingDecel, 1.0},   {"l.kobs", &t.landing.keepOutBrakingShare, 1.0},
        {"l.lag", &t.landing.attitudeLag, 1.0},       {"l.kv", &t.landing.sinkGain, 1.0},
        {"l.th", &t.landing.tiltTaperHeight, 1.0},    {"l.mha", &t.landing.maxHorizontalAccel, 1.0},
        {"l.pg", &t.landing.positionGain, 1.0},       {"l.ab", &t.landing.brakingAccel, 1.0},
        {"l.vk", &t.landing.velocityGain, 1.0},       {"l.tls", &t.landing.tiltLimitStart, d},
        {"l.tlg", &t.landing.tiltLimitGate, d},       {"l.kom", &t.landing.keepOutMargin, 1.0},
        {"g.tmax", &t.glide.thetaMax, d},             {"g.trl", &t.glide.thetaRateLimit, d},
        {"g.hrl", &t.glide.headingRateLimit, d},      {"g.sg", &t.glide.steeringGain, 1.0},
        {"g.tft", &t.glide.targetFilterTime, 1.0},    {"g.settle", &t.glide.settleHeightAboveIgnition, 1.0},
        {"g.hlim", &t.glide.headingLimit, d},
        {"a.meco", &t.ascent.mecoEast, 1.0},          {"a.mecon", &t.ascent.mecoNorth, 1.0},
        {"a.prate", &t.ascent.pitchoverRate, 1.0},    {"a.mbeta", &t.ascent.mecoBeta, d},
        {"a.tilt", &t.ascent.tiltLimit, d},           {"a.spg", &t.ascent.steerPositionGain, 1.0},
        {"a.svg", &t.ascent.steerVelocityGain, 1.0},
    };
    for (int i = 0; i < c.shipTuneCount && i < kShipTuneCapacity; ++i) {
        for (const Row& row : rows) {
            const char* a = row.name;
            const char* b = c.shipTune[i].key;
            while (*a != '\0' && *a == *b) {
                ++a;
                ++b;
            }
            if (*a == '\0' && *b == '\0') {
                *row.field = c.shipTune[i].value * row.scale;
            }
        }
    }
    return t;
}

// All modules of the 10 km flight plus the signals carried from one cycle to the next.
struct ShipModules {
    explicit ShipModules(const HopConfig& config) : ShipModules(config, tunedConfigs(config)) {}
    ShipModules(const HopConfig& config, const TuneTargets& tune)
        : cfg(config.ship),
          nav(config.ship, navConfig(config)),
          mass(config.ship),
          air(config.ship),
          glide(config.ship, tune.glide),
          belly(config.ship, tune.belly),
          ascent(config.ship, tune.ascent),
          flip(config.ship, tune.flip),
          landing(config.ship, tune.landing),
          powered(config.ship),
          rcs(config.ship) {}

    ship::ShipConfig cfg;
    ship::NavComposer nav;
    ship::MassEstimator mass;
    ship::AirDataEstimator air;
    ship::GlideGuidance glide;
    ship::BellyAttitudeController belly;
    ship::AscentGuidance ascent;
    ship::FlipGuidance flip;
    ship::LandingBurnGuidance landing;
    ship::PoweredAttitudeController powered;
    ship::RcsAllocator rcs;

    ship::NavState navState;
    ship::MassEstimate massEstimate;
    ship::AirData airData;
    RcsFeedbackSample rcsFeedback;
    ship::Vec3 attitudeErrorPrev;  // of the previous cycle's belly controller
    bool enginesRunning = false;   // any sea-level engine reports Running
    double ambient = 101325.0;     // [Pa]
    bool rcsUnhealthy[kRcsThrusterCapacity] = {};
    // Outputs of this cycle's mode logic, consumed by the actuator step.
    ship::GuidanceCommand guidance;
    bool poweredPhase = false;  // true: PoweredAttitudeController, false: Belly (or nothing)
    bool bellyPhase = false;
    bool catchPhase = false;    // legacy catch guidance supplies the thrust and the attitude
    bool flipNoGo = false;
    bool holdCommand = false;   // start hook, navigation not valid yet: keep the previous command
};

}  // namespace fsw
