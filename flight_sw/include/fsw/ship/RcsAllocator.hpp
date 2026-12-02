#pragma once

// Turns a requested body torque into on/off commands for the RCS thrusters at 100 Hz
// (docs/rcs_design.md, section 7). Owner: control.
//
// ONE instance per flight computer, called exactly once every cycle (with a zero request when no
// controller wants torque), because it holds the pulse timers. The attitude controller that is
// active in the cycle (BellyAttitudeController unpowered, PoweredAttitudeController with engines
// running) is the only source of the request: this class does not decide how torque is split
// between flaps, gimbals and RCS.
//
// Required behavior:
//  - The request is the wanted AVERAGE torque; pulses are modulated so that the time average of the
//    delivered torque follows it. A pulse, once started, is never shorter than minPulseTime.
//    The valve never opens for a one-cycle (10 ms) command and any command of 20 to 55 ms drives
//    it for 50 ms, so commands are at least 50 ms and gaps at least 20 ms (impulse bit about
//    1.25 kN s on a 25 kN thruster, 0.5 kN s on a 10 kN one, at full pressure).
//  - A request smaller than the deadband on every axis produces no new pulses. With hysteresis:
//    pulsing starts above engageFactor times the deadband on some axis and stops once every axis
//    is below the deadband.
//  - It prefers combinations with little net force and little gas use. The duties come from a
//    small linear program (RcsAllocator.cpp): reach the requested torque, then spend as little
//    gas and make as little net force as possible. When the request does not fit, pitch is kept
//    first, then roll, then heading, and no axis gets torque it did not ask for.
//  - Propellant aware: thrust scales with measured supply pressure / reference pressure (reference
//    pressure assumed when the transducer is invalid). A supply at or below its cutoff is not used.
//    A supply below reservePressureFraction serves only requests marked essential.
//  - Thrusters marked unhealthy are not used (FDIR sets this; a stuck-on thruster is compensated by
//    the closed attitude loop).

#include "fsw/Hal.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"

namespace fsw::ship {

struct RcsRequest {
    bool enabled = false;  // false: close every valve now and drop pending pulses
    Vec3 torque;           // about the CG, body [N m]
    bool essential = false;  // may use a supply that is below the reserve
    double cgHeight = 0.0;   // [m] above base, from the MassEstimate
    RcsFeedbackSample feedback;  // supply pressures (and valve switches)
    bool unhealthy[kRcsThrusterCapacity] = {};  // true: do not command this thruster
};

struct RcsAllocation {
    bool open[kRcsThrusterCapacity] = {};  // valve commands for this cycle
    Vec3 achievedTorque;  // of the commanded set at the assumed pressures [N m]
    Vec3 averageResidual;  // requested minus the modulated average [N m]
    Vec3 netForceBody;     // of the commanded set [N]
    double gasFlow = 0.0;  // expected flow of the commanded set [kg/s]
    // Largest average torque available now per axis and sign, with the other two axes zero [N m].
    Vec3 availablePositive;
    Vec3 availableNegative;
    bool saturated = false;  // the request exceeds what is available
    bool supplyLow[kRcsSupplyCount] = {};  // below the reserve fraction
};

class RcsAllocator {
public:
    struct Config {
        Vec3 deadband{3.0e4, 3.0e4, 1.0e4};  // [N m] per axis, placeholder tuning
        double reservePressureFraction = 0.55;  // of the reference pressure
        double engageFactor = 1.3;     // [] hysteresis on the deadband
        double forcePenalty = 0.5;     // [] cost of 25 kN of net force against 36 kg/s of gas
        double headerGasPenalty = 2.0;  // [] extra cost of the small header supply's gas
        double idleLeakTime = 0.5;     // [s] an unused thruster's accumulated on time fades with this
    };

    explicit RcsAllocator(const ShipConfig& ship);  // default tuning
    RcsAllocator(const ShipConfig& ship, const Config& config);

    RcsAllocation update(const RcsRequest& request, double dt);
    void reset();
    // Copies an allocation into the actuator command (sets rcsCommanded).
    static void apply(const RcsAllocation& allocation, ActuatorCommand& command) {
        command.rcsCommanded = true;
        for (int i = 0; i < kRcsThrusterCapacity; ++i) {
            command.rcsOpen[i] = allocation.open[i];
        }
    }

private:
    // Duties in [0, 1] whose average torque is wanted (or as much of it as fits). `upper` is 0
    // for a thruster that must not be used. Fixed size, no allocation. Returns the fraction of
    // each requested axis that is met.
    void solve(const Vec3& wanted, double cgHeight, const double (&scale)[kRcsSupplyCount],
               const bool (&usable)[kRcsThrusterCapacity], double forcePenalty,
               double (&duty)[kRcsThrusterCapacity], double (&fraction)[3]) const;

    // The largest pure torques, computed again only when the thrusters in use, a supply scale or
    // the CG height change noticeably.
    void refreshAvailable(double cgHeight, const double (&scale)[kRcsSupplyCount],
                          const bool (&usable)[kRcsThrusterCapacity]);

    ShipConfig ship_;
    Config config_;
    Vec3 availablePositive_;
    Vec3 availableNegative_;
    bool availableKnown_ = false;
    double availableCg_ = 0.0;  // [m] inputs of the cached values
    double availableScale_[kRcsSupplyCount] = {};
    bool availableUsable_[kRcsThrusterCapacity] = {};
    bool engaged_ = false;
    double pendingOnTime_[kRcsThrusterCapacity] = {};  // [s] modulator accumulator
    double onElapsed_[kRcsThrusterCapacity] = {};      // [s] since the current pulse started
    double offElapsed_[kRcsThrusterCapacity] = {};     // [s] since the last pulse ended
    bool on_[kRcsThrusterCapacity] = {};
};

}  // namespace fsw::ship
