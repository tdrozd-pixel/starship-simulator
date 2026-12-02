#pragma once

// Builds the NavState of the 10 km flight from HAL sensor samples: attitude propagation and pad
// alignment (AttitudeAiding), a short attitude history, the GNSS antenna lever arm at the time of
// the fix, delayed fusion of the horizontal (HorizontalEstimator) and vertical (VerticalNavFilter,
// with the radar) solutions, and GNSS levelling. Owner: navigation.
//
// The navigation point is the IMU, which is fixed in the body. The IMU measures the specific force
// of that point, so nothing here needs the CG, which moves as the tanks drain (use cgVelocity() with
// the MassEstimate where the CG velocity is wanted).
//
// Heading is gyro-only after pad alignment: nothing observes the attitude error about world up.
// headingSigma() is the expected error from the assumed gyro figures. With the default 20 s
// calibration it reaches 1.5 deg at 3 sigma about 160 s after the calibration ends; with 60 s it
// stays under that for more than 240 s. Gyro scale factor, misalignment, vibration and Earth
// rotation are not in that figure.
//
// Call update() once per flight cycle. No allocation; memory is fixed at construction.

#include "fsw/Geodesy.hpp"
#include "fsw/Hal.hpp"
#include "fsw/HorizontalEstimator.hpp"
#include "fsw/ship/AttitudeAiding.hpp"
#include "fsw/ship/ShipConfig.hpp"
#include "fsw/ship/ShipTypes.hpp"
#include "fsw/ship/VerticalNavFilter.hpp"

namespace fsw::ship {

class NavComposer {
public:
    struct Config {
        AttitudeAiding::Config attitude;
        VerticalNavFilter::Config vertical;
        // Initial velocity sigma wide: a filter started in flight takes the first measured velocity.
        HorizontalEstimator::Config horizontal{0.05, 0.003, 100.0, 0.1};
        double minHorizontalGnssSigma = 0.005;  // [m] floor on the receiver's horizontal sigma
        // The GNSS velocity is moved from the antenna to the IMU with the estimated rate and
        // attitude; its sigma grows by this attitude error times |rate| times the lever length.
        double leverAttitudeSigma = 0.01;  // [rad]
        double forceUpFilterTime = 0.5;    // [s] low pass on the world-up specific force for levelling
        double maxImuAge = 0.1;            // [s] NavState is invalid when the IMU is older
        // Assumed gyro figures for headingSigma() (generic tactical-grade estimates, not a SpaceX unit).
        double gyroSampleNoiseSigma = 2.24e-3;  // [rad/s] white noise on each sample read at rateHz
        double gyroBiasRandomWalk = 1.0e-6;     // [rad/s/sqrt(s)]
        double initialHeadingSigma = 0.0;       // [rad] of the mission pad heading (source not modeled)
    };

    struct Input {
        double time = 0.0;  // [s] flight computer time (Hal::timeSec)
        ImuSample imu;
        GnssSample gnss;
        AltimeterSample altimeter;
        // Pad alignment: gyro bias calibration and levelling from the specific force instead of gyro
        // propagation. True only in Prelaunch; false from the engine start command on.
        bool padAlignment = false;
        bool stationary = false;  // known zero velocity (Prelaunch, Landed, Caught)
        bool levellingAllowed = true;  // GNSS levelling; the caller passes false in the flip
    };

    explicit NavComposer(const ShipConfig& ship);  // default tuning
    NavComposer(const ShipConfig& ship, const Config& config);

    // One flight cycle. Samples are used once (by stamp), so repeating the latest one is harmless.
    // Returns state().
    const NavState& update(const Input& input);
    const NavState& state() const { return state_; }

    // Test and scenario start hook: a known attitude and gyro bias, taken as calibrated now. Clears
    // the filters; they start from the next GNSS fix.
    void reset(const Quat& attitude, const Vec3& gyroBias);

    bool calibrated() const { return attitude_.calibrated(); }
    // Expected 1 sigma heading (attitude about world up) error [rad]; pi before calibration.
    double headingSigma() const;
    int levellingCount() const { return levellingCount_; }  // corrections applied

    const AttitudeAiding& attitudeAiding() const { return attitude_; }
    const HorizontalEstimator& horizontal() const { return horizontal_; }
    const VerticalNavFilter& vertical() const { return vertical_; }

private:
    struct AttitudeRecord {
        double time = 0.0;  // [s] IMU stamp
        Quat attitude;
        Vec3 bodyRate;  // [rad/s]
    };
    static constexpr int kHistory = HorizontalEstimator::kHistoryCapacity;

    void updateImu(const Input& input);
    void updateGnss(const Input& input);
    void level(const Input& input);
    // Attitude and rate at `time`, interpolated in the history (clamped to its ends).
    AttitudeRecord recordAt(double time) const;
    // k = 0 is the newest record.
    int recordIndex(int k) const { return (newest_ - k + kHistory) % kHistory; }
    void fillState(double time);

    ShipConfig ship_;
    Config config_;
    LocalEnuFrame targetFrame_;
    AttitudeAiding attitude_;
    HorizontalEstimator horizontal_;
    VerticalNavFilter vertical_;
    NavState state_;
    AttitudeRecord history_[kHistory];
    int newest_ = 0;
    int count_ = 0;
    double lastImuStamp_ = -1.0;   // [s]
    double lastGnssStamp_ = -1.0;  // [s]
    double lastAcceptTime_ = -1.0;  // [s] arrival of the latest accepted fix
    GnssFixType fixType_ = GnssFixType::None;
    Vec3 specificForceBody_;  // [m/s^2]
    Vec3 accelWorld_;         // [m/s^2] of the previous IMU sample
    bool haveAccel_ = false;
    double forceUp_ = 0.0;      // [m/s^2] latest world-up specific force
    double forceUpFiltered_ = 0.0;  // [m/s^2]
    double calibrationTime_ = 0.0;  // [s] of pad alignment samples
    double alignedAt_ = 0.0;        // [s] stamp of the last one
    int levellingCount_ = 0;
};

}  // namespace fsw::ship
