#include "sim/vehicle/HopScenario.hpp"

#include <numbers>
#include <stdexcept>
#include <string>

#include "sim/core/Random.hpp"
#include "sim/vehicle/TelemetryLogger.hpp"

namespace sim::vehicle {

namespace {

constexpr double kStartPropellant = 142400.0;  // [kg] at MECO of the nominal flight (seed 1 of the closed loop)

// A start-state hook (labeled TEST HOOK): truth state and the matching mission data. Base-referenced
// pose; the CG state follows from the two-tank mass at the start propellant. Nominal states of the
// flight, measured in the closed-loop run (seed 1, default wind and turbulence), rounded.
struct StartPose {
    double east = 0.0;      // [m] base
    double north = 0.0;
    double altitude = 0.0;  // [m] base
    double velEast = 0.0;   // [m/s]
    double velNorth = 0.0;
    double velUp = 0.0;
    double beta = 0.0;      // [rad] nose from vertical toward east
    int mode = 0;           // fsw::HopMode value to start in
    bool enginesRunning = false;
    double yaw = 0.0;       // [rad] about world up, applied after the tilt (heading of body x)
};

StartPose startPose(Flight10kStart start) {
    constexpr double kDeg = std::numbers::pi / 180.0;
    switch (start) {
        case Flight10kStart::Apogee:  // ballistic apogee after MECO, attitude as the pitchover left it
            return {-1470.0, 60.0, 10000.0, 42.0, 3.0, 0.0, 63.0 * kDeg, static_cast<int>(fsw::HopMode::Coast), false};
        case Flight10kStart::Glide:  // falling in the belly attitude, captured
            return {-510.0, 126.0, 7500.0, 25.5, 0.5, -158.0, 90.0 * kDeg, static_cast<int>(fsw::HopMode::Coast), false};
        case Flight10kStart::PreFlip:  // above the flip ignition altitude, belly flop
            return {-270.0, -24.0, 2400.0, -3.5, -7.0, -136.6, 90.0 * kDeg, static_cast<int>(fsw::HopMode::Coast), false};
        case Flight10kStart::PostFlip:  // upright, the pair running, sinking fast
            return {-172.0, -16.0, 1245.0, 30.0, 9.6, -91.5, -8.5 * kDeg, static_cast<int>(fsw::HopMode::LandingBurn), true, 20.0 * kDeg};
        case Flight10kStart::Pad:
            break;
    }
    return {};
}

// Wind forecast table from the truth profile (the default profile is also the forecast: no forecast error yet).
fsw::ship::WindForecast forecastOf(const env::WindProfile& profile) {
    fsw::ship::WindForecast f;
    constexpr double kAltitudes[] = {0.0, 1000.0, 2000.0, 3500.0, 5000.0, 7500.0, 10000.0, 12000.0};
    f.count = fsw::ship::WindForecast::kCapacity;
    for (int i = 0; i < f.count; ++i) {
        const Eigen::Vector3d w = profile.at(kAltitudes[i]);
        f.altitude[i] = kAltitudes[i];
        f.east[i] = w.x();
        f.north[i] = w.y();
    }
    return f;
}

}  // namespace

HopScenarioOptions flight10kOptions(Flight10kStart start) {
    HopScenarioOptions o;
    o.flight = fsw::FlightProfile::Flight10k;
    o.start = start;
    o.landing = fsw::LandingMode::Catch;
    o.weather.gusts.clear();
    HopperParams& v = o.vehicle;
    v.name = "Starship V3 Ship, 10 km flight";
    v.aeroModel = AeroModelType::Component;
    v.aero.baseFirstPotentialScale = 1.0;
    v.massModel = MassModelType::TwoTank;
    v.initialPropellant = 270000.0;  // [kg] liftoff load, estimate (420 t total)
    v.rcs.enabled = true;
    v.hullContact = true;
    o.imu.mounted = true;
    o.imu.mountPosition[2] = 23.8;
    return o;
}

HopScenario buildHopScenario(const HopScenarioOptions& options) {
    if (const char* problem = options.tower.validate()) {
        throw std::invalid_argument(problem);
    }
    HopScenario scenario;
    scenario.downlinkQueue = std::make_unique<DownlinkQueue>();
    scenario.sim = std::make_unique<Simulation>(SimConfig{1000.0, options.seed});
    Simulation& sim = *scenario.sim;

    scenario.site = std::make_unique<env::LocalTangentFrame>(options.site.target);

    const bool flight10k = options.flight == fsw::FlightProfile::Flight10k;
    HopperState initial = HopperDynamics::stateOnPad(
        options.vehicle, Eigen::Vector3d(options.site.startEast, options.site.startNorth, 0.0),
        options.initialAttitude);
    initial.angularRate = options.initialAngularRate;
    StartPose pose;
    const bool startHook = flight10k && options.start != Flight10kStart::Pad;
    if (startHook) {
        pose = startPose(options.start);
        const Eigen::Quaterniond attitude(Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()) *
                                              Eigen::AngleAxisd(pose.beta, Eigen::Vector3d::UnitY()));
        HopperParams params = options.vehicle;
        const MassState mass = TwoTankMassModel(params.twoTank, params.dryMass, params.dryCgHeight, params.radius,
                                                params.length)
                                   .evaluate(kStartPropellant, 0.0);
        initial.attitude = attitude;
        initial.position = Eigen::Vector3d(pose.east, pose.north, pose.altitude) +
                           attitude * Eigen::Vector3d(0.0, 0.0, mass.cgHeight);
        initial.velocity = Eigen::Vector3d(pose.velEast, pose.velNorth, pose.velUp);
        initial.propellantMass = kStartPropellant;
        // Flaps start at the belly trim (the flight software commands it from the first cycle).
        initial.flapAngle << 57.4 * std::numbers::pi / 180.0, 57.4 * std::numbers::pi / 180.0,
            58.6 * std::numbers::pi / 180.0, 58.6 * std::numbers::pi / 180.0;
    }
    HopperDynamics& vehicle = sim.emplaceSystem<HopperDynamics>(options.vehicle, initial);
    scenario.vehicle = &vehicle;
    if (startHook && pose.enginesRunning) {
        vehicle.setEnginesRunning(fsw::ship::kLandingEnginePair, 0.5);
    }

    scenario.weather = &sim.scheduler().emplace<env::WeatherModel>(
        "weather", options.seed, options.weather);

    ImuSpec imuSpec = options.imu;
    imuSpec.ideal = imuSpec.ideal || options.idealSensors;
    AltimeterSpec altSpec = options.altimeter;
    altSpec.ideal = altSpec.ideal || options.idealSensors;
    GimbalFeedbackSpec gimbalSpec = options.gimbalFeedback;
    gimbalSpec.ideal = gimbalSpec.ideal || options.idealSensors;
    EngineFeedbackSpec engineSpec = options.engineFeedback;
    engineSpec.ideal = engineSpec.ideal || options.idealSensors;
    FlapFeedbackSpec flapSpec = options.flapFeedback;
    flapSpec.ideal = flapSpec.ideal || options.idealSensors;
    GnssSpec gnssSpec = options.gnss;
    gnssSpec.ideal = gnssSpec.ideal || options.idealSensors;

    // Order matters: sensors, then flight software, then the tower, then the downlink, then logging.
    sim.scheduler().emplace<ImuModel>("imu", options.imuRateHz, vehicle, imuSpec,
                                      deriveSeed(options.seed, "imu"));
    sim.scheduler().emplace<RadarAltimeterModel>("radar_altimeter", options.altimeterRateHz, vehicle, altSpec,
                                                 deriveSeed(options.seed, "radar_altimeter"));
    const HopperParams& v = options.vehicle;
    const Eigen::Vector3d antenna(v.gnssAntennaPosition[0], v.gnssAntennaPosition[1], v.gnssAntennaPosition[2]);
    sim.scheduler().emplace<GnssModel>("gnss", options.gnssModelRateHz, vehicle, *scenario.site, antenna, gnssSpec,
                                       deriveSeed(options.seed, "gnss"),
                                       deriveSeed(options.seed, "gnss_constellation"));
    sim.scheduler().emplace<GimbalFeedbackModel>("gimbal_feedback", options.gimbalFeedbackRateHz, vehicle, gimbalSpec,
                                                 deriveSeed(options.seed, "gimbal_feedback"));
    sim.scheduler().emplace<EngineFeedbackModel>("engine_feedback", options.engineFeedbackRateHz, vehicle, engineSpec,
                                                 deriveSeed(options.seed, "engine_feedback"));
    sim.scheduler().emplace<FlapFeedbackModel>("flap_feedback", options.flapFeedbackRateHz, vehicle, flapSpec,
                                               deriveSeed(options.seed, "flap_feedback"));
    if (options.vehicle.rcs.enabled) {
        RcsFeedbackSpec rcsSpec = options.rcsFeedback;
        rcsSpec.ideal = rcsSpec.ideal || options.idealSensors;
        sim.scheduler().emplace<RcsFeedbackModel>("rcs_feedback", options.rcsFeedbackRateHz, vehicle, rcsSpec,
                                                  deriveSeed(options.seed, "rcs_feedback"));
    }

    // What the flight software is told about the vehicle and the mission (loaded
    // before flight, like a real mass properties table and target coordinates). With the
    // TwoTank mass model the hop flight software gets the initial load and a linear
    // inertia stand-in (see HopperMassProperties); it does not follow the moving CG.
    const HopperMassProperties mp = hopperMassProperties(v);
    fsw::HopConfig hop = options.hop;
    hop.target = {options.site.target.latitude, options.site.target.longitude, options.site.target.height};
    hop.dryMass = v.dryMass;
    hop.initialPropellant = v.initialPropellant;
    hop.vacuumThrust = v.vacuumThrust();
    hop.nozzleExitArea = v.nozzleExitArea();
    hop.vacuumIsp = v.vacuumIsp;
    hop.rvacVacuumThrust = v.rvacVacuumThrust;
    hop.rvacVacuumIsp = v.rvacVacuumIsp;
    hop.minThrottle = v.minThrottle;
    hop.engineLeverArm = mp.cgHeight - v.gimbalHeight;
    hop.engineClusterRadius = v.engineClusterRadius;
    hop.engineAzimuth0 = v.engineAzimuth0;
    hop.gimbalLimit = v.gimbalLimit;
    hop.transverseInertiaDry = mp.transverseInertiaDry;
    hop.transverseInertiaPropellant = mp.transverseInertiaPropellant;
    hop.axialInertiaDry = mp.axialInertiaDry;
    hop.axialInertiaPropellant = mp.axialInertiaPropellant;
    for (int i = 0; i < 3; ++i) {
        hop.gnssAntennaPosition[i] = v.gnssAntennaPosition[i];
    }
    // Where the IMU is: its mounting point, or the (initial) CG when it is not mounted.
    if (imuSpec.mounted) {
        for (int i = 0; i < 3; ++i) {
            hop.imuPosition[i] = imuSpec.mountPosition[i];
        }
    } else {
        hop.imuPosition[2] = mp.cgHeight;
    }
    // Catch mission data derived from the tower and the Ship pins (target frame = sim ENU).
    const TowerParams& tw = options.tower;
    const TowerParams::SeatPoint seat = tw.seatPointEnu(v);
    hop.landingMode = options.landing;
    fsw::CatchConfig& cc = hop.catchConfig;
    cc.seat[0] = seat.east;
    cc.seat[1] = seat.north;
    cc.seat[2] = seat.baseAltitude;
    cc.approachDir[0] = -tw.approachSide[0];
    cc.approachDir[1] = -tw.approachSide[1];
    cc.pinHeight = v.catchPinHeight;
    cc.armTriggerHeight = tw.closeTriggerHeight;
    cc.windowLateral = tw.windowLateral;
    cc.windowAlong = tw.windowAlong;
    cc.windowSink = tw.windowSink;
    cc.windowHorizontalSpeed = tw.windowHorizontalSpeed;
    cc.windowTilt = tw.windowTilt;
    cc.windowHeading = tw.windowHeading;
    cc.towerPosition[0] = tw.position[0];
    cc.towerPosition[1] = tw.position[1];
    cc.mastHalfWidth = tw.mastHalfWidth;
    cc.mastHeight = tw.mastHeight;
    cc.hingeHalfSpacing = tw.hingeHalfSpacing;
    cc.hingeSetback = tw.hingeSetback;
    cc.armLength = tw.armLength;
    cc.armOpenAngle = tw.armOpenAngle;
    cc.armClosedAngle = tw.phi(tw.psiClosed(v.catchPinOffset));
    if (flight10k) {
        hop.profile = fsw::FlightProfile::Flight10k;
        hop.shipCalibrationTime = 60.0;
        for (const auto& [name, value] : options.shipTune) {
            if (hop.shipTuneCount >= fsw::kShipTuneCapacity || name.size() >= sizeof(hop.shipTune[0].key)) {
                throw std::invalid_argument("too many or too long --tune entries");
            }
            fsw::ShipTuneEntry& e = hop.shipTune[hop.shipTuneCount++];
            name.copy(e.key, name.size());
            e.value = value;
        }
        fsw::ship::ShipConfig& ship = hop.ship;
        ship.target = hop.target;
        ship.gravity = hop.gravity;
        ship.seat[0] = seat.east;
        ship.seat[1] = seat.north;
        ship.seat[2] = seat.baseAltitude;
        ship.mastEastOfSeat = tw.position[0] - tw.mastHalfWidth - seat.east;
        // Vehicle knowledge, copied from the parameters like the hop's HopConfig (never read at run time).
        fsw::ship::ShipMassConfig& m = ship.mass;
        m.dryMass = v.dryMass;
        m.dryCgHeight = v.dryCgHeight;
        m.bodyRadius = v.radius;
        m.bodyLength = v.length;
        m.initialPropellant = v.initialPropellant;
        m.headerLoad = v.twoTank.headerLoad;
        m.landingLoad = v.twoTank.landingLoad;
        m.headerCgHeight = v.twoTank.headerCgHeight;
        m.mainCgHeight = v.twoTank.mainCgHeight;
        m.headerColumnLength = v.twoTank.headerColumnLength;
        m.mainColumnLength = v.twoTank.mainColumnLength;
        m.mainRadius = v.twoTank.mainRadius;
        m.propellantDensity = v.twoTank.propellantDensity;
        fsw::ship::ShipEngineConfig& e = ship.engines;
        e.ringRadius = v.engineClusterRadius;
        e.azimuth0 = v.engineAzimuth0;
        e.gimbalHeight = v.gimbalHeight;
        e.gimbalLimit = v.gimbalLimit;
        e.gimbalRateLimit = v.gimbalRateLimit;
        e.gimbalTimeConstant = v.gimbalTimeConstant;
        e.nozzleExitArea = v.nozzleExitArea();
        e.vacuumThrust = v.vacuumThrust();
        e.vacuumIsp = v.vacuumIsp;
        e.minThrottle = v.minThrottle;
        e.ignitionDelay = v.ignitionDelay;
        e.throttleTimeConstant = v.throttleTimeConstant;
        e.throttleRateLimit = v.throttleRateLimit;
        fsw::ship::ShipRcsConfig& r = ship.rcs;
        const RcsParams& rp = v.rcs;
        r.count = rp.count;
        for (int i = 0; i < kRcsThrusterCapacity; ++i) {
            const auto k = static_cast<std::size_t>(i);
            r.height[i] = rp.height[k];
            r.azimuth[i] = rp.azimuth[k];
            r.radius[i] = rp.radius[k];
            r.exhaustX[i] = rp.exhaustX[k];
            r.exhaustY[i] = rp.exhaustY[k];
            r.exhaustZ[i] = rp.exhaustZ[k];
            r.thrust[i] = rp.ratedThrust[k];
            r.supply[i] = rp.supply[k];
        }
        for (int j = 0; j < kRcsSupplyCount; ++j) {
            const auto k = static_cast<std::size_t>(j);
            r.referencePressure[j] = rp.referencePressure[k];
            r.cutoffPressure[j] = rp.cutoffPressure[k];
            r.gasMassAtReference[j] = rp.gasMassAtReference[k];
        }
        r.isp = rp.isp;
        r.minPulseTime = 0.05;
        r.valveOpenDelay = rp.valveOpenDelay;
        r.valveCloseDelay = rp.valveCloseDelay;
        for (int i = 0; i < 3; ++i) {
            ship.sensors.gnssAntenna = {v.gnssAntennaPosition[0], v.gnssAntennaPosition[1], v.gnssAntennaPosition[2]};
        }
        ship.sensors.imuPosition = {hop.imuPosition[0], hop.imuPosition[1], hop.imuPosition[2]};
        ship.sensors.gnssLatency = gnssSpec.latency;
        ship.sensors.radarMaxRange = altSpec.maxRange;
        ship.windForecast = forecastOf(options.weather.profile);
        if (startHook) {
            // Mission data of the hook: the aligned attitude. Gyro bias unknown (zero).
            const Eigen::Quaterniond q(Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()) *
                                       Eigen::AngleAxisd(pose.beta, Eigen::Vector3d::UnitY()));
            hop.shipStart.active = true;
            hop.shipStart.mode = pose.mode;
            hop.shipStart.attitude[0] = q.w();
            hop.shipStart.attitude[1] = q.x();
            hop.shipStart.attitude[2] = q.y();
            hop.shipStart.attitude[3] = q.z();
            hop.shipStart.propellant = kStartPropellant;
        }
    }
    scenario.fsw = &sim.scheduler().emplace<FlightSoftwareModel>("flight_software", hop);
    scenario.fsw->setDownlinkQueue(scenario.downlinkQueue.get());
    scenario.tower = &sim.scheduler().emplace<TowerModel>("tower", 1000.0, vehicle, options.tower);
    if (options.telemetrySink != nullptr) {
        scenario.downlink = &sim.scheduler().emplace<DownlinkModel>(
            "downlink", options.downlinkRateHz, *scenario.downlinkQueue, *options.telemetrySink, options.downlink,
            deriveSeed(options.seed, "downlink"));
    }

    if (!options.logPath.empty()) {
        sim.scheduler().emplace<TelemetryLogger>("telemetry_logger", options.logRateHz, vehicle, options.logPath);
    }

    if (options.snapshotSink != nullptr) {
        scenario.snapshotPublisher = &sim.scheduler().emplace<TruthSnapshotPublisher>(
            "truth_snapshot", options.snapshotRateHz, vehicle, *options.snapshotSink);
        scenario.snapshotPublisher->setTower(scenario.tower);
    }

    if (options.videoLink) {
        for (int i = 0; i < kVideoLinkCount; ++i) {
            const VideoLinkSpec& spec = options.videoLinks[static_cast<std::size_t>(i)];
            const std::string name = std::string("video_link_") + spec.name;
            scenario.videoLinks[static_cast<std::size_t>(i)] = &sim.scheduler().emplace<VideoLinkModel>(
                name, kVideoModelRateHz, i, spec, vehicle, scenario.tower, options.videoSink,
                deriveSeed(options.seed, name));
        }
    }

    sim.initialize();
    return scenario;
}

}  // namespace sim::vehicle
