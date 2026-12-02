# Flight software. Deliberately depends on nothing else in this repo (and no Eigen):
# it must be able to build for a real flight computer against a real HAL.
add_library(flight_sw STATIC
    src/Pid.cpp
    src/VerticalEstimator.cpp
    src/HorizontalEstimator.cpp
    src/Geodesy.cpp
    src/Ccsds.cpp
    src/GncTelemetry.cpp
    src/EngineAllocator.cpp
    src/HopFlightComputer.cpp
    # 10 km flight modules (fsw/ship). Navigation:
    src/ship/MassEstimate.cpp
    src/ship/VerticalNavFilter.cpp
    src/ship/AttitudeAiding.cpp
    src/ship/NavComposer.cpp
    # Control:
    src/ship/AirData.cpp
    src/ship/FlapAllocator.cpp
    src/ship/RcsAllocator.cpp
    src/ship/BellyAttitudeController.cpp
    src/ship/GlideGuidance.cpp
    # Guidance:
    src/ship/MaskedEngineAllocator.cpp
    src/ship/PoweredAttitudeController.cpp
    src/ship/AscentGuidance.cpp
    src/ship/FlipGuidance.cpp
    src/ship/LandingBurnGuidance.cpp
    # Wiring of the 10 km flight into HopFlightComputer:
    src/ship/HopFlightComputerShip.cpp)

target_include_directories(flight_sw PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
sim_set_warnings(flight_sw)
