add_executable(sim_tests
    TestMain.cpp
    test_aero.cpp
    test_aero_dynamics.cpp
    test_catch_fsw.cpp
    test_catch_scenario.cpp
    test_core.cpp
    test_environment.cpp
    test_flap_feedback.cpp
    test_flight10k.cpp
    test_flight_pins.cpp
    test_flight_software.cpp
    test_hop_scenario.cpp
    test_navigation.cpp
    test_propulsion.cpp
    test_rcs.cpp
    test_mass_model.cpp
    test_ship_contracts.cpp
    test_ship_nav.cpp
    test_ship_control.cpp
    test_ship_guidance.cpp
    test_telemetry.cpp
    test_tower.cpp
    test_truth_snapshot.cpp
    test_video_link.cpp)

target_include_directories(sim_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(sim_tests PRIVATE sim_vehicle)
if(TARGET sim_server_core)
    target_sources(sim_tests PRIVATE test_server.cpp test_ground.cpp test_ground_service.cpp
        test_camera_stream.cpp)
    target_link_libraries(sim_tests PRIVATE sim_server_core)
    target_compile_definitions(sim_tests PRIVATE SIM_HAVE_SERVER=1)
endif()
sim_set_warnings(sim_tests)

add_test(NAME sim_tests COMMAND sim_tests)
