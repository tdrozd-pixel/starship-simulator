# Offline trim and authority sweep of the component aero model.
add_executable(aero_sweep main.cpp Analysis.cpp Study.cpp)
target_link_libraries(aero_sweep PRIVATE sim_vehicle)
sim_set_warnings(aero_sweep)
