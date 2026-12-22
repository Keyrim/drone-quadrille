# sim: what exists on the simulation platform only (docs/architecture/logical-components.md).
# Today, the time played by Gazebo: the timers of the logical clock of the flight controller in its
# sim variant; and the drone and the world that Gazebo loads, in gazebo/. Built on the laptop only.

find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)

add_library(quadrille-sim STATIC src/services/sim_manager.cpp)
target_include_directories(quadrille-sim PUBLIC include)
target_link_libraries(quadrille-sim
    PUBLIC act_ao act_foundation act_timer gz-transport::gz-transport gz-msgs::gz-msgs
    PRIVATE quadrille-warnings
)

quadrille_unit_test(sim-tests
    SOURCES
        tests/test_sim_manager.cpp
        tests/test_step_active_object.cpp
    LIBS quadrille-sim
)

# The SDF of the drone and of the world is valid; the plugins it names are not loaded. gz sdf
# returns 0 even when the check fails, so its answer is read; it finds the model by SDF_PATH.
add_test(NAME sim-gazebo-sdf
    COMMAND gz sdf --check ${CMAKE_CURRENT_SOURCE_DIR}/gazebo/flight.sdf
)
set_tests_properties(sim-gazebo-sdf PROPERTIES
    ENVIRONMENT SDF_PATH=${CMAKE_CURRENT_SOURCE_DIR}/gazebo
    PASS_REGULAR_EXPRESSION "Valid\\."
    FAIL_REGULAR_EXPRESSION "Error;Warning"
)
