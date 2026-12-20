# sim: what exists on the simulation platform only (docs/architecture/logical-components.md).
# Today, the time played by Gazebo: the driver of the logical clock of the flight controller in
# its sim variant. Built on the laptop only.

find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)

add_library(quadrille-sim STATIC
    src/services/gazebo_clock_driver.cpp
    src/services/sim_manager.cpp
)
target_include_directories(quadrille-sim PUBLIC include)
target_link_libraries(quadrille-sim
    PUBLIC quadrille-time act_foundation act_timer gz-transport::gz-transport gz-msgs::gz-msgs
    PRIVATE quadrille-warnings
)

quadrille_unit_test(sim-tests
    SOURCES
        tests/test_gazebo_clock_driver.cpp
        tests/test_sim_manager.cpp
    LIBS quadrille-sim quadrille-time-linux
)
