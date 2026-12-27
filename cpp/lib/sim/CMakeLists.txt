# sim: what exists on the simulation platform only (docs/architecture/logical-components.md).
# What a simulated drone gets from Gazebo: the time of its logical clock, its simulated sensors and
# the step that runs its components; its simulated ESC, which turns the rotors of Gazebo; and the
# drone and the world that Gazebo loads, in gazebo/. Built on the laptop only.

# Reads the model of the drone as Gazebo does, for the tests.
find_package(sdformat REQUIRED)
# What the plugin of the drone uses, and the server of Gazebo of the tests.
find_package(gz-common REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz-sensors REQUIRED COMPONENTS imu magnetometer)
find_package(gz-sim REQUIRED)
find_package(gz-transport REQUIRED)
# What the plugins of the window use.
find_package(gz-gui REQUIRED)
find_package(gz-math REQUIRED)
find_package(gz-rendering REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Quick)

# The link of a step, between Gazebo and the program of a drone: the standard library and the
# sockets only, so that neither end brings the other its dependencies. Position-independent, to go
# into a plugin.
add_library(quadrille-sim-link STATIC
    src/services/step_channel.cpp
    src/services/step_server.cpp
    src/services/unix_step_transport.cpp
    src/types/sticks_state.cpp
    src/utilities/step_socket_name.cpp
)
set_target_properties(quadrille-sim-link PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(quadrille-sim-link PUBLIC include)
target_link_libraries(quadrille-sim-link PRIVATE quadrille-warnings)

# The end of the drone: nothing of Gazebo in it.
add_library(quadrille-sim STATIC
    src/services/exact_state_telemetry.cpp
    src/services/sim_baro_backend.cpp
    src/services/sim_esc_backend.cpp
    src/services/sim_imu_backend.cpp
    src/services/sim_manager.cpp
    src/utilities/describe.cpp
)
target_include_directories(quadrille-sim PUBLIC include PRIVATE src)
target_link_libraries(quadrille-sim
    PUBLIC
        quadrille-sim-link quadrille-imu quadrille-baro quadrille-esc quadrille-telemetry
        act_ao act_foundation act_timer
    PRIVATE quadrille-attitude quadrille-warnings
)

# The end of Gazebo of the link: the plugin that the model of the drone names (gazebo/), found by
# GZ_SIM_SYSTEM_PLUGIN_PATH.
add_library(quadrille-sim-plugin SHARED
    src/gazebo/barometer.cpp
    src/gazebo/drone_sensors.cpp
    src/gazebo/drone_state.cpp
    src/gazebo/lockstep_plugin.cpp
    src/gazebo/pressure_at.cpp
    src/gazebo/sticks_message.cpp
    src/gazebo/sticks_publisher.cpp
)
target_include_directories(quadrille-sim-plugin PRIVATE src)
target_link_libraries(quadrille-sim-plugin PRIVATE
    quadrille-sim-link quadrille-warnings
    gz-common::gz-common gz-msgs::gz-msgs gz-plugin::register gz-sensors::imu
    gz-sensors::magnetometer gz-sim::gz-sim gz-transport::gz-transport sdformat::sdformat
)

# The plugins of the window of Gazebo, a library each, found by GZ_GUI_PLUGIN_PATH: gz-gui looks for
# the QML of a plugin in its resources, under the name of its library, and gives the plugin to it as
# this name after a "_". So the library, the QML file and the prefix have one name, which QML must
# take as an identifier.
add_library(quadrille-sim-sticks-panel SHARED
    src/gazebo/sticks_message.cpp
    src/window/stick_texts.cpp
    src/window/sticks_panel.cpp
    src/window/sticks_panel.hpp
)
set_target_properties(quadrille-sim-sticks-panel PROPERTIES AUTOMOC ON OUTPUT_NAME SticksPanel)
qt_add_resources(quadrille-sim-sticks-panel sticks_panel_qml
    PREFIX /SticksPanel BASE src/window FILES src/window/SticksPanel.qml
)
target_include_directories(quadrille-sim-sticks-panel PRIVATE src)
target_link_libraries(quadrille-sim-sticks-panel PRIVATE
    quadrille-sim-link quadrille-warnings
    gz-common::gz-common gz-gui::gz-gui gz-msgs::gz-msgs gz-plugin::register
    gz-transport::gz-transport Qt6::Quick
)

add_library(quadrille-sim-chase-camera SHARED
    src/window/chase_camera.cpp
    src/window/chase_camera.hpp
    src/window/chase_view.cpp
)
set_target_properties(quadrille-sim-chase-camera PROPERTIES AUTOMOC ON OUTPUT_NAME ChaseCamera)
qt_add_resources(quadrille-sim-chase-camera chase_camera_qml
    PREFIX /ChaseCamera BASE src/window FILES src/window/ChaseCamera.qml
)
target_include_directories(quadrille-sim-chase-camera PRIVATE src)
target_link_libraries(quadrille-sim-chase-camera PRIVATE
    quadrille-warnings
    gz-common::gz-common gz-gui::gz-gui gz-math::gz-math gz-plugin::register
    gz-rendering::gz-rendering Qt6::Quick
)

quadrille_unit_test(sim-tests
    SOURCES
        ${PROJECT_SOURCE_DIR}/app/flight-controller/sim/stick_relay.cpp
        src/gazebo/pressure_at.cpp
        src/gazebo/sticks_message.cpp
        src/window/chase_view.cpp
        src/window/stick_texts.cpp
        tests/test_chase_view.cpp
        tests/test_describe.cpp
        tests/test_exact_state_telemetry.cpp
        tests/test_gazebo_model.cpp
        tests/test_lockstep_plugin.cpp
        tests/test_pressure_at.cpp
        tests/test_sim_baro_backend.cpp
        tests/test_sim_esc_backend.cpp
        tests/test_sim_imu_backend.cpp
        tests/test_sim_manager.cpp
        tests/test_sim_steps.cpp
        tests/test_step_active_object.cpp
        tests/test_step_server.cpp
        tests/test_step_transport.cpp
        tests/test_stick_relay.cpp
        tests/test_stick_texts.cpp
        tests/test_sticks_message.cpp
        tests/test_window_plugins.cpp
    LIBS quadrille-sim quadrille-sim-link quadrille-attitude quadrille-rc esc-check
        quadrille-diag-linux
        telemetry-test-support
        gz-gui::gz-gui gz-msgs::gz-msgs gz-rendering::gz-rendering gz-sim::gz-sim
        gz-transport::gz-transport sdformat::sdformat Qt6::Quick
)
# The relay of the sticks is a part of the simulated drone, which has no tests of its own.
target_include_directories(sim-tests PRIVATE
    src ../baro/tests ../diag/tests ../imu/tests
    ${PROJECT_SOURCE_DIR}/app/flight-controller/sim
)
target_compile_definitions(sim-tests PRIVATE
    QUADRILLE_QUAD_SDF="${CMAKE_CURRENT_SOURCE_DIR}/gazebo/quad/model.sdf"
    QUADRILLE_GAZEBO_MODELS="${CMAKE_CURRENT_SOURCE_DIR}/gazebo"
    QUADRILLE_SIM_PLUGIN_DIR="$<TARGET_FILE_DIR:quadrille-sim-plugin>"
)
# Loaded by the Gazebo of the tests, not linked.
add_dependencies(sim-tests
    quadrille-sim-plugin quadrille-sim-chase-camera quadrille-sim-sticks-panel
)

# The SDF of the world and of the drone is valid; the plugins they name are not loaded. gz sdf
# returns 0 even when the check fails, so its answer is read; it finds the model by SDF_PATH.
add_test(NAME sim-gazebo-sdf
    COMMAND gz sdf --check ${CMAKE_CURRENT_SOURCE_DIR}/gazebo/flight.sdf
)
set_tests_properties(sim-gazebo-sdf PROPERTIES
    ENVIRONMENT SDF_PATH=${CMAKE_CURRENT_SOURCE_DIR}/gazebo
    PASS_REGULAR_EXPRESSION "Valid\\."
    FAIL_REGULAR_EXPRESSION "Error;Warning"
)
