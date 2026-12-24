# The test programs of the laptop, built with every target of the linux preset and run by hand
# (docs/process/tests.md).

# One node of datalink over UDP on the port of the discovery, which tells the nodes it finds.
quadrille_linux_executable(discovery-check discovery_check.cpp)
target_link_libraries(discovery-check PRIVATE
    quadrille-time-linux quadrille-diag-linux quadrille-datalink-linux)
target_compile_definitions(discovery-check
    PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})

# The ground end of the speed test of the whole link, on the path of speed_test_settings.hpp.
quadrille_linux_executable(ground-speed-check ground_speed_check_main.cpp)
target_link_libraries(ground-speed-check PRIVATE datalink-linux-check)
target_compile_definitions(ground-speed-check
    PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})

# The ground of the checks of telemetry, against telemetry-sim-check or the board's
# telemetry-board-check: it sets the configurations, cuts its link, and checks every row.
quadrille_linux_executable(telemetry-ground-check telemetry_ground_check_main.cpp)
target_link_libraries(telemetry-ground-check PRIVATE telemetry-linux-check)
target_compile_definitions(telemetry-ground-check
    PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})

# The drone of the checks of telemetry on the laptop: the groups of the check, published each
# millisecond, until a signal.
quadrille_linux_executable(telemetry-sim-check telemetry_sim_check_main.cpp)
target_link_libraries(telemetry-sim-check PRIVATE telemetry-linux-check)
target_compile_definitions(telemetry-sim-check
    PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})

# The attitude of the drone of Gazebo, estimated from its sensors, against the exact one.
quadrille_linux_executable(attitude-sim-check attitude_sim_check_main.cpp)
target_link_libraries(attitude-sim-check PRIVATE
    attitude-check quadrille-sim quadrille-esc quadrille-motor quadrille-imu quadrille-baro
    quadrille-attitude quadrille-time-linux quadrille-diag-linux telemetry-test-support)

# Each motor of the drone of Gazebo turned by its place, and the motor cut, checked on the speeds
# of the rotors.
quadrille_linux_executable(motor-sim-check motor_sim_check_main.cpp rotor_watch.cpp)
target_link_libraries(motor-sim-check PRIVATE
    esc-check motor-check quadrille-sim quadrille-esc quadrille-motor quadrille-time-linux
    quadrille-diag-linux)

# The drone of Gazebo flown by a script, with the components of flight-controller-sim, each phase
# graded on the rates, the rotors and the height.
quadrille_linux_executable(flight-sim-check
    flight_sim_check_main.cpp command_watch.cpp flight_recorder.cpp rotor_watch.cpp
    scripted_rc_backend.cpp)
target_link_libraries(flight-sim-check PRIVATE
    flight-check flight-controller-sim-components quadrille-sim quadrille-attitude quadrille-rc
    quadrille-time-linux quadrille-diag-linux telemetry-test-support)

# The radio plugged in by USB: its raw inputs, its channels and its commands, ten times a second,
# until a signal.
quadrille_linux_executable(rc-usb-check rc_usb_check_main.cpp)
target_link_libraries(rc-usb-check PRIVATE
    quadrille-rc-linux quadrille-time-linux quadrille-diag-linux)
