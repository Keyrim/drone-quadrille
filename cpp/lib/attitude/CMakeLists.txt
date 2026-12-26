# attitude: the orientation of the drone, from the measures of imu, and the control of its rates
# (docs/architecture/components/attitude.md).
#
# quadrille-attitude is the same on every node.

add_library(quadrille-attitude STATIC
    src/services/attitude_estimator.cpp
    src/services/attitude_manager.cpp
    src/services/complementary_filter.cpp
    src/services/error_covariance.cpp
    src/services/kalman_filter.cpp
    src/services/observed_angles.cpp
    src/services/rate_controller.cpp
    src/services/tracked_orientation.cpp
    src/types/attitude_state.cpp
    src/types/heading_state.cpp
    src/utilities/angles_of.cpp
    src/utilities/mix.cpp
    src/utilities/rates_towards.cpp
    src/utilities/rotations.cpp
)
target_include_directories(quadrille-attitude PUBLIC include)
target_link_libraries(quadrille-attitude
    PUBLIC quadrille-imu quadrille-motor quadrille-diag quadrille-time quadrille-telemetry act_ao
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    # What compares the attitude with the exact one, for the check in simulation, and the replay of
    # a recorded flight.
    add_library(attitude-check STATIC
        tests/check/attitude_comparison.cpp
        tests/check/filter_replay.cpp
        tests/check/recorded_flight.cpp
    )
    target_include_directories(attitude-check PUBLIC tests/check)
    target_link_libraries(attitude-check
        PUBLIC quadrille-attitude
        PRIVATE quadrille-warnings
    )

    quadrille_unit_test(attitude-tests
        SOURCES
            tests/test_angles_of.cpp
            tests/test_attitude_comparison.cpp
            tests/test_attitude_estimator.cpp
            tests/test_attitude_manager.cpp
            tests/test_attitude_threads.cpp
            tests/test_complementary_filter.cpp
            tests/test_error_covariance.cpp
            tests/test_filter_replay.cpp
            tests/test_kalman_filter.cpp
            tests/test_mix.cpp
            tests/test_rate_controller.cpp
            tests/test_rates_towards.cpp
            tests/test_recorded_flight.cpp
            tests/test_rotations.cpp
            tests/test_tracked_orientation.cpp
        LIBS attitude-check esc-check quadrille-attitude quadrille-diag-linux telemetry-test-support
    )
    target_include_directories(attitude-tests PRIVATE tests ../diag/tests ../esc/tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The test program of the board: the attitude from the GY-86, on RTT.
    quadrille_stm32f405_executable(attitude-board-check tests/stm32f405/main.cpp)
    target_link_libraries(attitude-board-check
        PRIVATE
            quadrille-attitude
            esc-check
            quadrille-imu-stm32f405
            quadrille-i2c-stm32f405
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
            stm32f405-device
            telemetry-test-support
    )
endif()
