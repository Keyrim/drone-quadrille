# attitude-estimation: the orientation of the drone, from the measures of imu
# (docs/architecture/components/attitude-estimation.md).
#
# quadrille-attitude-estimation is the same on every node.

add_library(quadrille-attitude-estimation STATIC
    src/services/attitude_filter.cpp
    src/services/attitude_manager.cpp
    src/types/attitude_state.cpp
    src/types/heading_state.cpp
    src/utilities/angles_of.cpp
    src/utilities/rotations.cpp
)
target_include_directories(quadrille-attitude-estimation PUBLIC include)
target_link_libraries(quadrille-attitude-estimation
    PUBLIC quadrille-imu quadrille-diag
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(attitude-estimation-tests
        SOURCES
            tests/test_angles_of.cpp
            tests/test_attitude_filter.cpp
            tests/test_attitude_manager.cpp
            tests/test_rotations.cpp
        LIBS quadrille-attitude-estimation quadrille-diag-linux
    )
    target_include_directories(attitude-estimation-tests PRIVATE tests ../diag/tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The test program of the board: the attitude from the GY-86, on RTT.
    quadrille_stm32f405_executable(attitude-board-check tests/stm32f405/main.cpp)
    target_link_libraries(attitude-board-check
        PRIVATE
            quadrille-attitude-estimation
            quadrille-imu-stm32f405
            quadrille-i2c-stm32f405
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
            stm32f405-device
    )
endif()
