# motor: the thrust wanted of each motor, by its place on the drone, turned into the commands of
# the outputs of esc.
#
# quadrille-motor is the same on every node.

add_library(quadrille-motor STATIC
    src/services/motor_manager.cpp
    src/utilities/thrust_curve.cpp
)
target_include_directories(quadrille-motor PUBLIC include)
target_link_libraries(quadrille-motor
    PUBLIC quadrille-esc
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(motor-tests
        SOURCES
            tests/test_motor_config.cpp
            tests/test_motor_manager.cpp
            tests/test_thrust_curve.cpp
        LIBS quadrille-motor quadrille-diag-linux
    )
    target_include_directories(motor-tests PRIVATE ../diag/tests ../esc/tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The test program of the board: each motor of the drone turned by its place, by a key, on RTT,
    # which gives the key too.
    quadrille_stm32f405_executable(motor-board-check tests/stm32f405/main.cpp)
    target_link_libraries(motor-board-check
        PRIVATE
            quadrille-motor
            quadrille-esc-stm32f405
            esc-check
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
            segger-rtt
    )
endif()
