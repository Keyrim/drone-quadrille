# baro: the barometer, read at each beat of the flight through a state machine that starts it,
# watches it and recovers it (docs/architecture/components/baro.md).
#
# quadrille-baro is the same on every node.

add_library(quadrille-baro STATIC
    src/services/baro_manager.cpp
    src/services/baro_state_machine.cpp
    src/services/bmp581_backend.cpp
    src/types/baro_state.cpp
    src/types/baro_step.cpp
    src/types/step_result.cpp
)
target_include_directories(quadrille-baro PUBLIC include)
target_link_libraries(quadrille-baro
    PUBLIC quadrille-time quadrille-diag quadrille-i2c quadrille-telemetry act_ao
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(baro-tests
        SOURCES
            tests/test_baro_manager.cpp
            tests/test_bmp581_backend.cpp
            tests/test_baro_state_machine.cpp
        LIBS quadrille-baro quadrille-diag-linux telemetry-test-support
    )
    target_include_directories(baro-tests PRIVATE tests ../diag/tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The test program of the board: imu and baro together on the shared I2C1 bus, on RTT.
    quadrille_stm32f405_executable(baro-board-check tests/stm32f405/main.cpp)
    target_link_libraries(baro-board-check
        PRIVATE
            quadrille-baro
            quadrille-imu-stm32f405
            quadrille-i2c-stm32f405
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
            stm32f405-device
            telemetry-test-support
    )
endif()
