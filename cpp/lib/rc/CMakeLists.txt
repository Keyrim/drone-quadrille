# rc: the pilot commands and the switches, from the FlySky iBUS receiver
# (docs/architecture/components/rc.md).
#
# quadrille-rc is the same on every node.

add_library(quadrille-rc STATIC
    src/services/ibus_backend.cpp
    src/services/ibus_decoder.cpp
    src/services/rc_manager.cpp
    src/types/rc_state.cpp
    src/utilities/rc_scaling.cpp
)
target_include_directories(quadrille-rc PUBLIC include)
target_link_libraries(quadrille-rc
    PUBLIC quadrille-time quadrille-diag quadrille-uart quadrille-telemetry act_ao
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(rc-tests
        SOURCES
            tests/test_ibus_backend.cpp
            tests/test_ibus_decoder.cpp
            tests/test_rc_manager.cpp
            tests/test_rc_scaling.cpp
        LIBS quadrille-rc quadrille-diag-linux telemetry-test-support
    )
    target_include_directories(rc-tests PRIVATE tests ../diag/tests ../uart/tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The test program of the board: rc alone, on UART4, on RTT.
    quadrille_stm32f405_executable(rc-board-check tests/stm32f405/main.cpp)
    target_link_libraries(rc-board-check
        PRIVATE
            quadrille-rc
            quadrille-uart-stm32f405
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
            stm32f405-device
            telemetry-test-support
    )
endif()
