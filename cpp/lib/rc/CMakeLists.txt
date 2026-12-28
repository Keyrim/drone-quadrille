# rc: the pilot commands and the switches, from the FlySky iBUS receiver, or on the laptop from the
# radio plugged in by USB or from a script (docs/architecture/components/rc.md).
#
# quadrille-rc is the same on every node. The backends of the laptop are in a target of their own,
# quadrille-rc-linux, which the program links with it (rules/coding-rules/cpp.md, CPP-10).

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
    add_library(quadrille-rc-linux STATIC
        src/linux/evdev_radio_port.cpp
        src/linux/rc_sequence_yaml.cpp
        src/linux/scripted_rc_backend.cpp
        src/linux/usb_plugging.cpp
        src/linux/usb_radio_backend.cpp
        src/linux/usb_radio_channels.cpp
        src/linux/usb_radio_choice.cpp
        src/linux/usb_silence_watch.cpp
        src/linux/usb_switches.cpp
        src/linux/usb_transfers.cpp
    )
    target_link_libraries(quadrille-rc-linux
        PUBLIC quadrille-rc
        PRIVATE yaml-cpp::yaml-cpp quadrille-warnings
    )

    quadrille_unit_test(rc-tests
        SOURCES
            tests/test_ibus_backend.cpp
            tests/test_ibus_decoder.cpp
            tests/test_rc_manager.cpp
            tests/test_rc_scaling.cpp
            tests/test_rc_sequence_yaml.cpp
            tests/test_scripted_rc_backend.cpp
            tests/test_usb_plugging.cpp
            tests/test_usb_radio_backend.cpp
            tests/test_usb_radio_channels.cpp
            tests/test_usb_radio_choice.cpp
            tests/test_usb_silence_watch.cpp
            tests/test_usb_switches.cpp
            tests/test_usb_transfers.cpp
        LIBS quadrille-rc-linux quadrille-diag-linux telemetry-test-support
    )
    target_include_directories(rc-tests PRIVATE tests ../diag/tests ../uart/tests)
    # The flight sequences of the repository, which a test reads.
    target_compile_definitions(rc-tests
        PRIVATE QUADRILLE_SEQUENCES_DIR="${PROJECT_SOURCE_DIR}/sequences")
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
