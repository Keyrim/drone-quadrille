# led: a LED, and the sequences of flashes played on it (docs/architecture/components/led.md).
#
# quadrille-led is the same on every node. What lights the LED of one node is a target of its own
# (rules/coding-rules/cpp.md, CPP-10).

add_library(quadrille-led STATIC src/services/led_manager.cpp)
target_include_directories(quadrille-led PUBLIC include)
target_link_libraries(quadrille-led
    PUBLIC quadrille-time act_ao
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(led-tests
        SOURCES tests/test_led_manager.cpp
        LIBS quadrille-led
    )
    target_include_directories(led-tests PRIVATE tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The LEDs of the flight controller board, on PC13 and PC14.
    add_library(quadrille-led-stm32f405 STATIC
        src/stm32f405/gpio_led_backend.cpp
    )
    target_link_libraries(quadrille-led-stm32f405
        PUBLIC quadrille-led
        PRIVATE stm32f405-device quadrille-warnings
    )

    # The test program of the board: each sequence on each of the two pins, named on RTT.
    quadrille_stm32f405_executable(led-board-check tests/stm32f405/main.cpp)
    target_link_libraries(led-board-check
        PRIVATE
            quadrille-led-stm32f405
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
    )
endif()
