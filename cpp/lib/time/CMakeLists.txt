# time: the two clocks, the countdowns, the periodic calls and the display time
# (docs/architecture/concepts.md#time).
#
# quadrille-time is the same on every node. What differs is the clock driver, one target per
# node or variant, which the program links with it (rules/coding-rules/cpp.md, CPP-10).

add_library(quadrille-time STATIC
    src/services/clock_service.cpp
    src/services/scheduled_call.cpp
    src/services/time_manager.cpp
)
target_include_directories(quadrille-time PUBLIC include)
target_link_libraries(quadrille-time
    PUBLIC act_foundation
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    find_package(Threads REQUIRED)
    add_library(quadrille-time-linux STATIC src/linux/steady_clock_driver.cpp)
    target_link_libraries(quadrille-time-linux
        PUBLIC quadrille-time Threads::Threads
        PRIVATE quadrille-warnings
    )

    quadrille_unit_test(time-tests
        SOURCES
            tests/test_steady_clock_driver.cpp
            tests/test_take_countdown.cpp
            tests/test_time_manager.cpp
            tests/test_timeout.cpp
            tests/test_timer.cpp
        LIBS quadrille-time-linux
    )
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    add_library(quadrille-time-stm32f405 STATIC
        src/stm32f405/freertos_clock_driver.cpp
        src/stm32f405/tim5_counter.cpp
    )
    target_link_libraries(quadrille-time-stm32f405
        PUBLIC quadrille-time freertos_kernel
        PRIVATE quadrille-chip-stm32f405 stm32f405-device quadrille-warnings
    )

    # The check of the driver on the board, read with a debugger:
    # lib/time/tests/stm32f405/check.gdb says how.
    quadrille_stm32f405_executable(time-board-check tests/stm32f405/main.cpp)
    target_link_libraries(time-board-check PRIVATE quadrille-time-stm32f405 stm32f405-device)
endif()

if(QUADRILLE_NODE STREQUAL "esp32c3")
    add_library(quadrille-time-esp32c3 STATIC src/esp32c3/esp_timer_clock_driver.cpp)
    target_link_libraries(quadrille-time-esp32c3
        PUBLIC quadrille-time idf::freertos idf::esp_timer
        PRIVATE quadrille-warnings
    )

    # The check of the driver on the module, run by the board check of the module.
    add_library(time-esp32c3-check STATIC tests/esp32c3/time_check.cpp)
    target_include_directories(time-esp32c3-check PUBLIC tests/esp32c3)
    target_link_libraries(time-esp32c3-check
        PUBLIC quadrille-time-esp32c3
        PRIVATE quadrille-warnings
    )
endif()
