# time: the clocks of the components, timer managers of act_timer, and the display time
# (docs/architecture/components/time.md).
#
# quadrille-time is the same on every node. What differs is in a target per node, which the program
# links with it (rules/coding-rules/cpp.md, CPP-10): the display offset given by the OS on the
# laptop, the timer manager of TIM5 on the flight controller board.

add_library(quadrille-time STATIC src/services/time_manager.cpp)
target_include_directories(quadrille-time PUBLIC include)
target_link_libraries(quadrille-time
    PUBLIC act_foundation act_timer
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    add_library(quadrille-time-linux STATIC src/linux/display_offset_from_os.cpp)
    target_link_libraries(quadrille-time-linux
        PUBLIC quadrille-time
        PRIVATE quadrille-warnings
    )

    quadrille_unit_test(time-tests
        SOURCES
            tests/test_display_offset_from_os.cpp
            tests/test_time_manager.cpp
        LIBS quadrille-time-linux
    )
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    add_library(quadrille-time-stm32f405 STATIC
        src/stm32f405/tim5_counter.cpp
        src/stm32f405/tim5_timer_manager.cpp
    )
    target_link_libraries(quadrille-time-stm32f405
        PUBLIC quadrille-time freertos_kernel act_timer
        PRIVATE quadrille-chip-stm32f405 stm32f405-device quadrille-warnings
    )

    # The check of the timer manager of the board, read with a debugger:
    # lib/time/tests/stm32f405/check.gdb says how.
    quadrille_stm32f405_executable(time-board-check tests/stm32f405/main.cpp)
    target_link_libraries(time-board-check PRIVATE quadrille-time-stm32f405 stm32f405-device)
endif()

if(QUADRILLE_NODE STREQUAL "esp32c3")
    # The check of the timer manager of the module, run by the board check of the module.
    add_library(time-esp32c3-check STATIC tests/esp32c3/time_check.cpp)
    target_include_directories(time-esp32c3-check PUBLIC tests/esp32c3)
    target_link_libraries(time-esp32c3-check
        PUBLIC act_timer
        PRIVATE quadrille-warnings
    )
endif()
