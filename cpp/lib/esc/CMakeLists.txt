# esc: the commands of the four motors, to the ESC by DShot.
#
# quadrille-esc is the same on every node. The backend of a board is one target per node, which the
# program links with it (rules/coding-rules/cpp.md, CPP-10).

add_library(quadrille-esc STATIC
    src/services/dshot_pacer.cpp
    src/services/dshot_request.cpp
    src/services/esc_manager.cpp
    src/services/esc_report_line.cpp
    src/utilities/dshot_frame.cpp
    src/utilities/esc_answer_decoder.cpp
)
target_include_directories(quadrille-esc PUBLIC include)
target_link_libraries(quadrille-esc
    PUBLIC act_os quadrille-diag quadrille-uart
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux" OR QUADRILLE_NODE STREQUAL "stm32f405")
    # What the test programs share: the test sequence of the motors, the same on the board and in
    # simulation, and the rule of the keys of a bench.
    add_library(esc-check STATIC
        tests/check/bench_keys.cpp
        tests/check/motor_sequence.cpp
    )
    target_include_directories(esc-check PUBLIC tests/check)
    target_link_libraries(esc-check
        PUBLIC quadrille-esc
        PRIVATE quadrille-warnings
    )
endif()

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(esc-tests
        SOURCES
            tests/test_bench_keys.cpp
            tests/test_dshot_frame.cpp
            tests/test_dshot_pacer.cpp
            tests/test_dshot_request.cpp
            tests/test_esc_answer_decoder.cpp
            tests/test_esc_manager.cpp
            tests/test_esc_report_line.cpp
            tests/test_motor_sequence.cpp
        LIBS quadrille-esc esc-check quadrille-diag-linux
    )
    target_include_directories(esc-tests PRIVATE tests ../diag/tests ../uart/tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The four outputs of the flight controller board, by TIM3 and the DMA, and their interrupt
    # handlers, which a program that makes the backend links with it. FreeRTOS for its critical
    # sections and the priority of the interrupts.
    add_library(quadrille-esc-stm32f405 STATIC src/stm32f405/tim3_dshot_backend.cpp)
    target_link_libraries(quadrille-esc-stm32f405
        PUBLIC quadrille-esc
        PRIVATE quadrille-chip-stm32f405 stm32f405-device freertos_kernel quadrille-warnings
    )

    # The test program of the board: each output of the ESC turned by a key, and its telemetry
    # read, on RTT, which gives the keys too.
    quadrille_stm32f405_executable(esc-board-check tests/stm32f405/main.cpp)
    target_link_libraries(esc-board-check
        PRIVATE
            quadrille-esc-stm32f405
            esc-check
            quadrille-time-stm32f405
            quadrille-uart-stm32f405
            quadrille-diag-stm32f405
            segger-rtt
            stm32f405-device
    )
endif()
