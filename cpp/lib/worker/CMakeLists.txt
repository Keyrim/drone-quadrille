# worker: the task woken by a task or by an interrupt, written once: the interface, its FreeRTOS
# version, and the fake of the tests (docs/superpowers/specs/2026-12-15-rc-design.md).
#
# quadrille-worker is headers only, the same on every node.

add_library(quadrille-worker INTERFACE)
target_include_directories(quadrille-worker INTERFACE include)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(worker-tests
        SOURCES
            tests/test_manual_worker.cpp
        LIBS quadrille-worker
    )
    target_include_directories(worker-tests PRIVATE tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The task on the flight controller board.
    add_library(quadrille-worker-stm32f405 STATIC
        src/stm32f405/freertos_worker.cpp
    )
    target_link_libraries(quadrille-worker-stm32f405
        PUBLIC quadrille-worker freertos_kernel
        PRIVATE quadrille-warnings
    )
endif()
