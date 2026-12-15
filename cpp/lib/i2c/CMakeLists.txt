# i2c: the I2C bus, a library of drivers with no manager.
#
# quadrille-i2c is the same on every node: the interface of a bus and the timing of its fast mode.
# The driver of a bus is one target per node, which the program links with it
# (rules/coding-rules/cpp.md, CPP-10).

add_library(quadrille-i2c STATIC
    src/types/transfer_result.cpp
    src/utilities/fast_mode.cpp
)
target_sources(quadrille-i2c PRIVATE
    src/services/i2c_bus_port.cpp
    src/services/shared_i2c_bus.cpp
)
target_include_directories(quadrille-i2c PUBLIC include)
target_link_libraries(quadrille-i2c PRIVATE quadrille-warnings)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(i2c-tests
        SOURCES
            tests/test_fast_mode.cpp
            tests/test_shared_i2c_bus.cpp
        LIBS quadrille-i2c
    )
    target_include_directories(i2c-tests PRIVATE tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The bus of the flight controller board: I2C1, on DMA 1. FreeRTOS for its configuration only:
    # the priority of the interrupts.
    add_library(quadrille-i2c-stm32f405 STATIC src/stm32f405/i2c1_bus.cpp)
    target_sources(quadrille-i2c-stm32f405 PRIVATE src/stm32f405/basepri_bus_guard.cpp)
    target_link_libraries(quadrille-i2c-stm32f405
        PUBLIC quadrille-i2c
        PRIVATE quadrille-chip-stm32f405 stm32f405-device freertos_kernel quadrille-warnings
    )
endif()
