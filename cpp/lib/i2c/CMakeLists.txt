# i2c: the I2C bus, a library of drivers with no manager.
#
# quadrille-i2c is the same on every node: the interface of a bus and the timing of its fast mode.
# The driver of a bus is one target per node, which the program links with it
# (rules/coding-rules/cpp.md, CPP-10).

add_library(quadrille-i2c STATIC
    src/types/transfer_result.cpp
    src/utilities/fast_mode.cpp
)
target_include_directories(quadrille-i2c PUBLIC include)
target_link_libraries(quadrille-i2c PRIVATE quadrille-warnings)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(i2c-tests
        SOURCES
            tests/test_fast_mode.cpp
        LIBS quadrille-i2c
    )
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The bus of the flight controller board: I2C1, on DMA 1. FreeRTOS for its configuration only:
    # the priority of the interrupts.
    add_library(quadrille-i2c-stm32f405 STATIC src/stm32f405/i2c1_bus.cpp)
    target_link_libraries(quadrille-i2c-stm32f405
        PUBLIC quadrille-i2c
        PRIVATE stm32f405-device freertos_kernel quadrille-warnings
    )
endif()
