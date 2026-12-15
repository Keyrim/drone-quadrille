# chip: what the chip of a node gives its drivers, a library of drivers with no manager
# (docs/architecture/components/chip.md).
#
# quadrille-chip is the same on every node: the computation of the clocks of the buses, unit tested
# on the laptop. What holds for one chip only, the reading of its registers and the address its DMA
# takes, is one target per node, which the drivers of that node link (rules/coding-rules/cpp.md,
# CPP-10).

add_library(quadrille-chip STATIC src/utilities/apb_clock.cpp)
target_include_directories(quadrille-chip PUBLIC include)
target_link_libraries(quadrille-chip PRIVATE quadrille-warnings)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(chip-tests
        SOURCES tests/test_apb_clock.cpp
        LIBS quadrille-chip
    )
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The clocks of the STM32F405, read from its registers, and the address its DMA takes.
    add_library(quadrille-chip-stm32f405 STATIC
        src/stm32f405/apb_clocks.cpp
        src/stm32f405/dma_address.cpp
    )
    target_link_libraries(quadrille-chip-stm32f405
        PUBLIC quadrille-chip
        PRIVATE stm32f405-device quadrille-warnings
    )
endif()
