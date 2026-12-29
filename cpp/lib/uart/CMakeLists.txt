# uart: the UART pieces shared by the components that read or write a USART of the board: the ring
# of bytes, the cut of a ring the DMA wrote, the divider of the baud, and the interfaces of a port
# (docs/architecture/components/uart.md).
#
# quadrille-uart is the same on every node. The port of a board is one target per node, which the
# program links with it (rules/coding-rules/cpp.md, CPP-10).

add_library(quadrille-uart STATIC
    src/services/byte_ring.cpp
    src/services/send_queue.cpp
    src/utilities/ring_read.cpp
    src/utilities/usart_divider.cpp
)
target_include_directories(quadrille-uart PUBLIC include)
target_link_libraries(quadrille-uart PRIVATE quadrille-warnings)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(uart-tests
        SOURCES
            tests/test_byte_ring.cpp
            tests/test_fake_uart_port.cpp
            tests/test_ring_read.cpp
            tests/test_send_queue.cpp
            tests/test_usart_divider.cpp
        LIBS quadrille-uart
    )
    target_include_directories(uart-tests PRIVATE tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The USARTs of the flight controller board, through the DMA, and their interrupt handlers,
    # which a program that makes a port links with it. FreeRTOS for its critical sections and the
    # priority of the interrupts.
    add_library(quadrille-uart-stm32f405 STATIC
        src/stm32f405/usart_port.cpp
        src/stm32f405/usart_resources.cpp
    )
    target_link_libraries(quadrille-uart-stm32f405
        PUBLIC quadrille-uart
        PRIVATE quadrille-chip-stm32f405 stm32f405-device freertos_kernel quadrille-warnings
    )
endif()
