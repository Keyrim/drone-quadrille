quadrille_stm32f405_executable(flight-controller-board main.cpp)
target_link_libraries(flight-controller-board PRIVATE
    quadrille-time-stm32f405 quadrille-diag-stm32f405 quadrille-diag-ground
    quadrille-datalink-stm32f405 quadrille-uart-stm32f405 quadrille-telemetry
    quadrille-imu-stm32f405 quadrille-i2c-stm32f405 quadrille-baro quadrille-rc
    quadrille-flight quadrille-attitude quadrille-motor quadrille-esc-stm32f405 quadrille-power
    quadrille-led-stm32f405 quadrille-hmi)
target_compile_definitions(flight-controller-board
    PRIVATE QUADRILLE_DATALINK_UART_BAUD=${QUADRILLE_DATALINK_UART_BAUD})
