quadrille_linux_executable(flight-controller-sim main.cpp)
target_link_libraries(flight-controller-sim PRIVATE
    quadrille-sim quadrille-esc quadrille-motor quadrille-imu quadrille-baro quadrille-attitude
    quadrille-time-linux quadrille-diag-linux quadrille-diag-ground quadrille-datalink-linux
    quadrille-telemetry)
target_compile_definitions(flight-controller-sim PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})
