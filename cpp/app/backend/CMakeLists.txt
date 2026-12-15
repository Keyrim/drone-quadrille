quadrille_linux_executable(backend main.cpp)
target_link_libraries(backend PRIVATE
    quadrille-time-linux quadrille-diag-linux quadrille-diag-ground quadrille-datalink-linux
    quadrille-telemetry-ground)
target_compile_definitions(backend PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})
