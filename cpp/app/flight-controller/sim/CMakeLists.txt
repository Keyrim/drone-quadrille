# The components of the simulated drone, wired to the steps of the simulation.
add_library(flight-controller-sim-components STATIC flight_components.cpp)
target_include_directories(flight-controller-sim-components PUBLIC .)
target_link_libraries(flight-controller-sim-components
    PUBLIC
        quadrille-sim quadrille-esc quadrille-motor quadrille-imu quadrille-baro quadrille-attitude
        quadrille-flight quadrille-rc quadrille-time quadrille-diag quadrille-telemetry
    PRIVATE quadrille-warnings
)

quadrille_linux_executable(flight-controller-sim main.cpp)
target_link_libraries(flight-controller-sim PRIVATE
    flight-controller-sim-components
    quadrille-sim quadrille-attitude quadrille-rc-linux quadrille-time-linux quadrille-diag-linux
    quadrille-diag-ground quadrille-datalink-linux quadrille-telemetry)
target_compile_definitions(flight-controller-sim PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})
