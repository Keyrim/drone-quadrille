# The components of the simulated drone, wired to the steps of the simulation.
add_library(flight-controller-sim-components STATIC
    attitude_relay.cpp flight_components.cpp stick_relay.cpp)
target_include_directories(flight-controller-sim-components PUBLIC .)
target_link_libraries(flight-controller-sim-components
    PUBLIC
        quadrille-sim quadrille-esc quadrille-motor quadrille-imu quadrille-baro quadrille-attitude
        quadrille-flight quadrille-rc quadrille-time quadrille-diag quadrille-telemetry
    PRIVATE quadrille-warnings
)

# The simulated drone, whole but for its pilot, which each program gives.
add_library(flight-controller-sim-body STATIC flying_filter.cpp simulated_drone.cpp)
target_include_directories(flight-controller-sim-body PUBLIC .)
target_link_libraries(flight-controller-sim-body
    PUBLIC quadrille-rc quadrille-time quadrille-diag
    PRIVATE
        flight-controller-sim-components
        quadrille-sim quadrille-attitude quadrille-time-linux quadrille-diag-linux
        quadrille-diag-ground quadrille-datalink-linux quadrille-telemetry quadrille-warnings
)
target_compile_definitions(flight-controller-sim-body PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})

quadrille_linux_executable(flight-controller-sim main.cpp)
target_link_libraries(flight-controller-sim PRIVATE flight-controller-sim-body quadrille-rc-linux)
