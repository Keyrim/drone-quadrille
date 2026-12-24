# flight: arms the drone and cuts its motors, and turns the sticks into the rates that attitude
# controls (docs/architecture/components/flight.md).
#
# quadrille-flight is the same on every node.

add_library(quadrille-flight STATIC
    src/services/flight_manager.cpp
    src/utilities/setpoint_of.cpp
)
target_include_directories(quadrille-flight PUBLIC include)
target_link_libraries(quadrille-flight
    PUBLIC quadrille-attitude quadrille-motor quadrille-rc quadrille-diag quadrille-telemetry
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(flight-tests
        SOURCES
            tests/test_flight_manager.cpp
            tests/test_setpoint_of.cpp
        LIBS quadrille-flight quadrille-diag-linux telemetry-test-support
    )
    target_include_directories(flight-tests PRIVATE ../attitude/tests ../diag/tests ../esc/tests)
endif()
