# flight: arms the drone and cuts its motors, and turns the sticks into the rates or the angles
# that attitude controls (docs/architecture/components/flight.md).
#
# quadrille-flight is the same on every node.

add_library(quadrille-flight STATIC
    src/services/arming_conditions.cpp
    src/services/flight_actions.cpp
    src/services/flight_inbox.cpp
    src/services/flight_manager.cpp
    src/services/pilot_reference.cpp
    src/utilities/setpoint_of.cpp
)
target_include_directories(quadrille-flight PUBLIC include)
target_link_libraries(quadrille-flight
    PUBLIC quadrille-attitude quadrille-motor quadrille-rc quadrille-diag quadrille-telemetry
        quadrille-time act_ao act_os boost-sml
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    # The scripted flight of the check in simulation, and what grades it.
    add_library(flight-check STATIC tests/check/flight_grading.cpp)
    target_include_directories(flight-check PUBLIC tests/check)
    target_link_libraries(flight-check
        PUBLIC quadrille-imu quadrille-esc quadrille-rc
        PRIVATE quadrille-warnings
    )

    quadrille_unit_test(flight-tests
        SOURCES
            tests/test_arming_conditions.cpp
            tests/test_flight_grading.cpp
            tests/test_flight_inbox.cpp
            tests/test_flight_manager.cpp
            tests/test_flight_threads.cpp
            tests/test_pilot_reference.cpp
            tests/test_setpoint_of.cpp
        LIBS flight-check quadrille-flight quadrille-diag-linux telemetry-test-support
    )
    target_include_directories(flight-tests PRIVATE ../attitude/tests ../diag/tests ../esc/tests)
endif()
