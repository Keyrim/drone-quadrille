# power: the voltage of the battery, from the reports of the ESC, published
# (docs/architecture/components/power.md).
#
# quadrille-power is the same on every node.

add_library(quadrille-power STATIC
    src/services/power_manager.cpp
    src/utilities/battery_voltage.cpp
)
target_include_directories(quadrille-power PUBLIC include)
target_link_libraries(quadrille-power
    PUBLIC quadrille-time quadrille-diag quadrille-esc quadrille-telemetry act_ao
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(power-tests
        SOURCES
            tests/test_battery_voltage.cpp
            tests/test_power_manager.cpp
        LIBS quadrille-power quadrille-diag-linux telemetry-test-support
    )
    target_include_directories(power-tests
        PRIVATE tests ../diag/tests ../esc/tests ../uart/tests)
endif()
