# hmi: what the drone shows by itself, the state of the flight on its LED
# (docs/architecture/components/hmi.md). The same on every node.

add_library(quadrille-hmi STATIC
    src/services/hmi_manager.cpp
    src/utilities/led_sequence_of.cpp
)
target_include_directories(quadrille-hmi PUBLIC include)
target_link_libraries(quadrille-hmi
    PUBLIC quadrille-flight quadrille-led
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(hmi-tests
        SOURCES
            tests/test_hmi_manager.cpp
            tests/test_led_sequence_of.cpp
        LIBS quadrille-hmi
    )
    target_include_directories(hmi-tests PRIVATE ../led/tests)
endif()
