# led: a LED, and the sequences of flashes played on it (docs/architecture/components/led.md).
#
# quadrille-led is the same on every node. What lights the LED of one node is a target of its own
# (rules/coding-rules/cpp.md, CPP-10).

add_library(quadrille-led STATIC src/services/led_manager.cpp)
target_include_directories(quadrille-led PUBLIC include)
target_link_libraries(quadrille-led
    PUBLIC quadrille-time act_ao
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(led-tests
        SOURCES tests/test_led_manager.cpp
        LIBS quadrille-led
    )
    target_include_directories(led-tests PRIVATE tests)
endif()
