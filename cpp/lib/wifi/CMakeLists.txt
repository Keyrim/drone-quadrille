# wifi: the connection of a node to the Wi-Fi network (docs/architecture/components/wifi.md).
#
# quadrille-wifi is the same on every node. What differs is the driver of the chip, one target per
# node, which the program links with it (rules/coding-rules/cpp.md, CPP-10); the Wi-Fi module's
# comes with the next step.

add_library(quadrille-wifi STATIC src/services/wifi_manager.cpp)
target_include_directories(quadrille-wifi PUBLIC include)
target_link_libraries(quadrille-wifi
    PUBLIC quadrille-time quadrille-diag act_foundation
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(wifi-tests
        SOURCES tests/test_wifi_manager.cpp
        LIBS quadrille-wifi quadrille-time-linux quadrille-diag-linux
    )
    # The manual clock of the tests of time and the capture sink of the tests of diag.
    target_include_directories(wifi-tests PRIVATE ../time/tests ../diag/tests)
endif()
