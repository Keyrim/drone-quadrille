# rc: the pilot commands and the switches, from the FlySky iBUS receiver
# (docs/superpowers/specs/2026-12-15-rc-design.md).
#
# quadrille-rc is the same on every node.

add_library(quadrille-rc STATIC
    src/services/ibus_backend.cpp
    src/services/ibus_decoder.cpp
    src/services/rc_manager.cpp
    src/types/rc_state.cpp
    src/utilities/rc_scaling.cpp
)
target_include_directories(quadrille-rc PUBLIC include)
target_link_libraries(quadrille-rc
    PUBLIC quadrille-time quadrille-diag quadrille-uart quadrille-worker
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(rc-tests
        SOURCES
            tests/test_ibus_backend.cpp
            tests/test_ibus_decoder.cpp
            tests/test_rc_manager.cpp
            tests/test_rc_scaling.cpp
        LIBS quadrille-rc quadrille-time-linux quadrille-diag-linux
    )
    target_include_directories(rc-tests PRIVATE tests ../time/tests ../diag/tests ../worker/tests ../uart/tests)
endif()
