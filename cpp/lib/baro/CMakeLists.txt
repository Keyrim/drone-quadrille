# baro: the barometer, read at each beat of the flight through a state machine that starts it,
# watches it and recovers it (docs/superpowers/specs/2026-12-13-baro-design.md).
#
# quadrille-baro is the same on every node.

add_library(quadrille-baro STATIC
    src/services/baro_manager.cpp
    src/services/baro_state_machine.cpp
    src/services/bmp581_backend.cpp
    src/types/baro_state.cpp
    src/types/baro_step.cpp
    src/types/step_result.cpp
)
target_include_directories(quadrille-baro PUBLIC include)
target_link_libraries(quadrille-baro
    PUBLIC quadrille-time quadrille-diag quadrille-i2c
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(baro-tests
        SOURCES
            tests/test_baro_manager.cpp
            tests/test_bmp581_backend.cpp
            tests/test_baro_state_machine.cpp
        LIBS quadrille-baro quadrille-time-linux quadrille-diag-linux
    )
    target_include_directories(baro-tests PRIVATE tests ../time/tests ../diag/tests)
endif()
