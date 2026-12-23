# esc: the commands of the four motors, to the ESC by DShot.
#
# quadrille-esc is the same on every node.

add_library(quadrille-esc STATIC
    src/services/dshot_pacer.cpp
    src/services/esc_manager.cpp
    src/utilities/dshot_frame.cpp
)
target_include_directories(quadrille-esc PUBLIC include)
target_link_libraries(quadrille-esc
    PUBLIC act_os quadrille-diag
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(esc-tests
        SOURCES
            tests/test_dshot_frame.cpp
            tests/test_dshot_pacer.cpp
            tests/test_esc_manager.cpp
        LIBS quadrille-esc quadrille-diag-linux
    )
    target_include_directories(esc-tests PRIVATE tests ../diag/tests)
endif()
