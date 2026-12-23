# esc: the commands of the four motors, to the ESC by DShot.
#
# quadrille-esc is the same on every node.

add_library(quadrille-esc STATIC
    src/services/dshot_pacer.cpp
    src/utilities/dshot_frame.cpp
)
target_include_directories(quadrille-esc PUBLIC include)
target_link_libraries(quadrille-esc PUBLIC act_os PRIVATE quadrille-warnings)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(esc-tests
        SOURCES
            tests/test_dshot_frame.cpp
            tests/test_dshot_pacer.cpp
        LIBS quadrille-esc
    )
endif()
