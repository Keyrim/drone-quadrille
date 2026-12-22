# attitude-estimation: the orientation of the drone, from the measures of imu
# (docs/architecture/components/attitude-estimation.md).
#
# quadrille-attitude-estimation is the same on every node.

add_library(quadrille-attitude-estimation STATIC
    src/services/attitude_filter.cpp
    src/services/attitude_manager.cpp
    src/types/attitude_state.cpp
    src/types/heading_state.cpp
    src/utilities/angles_of.cpp
    src/utilities/rotations.cpp
)
target_include_directories(quadrille-attitude-estimation PUBLIC include)
target_link_libraries(quadrille-attitude-estimation
    PUBLIC quadrille-imu quadrille-diag
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(attitude-estimation-tests
        SOURCES
            tests/test_angles_of.cpp
            tests/test_attitude_filter.cpp
            tests/test_attitude_manager.cpp
            tests/test_rotations.cpp
        LIBS quadrille-attitude-estimation quadrille-diag-linux
    )
    target_include_directories(attitude-estimation-tests PRIVATE tests ../diag/tests)
endif()
