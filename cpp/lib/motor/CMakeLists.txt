# motor: the thrust wanted of each motor, by its place on the drone, turned into the commands of
# the outputs of esc.
#
# quadrille-motor is the same on every node.

add_library(quadrille-motor STATIC
    src/utilities/thrust_curve.cpp
)
target_include_directories(quadrille-motor PUBLIC include)
target_link_libraries(quadrille-motor
    PUBLIC quadrille-esc
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(motor-tests
        SOURCES
            tests/test_motor_config.cpp
            tests/test_thrust_curve.cpp
        LIBS quadrille-motor
    )
endif()
