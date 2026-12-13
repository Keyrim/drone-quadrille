# imu: the inertial sensors, read at each data ready through a state machine that starts them,
# watches them and recovers them (docs/superpowers/specs/2026-12-13-imu-design.md).
#
# quadrille-imu is the same on every node.

add_library(quadrille-imu STATIC
    src/services/gy86_backend.cpp
    src/services/imu_manager.cpp
    src/services/imu_state_machine.cpp
    src/types/imu_state.cpp
    src/types/imu_step.cpp
    src/types/step_result.cpp
)
target_include_directories(quadrille-imu PUBLIC include)
target_link_libraries(quadrille-imu
    PUBLIC quadrille-time quadrille-diag quadrille-i2c
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(imu-tests
        SOURCES
            tests/test_gy86_backend.cpp
            tests/test_imu_manager.cpp
            tests/test_imu_state_machine.cpp
        LIBS quadrille-imu quadrille-time-linux quadrille-diag-linux
    )
    target_include_directories(imu-tests PRIVATE tests ../time/tests ../diag/tests)
endif()
