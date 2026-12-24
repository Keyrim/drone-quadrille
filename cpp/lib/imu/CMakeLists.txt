# imu: the inertial sensors, read at each data ready through a state machine that starts them,
# watches them and recovers them (docs/architecture/components/imu.md).
#
# quadrille-imu is the same on every node.

add_library(quadrille-imu STATIC
    src/services/gy86_backend.cpp
    src/services/imu_correction.cpp
    src/services/imu_manager.cpp
    src/services/imu_state_machine.cpp
    src/types/compass_state.cpp
    src/types/imu_state.cpp
    src/types/imu_step.cpp
    src/types/step_result.cpp
)
target_include_directories(quadrille-imu PUBLIC include)
target_link_libraries(quadrille-imu
    PUBLIC quadrille-time quadrille-diag quadrille-i2c quadrille-telemetry act_ao
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(imu-tests
        SOURCES
            tests/test_gy86_backend.cpp
            tests/test_imu_correction.cpp
            tests/test_imu_manager.cpp
            tests/test_imu_state_machine.cpp
        LIBS quadrille-imu quadrille-diag-linux telemetry-test-support
    )
    target_include_directories(imu-tests PRIVATE tests ../diag/tests)
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The data ready of the flight controller board: PA15 on EXTI15.
    add_library(quadrille-imu-stm32f405 STATIC
        src/stm32f405/pa15_data_ready.cpp
    )
    target_link_libraries(quadrille-imu-stm32f405
        PUBLIC quadrille-imu freertos_kernel
        PRIVATE stm32f405-device quadrille-warnings
    )

    # The test program of the board: the values, the loss and the recovery of the IMU on RTT.
    quadrille_stm32f405_executable(imu-board-check tests/stm32f405/main.cpp)
    target_link_libraries(imu-board-check
        PRIVATE
            quadrille-imu-stm32f405
            quadrille-i2c-stm32f405
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
            stm32f405-device
            telemetry-test-support
    )

    # The program of the calibration: the raw measures on RTT, for scripts/calibrate-imu.sh.
    quadrille_stm32f405_executable(imu-calibration-record tests/stm32f405/calibration_record.cpp)
    target_link_libraries(imu-calibration-record
        PRIVATE
            quadrille-imu-stm32f405
            quadrille-i2c-stm32f405
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
            stm32f405-device
            telemetry-test-support
    )
endif()
