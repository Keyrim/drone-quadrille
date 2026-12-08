# diag: the logs (docs/architecture/components/diag.md).
#
# quadrille-diag is the same on every node. What differs is the sink of the logs, one target per
# node, which the program links with it (rules/coding-rules/cpp.md, CPP-10).

# The minimum level compiled, from cpp/config: its index, in the order of
# act::foundation::LogsLevel::Enum.
set(log_levels TRACE DEBUG INFO WARNING ERROR FATAL NONE)
list(FIND log_levels "${QUADRILLE_LOG_MIN_LEVEL}" log_min_level)
if(log_min_level EQUAL -1)
    list(JOIN log_levels " " allowed)
    message(FATAL_ERROR "QUADRILLE_LOG_MIN_LEVEL='${QUADRILLE_LOG_MIN_LEVEL}': one of ${allowed}.")
endif()

add_library(quadrille-diag STATIC
    src/services/diag_manager.cpp
    src/services/ground_log_writer.cpp
    src/services/log_stream.cpp
    src/services/logger.cpp
)
target_include_directories(quadrille-diag PUBLIC include)
target_compile_definitions(quadrille-diag PUBLIC QUADRILLE_LOG_MIN_LEVEL=${log_min_level})
target_link_libraries(quadrille-diag
    PUBLIC quadrille-time act_foundation
    PRIVATE quadrille-warnings
)

# The lines sent to the ground through the reliable delivery of datalink, and written there.
# quadrille-datalink links quadrille-diag: the lines are in their own target, so that there is no
# cycle.
add_library(quadrille-diag-ground STATIC
    src/services/ground_log_sink.cpp
    src/services/log_receiver.cpp
)
quadrille_nanopb(quadrille-diag-ground PROTOS proto/log_line.proto)
target_include_directories(quadrille-diag-ground PUBLIC include)
target_link_libraries(quadrille-diag-ground
    PUBLIC quadrille-diag quadrille-datalink
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    add_library(quadrille-diag-linux STATIC src/linux/file_log_sink.cpp src/linux/stdout_log_sink.cpp)
    target_link_libraries(quadrille-diag-linux
        PUBLIC quadrille-diag
        PRIVATE quadrille-warnings
    )

    quadrille_unit_test(diag-tests
        SOURCES
            tests/test_added_sinks.cpp
            tests/test_file_log_sink.cpp
            tests/test_ground_log.cpp
            tests/test_ground_log_writer.cpp
            tests/test_log_stream.cpp
            tests/test_logger.cpp
            tests/test_stdout_log_sink.cpp
        LIBS quadrille-diag-ground quadrille-diag-linux quadrille-time-linux datalink-test-support
    )
    # ManualClockDriver, the clock of the tests of time, and DatalinkFixture, with the test doubles
    # of datalink, come from datalink-test-support.
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # SEGGER RTT, the logs read over the J-Link: third-party code, built with its own flags
    # (rules/coding-rules/cpp.md, CPP-4), with the defaults of SEGGER_RTT_ConfDefaults.h. GCC on a
    # Cortex-M4 selects its assembly version of the write (RTT_USE_ASM).
    set(rtt_dir ${CMAKE_CURRENT_SOURCE_DIR}/../../../libs/RTT)
    add_library(segger-rtt STATIC
        ${rtt_dir}/RTT/SEGGER_RTT.c
        ${rtt_dir}/RTT/SEGGER_RTT_ASM_ARMv7M.S
    )
    target_include_directories(segger-rtt SYSTEM PUBLIC ${rtt_dir}/RTT ${rtt_dir}/Config)

    add_library(quadrille-diag-stm32f405 STATIC src/stm32f405/rtt_log_sink.cpp)
    target_link_libraries(quadrille-diag-stm32f405
        PUBLIC quadrille-diag
        PRIVATE segger-rtt quadrille-warnings
    )
endif()

if(QUADRILLE_NODE STREQUAL "esp32c3")
    add_library(quadrille-diag-esp32c3 STATIC src/esp32c3/usb_serial_jtag_log_sink.cpp)
    target_link_libraries(quadrille-diag-esp32c3
        PUBLIC quadrille-diag
        PRIVATE idf::esp_driver_usb_serial_jtag quadrille-warnings
    )
endif()
