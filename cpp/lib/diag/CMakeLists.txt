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
    src/services/log_stream.cpp
    src/services/logger.cpp
)
target_include_directories(quadrille-diag PUBLIC include)
target_compile_definitions(quadrille-diag PUBLIC QUADRILLE_LOG_MIN_LEVEL=${log_min_level})
target_link_libraries(quadrille-diag
    PUBLIC quadrille-time act_foundation
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    add_library(quadrille-diag-linux STATIC src/linux/stdout_log_sink.cpp)
    target_link_libraries(quadrille-diag-linux
        PUBLIC quadrille-diag
        PRIVATE quadrille-warnings
    )

    quadrille_unit_test(diag-tests
        SOURCES
            tests/test_log_stream.cpp
            tests/test_logger.cpp
            tests/test_stdout_log_sink.cpp
        LIBS quadrille-diag-linux quadrille-time-linux
    )
    # ManualClockDriver, the clock of the tests of time.
    target_include_directories(diag-tests PRIVATE ../time/tests)
endif()
