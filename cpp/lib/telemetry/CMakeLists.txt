# telemetry: groups of signals published by the drone, sent to the ground at the rates the backend
# sets (docs/superpowers/specs/2026-12-15-telemetry-design.md).
#
# quadrille-telemetry is the same on every node.

add_library(quadrille-telemetry STATIC
    src/services/config_assembler.cpp
    src/services/datalink_telemetry.cpp
    src/services/datalink_telemetry_uplink.cpp
    src/services/samples_packer.cpp
    src/services/sample_gate.cpp
    src/services/samples_reader.cpp
    src/services/telemetry_config_receiver.cpp
    src/services/telemetry_group.cpp
    src/services/telemetry_manager.cpp
    src/services/telemetry_node.cpp
    src/services/telemetry_tree.cpp
    src/utilities/counts.cpp
    src/utilities/seconds_held.cpp
    src/utilities/telemetry_path.cpp
)
quadrille_nanopb(quadrille-telemetry PROTOS proto/telemetry.proto)
target_include_directories(quadrille-telemetry PUBLIC include PRIVATE src)
target_link_libraries(quadrille-telemetry
    PUBLIC quadrille-datalink quadrille-time quadrille-diag act_foundation
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    # The laptop: a thread of the OS.
    find_package(Threads REQUIRED)
    add_library(quadrille-telemetry-linux STATIC src/linux/thread_telemetry_driver.cpp)
    target_link_libraries(quadrille-telemetry-linux
        PUBLIC quadrille-telemetry Threads::Threads
        PRIVATE quadrille-warnings
    )

    quadrille_unit_test(telemetry-tests
        SOURCES
            tests/test_datalink_telemetry.cpp
            tests/test_samples_packer.cpp
            tests/test_telemetry_manager.cpp
            tests/test_telemetry_tree.cpp
        LIBS quadrille-telemetry quadrille-telemetry-linux quadrille-time-linux quadrille-diag-linux datalink-test-support
    )
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    add_library(quadrille-telemetry-stm32f405 STATIC src/stm32f405/freertos_telemetry_driver.cpp)
    target_link_libraries(quadrille-telemetry-stm32f405
        PUBLIC quadrille-telemetry freertos_kernel
        PRIVATE quadrille-warnings
    )
endif()
