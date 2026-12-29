# telemetry: groups of signals published by the drone, sent to the ground at the rates the backend
# sets (docs/architecture/components/telemetry.md).
#
# quadrille-telemetry is the same on every node: its thread is an active object of act_ao, which the
# program makes and starts. The ground, the receiver of the records and the configuration, is
# quadrille-telemetry-ground, on the laptop only.

add_library(quadrille-telemetry STATIC
    src/services/config_assembler.cpp
    src/services/datalink_telemetry.cpp
    src/services/datalink_telemetry_uplink.cpp
    src/services/processor_telemetry.cpp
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
# A sample is written and sent within the call of the component that publishes it, up to half a
# million values a second on the board: what runs per value is optimised in the Debug build too.
set_source_files_properties(
    src/services/samples_packer.cpp
    src/services/telemetry_group.cpp
    src/utilities/counts.cpp
    PROPERTIES COMPILE_OPTIONS "-O2"
)
quadrille_nanopb(quadrille-telemetry PROTOS proto/telemetry.proto)
target_include_directories(quadrille-telemetry PUBLIC include PRIVATE src)
target_link_libraries(quadrille-telemetry
    PUBLIC quadrille-datalink quadrille-time quadrille-diag act_foundation act_ao
    PRIVATE quadrille-warnings
)

# What the tests and the board checks of a component that publishes are given: a telemetry that
# sends nothing, and one that records, on the laptop only.
add_library(telemetry-test-support INTERFACE)
target_include_directories(telemetry-test-support INTERFACE tests)
target_link_libraries(telemetry-test-support INTERFACE quadrille-telemetry)

if(QUADRILLE_NODE STREQUAL "linux" OR QUADRILLE_NODE STREQUAL "stm32f405")
    # The groups the test programs of the drone publish, each channel a known function of the time
    # of its sample, which the ground checks, and those of the load.
    add_library(telemetry-check STATIC tests/check/check_groups.cpp tests/check/load_groups.cpp)
    # Half a million values a second, computed by the board that is measured.
    set_source_files_properties(tests/check/load_groups.cpp PROPERTIES COMPILE_OPTIONS "-O2")
    target_include_directories(telemetry-check PUBLIC tests/check)
    target_link_libraries(telemetry-check
        PUBLIC quadrille-telemetry
        PRIVATE quadrille-warnings
    )
endif()

if(QUADRILLE_NODE STREQUAL "linux")
    # The ground: the configuration, its YAML file and what sends it to the drones; the receiver of
    # the records, and the CSV file. The file and the store each run in an active object of their
    # own, which the program makes and starts.
    find_package(Threads REQUIRED)
    add_library(quadrille-telemetry-ground STATIC
        src/linux/config_parts.cpp
        src/linux/csv_field.cpp
        src/linux/csv_telemetry_writer.cpp
        src/linux/csv_writer_factory.cpp
        src/linux/row_reorder.cpp
        src/linux/start_stream.cpp
        src/linux/telemetry_config_file.cpp
        src/linux/telemetry_config_store.cpp
        src/linux/telemetry_receiver.cpp
        src/linux/telemetry_yaml.cpp
    )
    target_link_libraries(quadrille-telemetry-ground
        PUBLIC quadrille-telemetry Threads::Threads
        PRIVATE yaml-cpp::yaml-cpp quadrille-warnings
    )

    # The checks of telemetry on the laptop: the phases the ground plays, the verdict on its rows,
    # the link it cuts, the tally of the load, and the three test programs, telemetry-ground-check,
    # telemetry-load-check and telemetry-sim-check.
    add_library(telemetry-linux-check STATIC
        tests/linux/check_phases.cpp
        tests/linux/check_verdict.cpp
        tests/linux/check_writer.cpp
        tests/linux/check_writer_factory.cpp
        tests/linux/cut_link.cpp
        tests/linux/load_tally.cpp
        tests/linux/telemetry_ground_check.cpp
        tests/linux/telemetry_load_check.cpp
        tests/linux/telemetry_sim_check.cpp
    )
    target_include_directories(telemetry-linux-check PUBLIC tests/linux)
    target_link_libraries(telemetry-linux-check
        PUBLIC telemetry-check quadrille-telemetry-ground
        PRIVATE quadrille-datalink-linux quadrille-time-linux quadrille-diag-linux quadrille-warnings
    )

    quadrille_unit_test(telemetry-tests
        SOURCES
            tests/test_check_groups.cpp
            tests/test_check_scenario.cpp
            tests/test_counts.cpp
            tests/test_csv_field.cpp
            tests/test_csv_telemetry_writer.cpp
            tests/test_datalink_telemetry.cpp
            tests/test_ground_config.cpp
            tests/test_load_groups.cpp
            tests/test_load_tally.cpp
            tests/test_processor_telemetry.cpp
            tests/test_row_reorder.cpp
            tests/test_samples_packer.cpp
            tests/test_start_stream.cpp
            tests/test_telemetry_manager.cpp
            tests/test_telemetry_path.cpp
            tests/test_telemetry_tree.cpp
        LIBS quadrille-telemetry quadrille-telemetry-ground quadrille-time-linux quadrille-diag-linux
            datalink-test-support telemetry-linux-check
    )
    # The example of the YAML file, which a test reads.
    target_compile_definitions(telemetry-tests
        PRIVATE QUADRILLE_TELEMETRY_EXAMPLE_YAML="${PROJECT_SOURCE_DIR}/config/telemetry.yaml")
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    # The test program of the board: the flight controller, its groups those of the check,
    # published each millisecond, towards telemetry-ground-check through the gateway; its counts on
    # RTT.
    quadrille_stm32f405_executable(telemetry-board-check tests/stm32f405/main.cpp)
    target_link_libraries(telemetry-board-check
        PRIVATE
            telemetry-check
            quadrille-datalink-stm32f405
            quadrille-uart-stm32f405
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
    )
    target_compile_definitions(telemetry-board-check
        PRIVATE QUADRILLE_DATALINK_UART_BAUD=${QUADRILLE_DATALINK_UART_BAUD})
endif()
