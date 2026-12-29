# datalink: the messages between the nodes, the drone and the ground
# (docs/architecture/components/datalink.md).
#
# quadrille-datalink is the same on every node: its thread is an active object of act_ao, which the
# program makes and starts. What differs is the links, one target per node, which the program
# links with it (rules/coding-rules/cpp.md, CPP-10). The messages are Protocol Buffers, made by nanopb
# (docs/process/build.md).

# The tables of the CRC of the bulk blocks: in the RAM of the module, whose cache they would fill.
if(QUADRILLE_NODE STREQUAL "esp32c3")
    set(QUADRILLE_CRC32_SOURCE src/esp32c3/crc32.cpp)
else()
    set(QUADRILLE_CRC32_SOURCE src/utilities/crc32.cpp)
endif()

add_library(quadrille-datalink STATIC
    src/models/destination.cpp
    src/services/bulk_lane.cpp
    src/services/bulk_receive_stream.cpp
    src/services/datalink_manager.cpp
    src/services/datagram_packer.cpp
    src/services/frame_queue.cpp
    src/services/framing_decoder.cpp
    src/services/link_layer.cpp
    src/services/message_watch.cpp
    src/services/node_layer.cpp
    src/services/node_table.cpp
    src/services/node_watch.cpp
    src/services/reliable_receive_streams.cpp
    src/services/reliable_receiver.cpp
    src/services/reliable_sender_base.cpp
    src/services/reliable_stream.cpp
    src/services/sequence_window.cpp
    src/services/service_list.cpp
    src/types/node_type.cpp
    src/utilities/bulk_codec.cpp
    src/utilities/crc16.cpp
    ${QUADRILLE_CRC32_SOURCE}
    src/utilities/envelope_codec.cpp
    src/utilities/hardware_identity.cpp
    src/utilities/stream_frame.cpp
    src/utilities/udp_frame.cpp
)
# The bulk lane carries a megabyte a second on the boards: what runs per byte or per block of it is
# optimised in the Debug build too, the one that flies.
set_source_files_properties(
    src/services/bulk_lane.cpp
    src/services/bulk_receive_stream.cpp
    src/services/sequence_window.cpp
    src/utilities/bulk_codec.cpp
    ${QUADRILLE_CRC32_SOURCE}
    PROPERTIES COMPILE_OPTIONS "-O2"
)
quadrille_nanopb(quadrille-datalink PROTOS proto/datalink.proto)
target_include_directories(quadrille-datalink PUBLIC include)
target_link_libraries(quadrille-datalink
    PUBLIC quadrille-time quadrille-diag act_ao
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    # The laptop: a link over UDP, and a random number from the OS.
    find_package(Threads REQUIRED)
    add_library(quadrille-datalink-linux STATIC
        src/linux/random_number.cpp
        src/linux/udp_link.cpp
    )
    target_link_libraries(quadrille-datalink-linux
        PUBLIC quadrille-datalink Threads::Threads
        PRIVATE quadrille-warnings
    )

    # What the tests of datalink share with the tests of the components that use it: the messages
    # of the tests, the test doubles and the fixture of three managers (tests/), with the capture
    # sink of the tests of diag.
    add_library(datalink-test-support STATIC)
    quadrille_nanopb(datalink-test-support PROTOS tests/proto/test_messages.proto)
    target_include_directories(datalink-test-support PUBLIC tests ../diag/tests)
    target_link_libraries(datalink-test-support
        PUBLIC quadrille-datalink GTest::gtest
        PRIVATE quadrille-warnings
    )

    quadrille_unit_test(datalink-tests
        SOURCES
            tests/test_board_scenario.cpp
            tests/test_bulk_codec.cpp
            tests/test_bulk_lane.cpp
            tests/test_bulk_receive_stream.cpp
            tests/test_crc16.cpp
            tests/test_datagram_frame.cpp
            tests/test_datalink_manager.cpp
            tests/test_datalink_over_udp.cpp
            tests/test_datalink_services.cpp
            tests/test_datalink_threads.cpp
            tests/test_envelope_codec.cpp
            tests/test_frame_queue.cpp
            tests/test_framing.cpp
            tests/test_hardware_identity.cpp
            tests/test_link_layer.cpp
            tests/test_link_speed_test.cpp
            tests/test_node_id_text.cpp
            tests/test_node_layer.cpp
            tests/test_node_table.cpp
            tests/test_random_number.cpp
            tests/test_reliable_receive_streams.cpp
            tests/test_reliable_receiver.cpp
            tests/test_reliable_sender.cpp
            tests/test_reliable_stream.cpp
            tests/test_sequence_window.cpp
            tests/test_service_list.cpp
            tests/test_type_senders.cpp
            tests/test_udp_frame.cpp
            tests/test_udp_link.cpp
        LIBS datalink-test-support quadrille-datalink-linux quadrille-diag-linux
    )

    # The speed test of the ground, run by the test program of the laptop, ground-speed-check. It
    # generates the test messages itself and takes the speed test from tests/.
    add_library(datalink-linux-check STATIC tests/linux/ground_speed_check.cpp)
    quadrille_nanopb(datalink-linux-check PROTOS tests/proto/test_messages.proto)
    target_include_directories(datalink-linux-check
        PUBLIC tests/linux
        PRIVATE tests
    )
    target_link_libraries(datalink-linux-check
        PUBLIC quadrille-datalink-linux
        PRIVATE quadrille-time-linux quadrille-diag-linux quadrille-warnings
    )
endif()

if(QUADRILLE_NODE STREQUAL "stm32f405")
    add_library(quadrille-datalink-stm32f405 STATIC
        src/stm32f405/hardware_identity.cpp
        src/stm32f405/usart1_link.cpp
    )
    target_link_libraries(quadrille-datalink-stm32f405
        PUBLIC quadrille-datalink quadrille-uart freertos_kernel
        PRIVATE stm32f405-device quadrille-warnings
    )

    # The check of datalink on the board, read with a debugger: tests/stm32f405/check.gdb says how.
    # It generates the test messages itself and takes the scenario and the test doubles from tests/.
    quadrille_stm32f405_executable(datalink-board-check tests/stm32f405/main.cpp)
    quadrille_nanopb(datalink-board-check PROTOS tests/proto/test_messages.proto)
    target_include_directories(datalink-board-check PRIVATE tests)
    target_link_libraries(datalink-board-check
        PRIVATE
            quadrille-datalink-stm32f405
            quadrille-time-stm32f405
            quadrille-diag-stm32f405
            stm32f405-device
    )

    # The speed test of the UART link on the board, run by the test program of the board,
    # stm32f405-board-check. It generates the test messages itself and takes the speed test from
    # tests/. It makes the port of USART1.
    add_library(datalink-stm32f405-check STATIC tests/stm32f405/uart_speed_check.cpp)
    quadrille_nanopb(datalink-stm32f405-check PROTOS tests/proto/test_messages.proto)
    target_include_directories(datalink-stm32f405-check
        PUBLIC tests/stm32f405
        PRIVATE tests
    )
    target_link_libraries(datalink-stm32f405-check
        PUBLIC quadrille-datalink-stm32f405
        PRIVATE
            quadrille-uart-stm32f405
            stm32f405-device
            quadrille-warnings
    )
endif()

if(QUADRILLE_NODE STREQUAL "esp32c3")
    add_library(quadrille-datalink-esp32c3 STATIC
        src/esp32c3/esp_uart_link.cpp
        src/esp32c3/esp_udp_link.cpp
        src/esp32c3/hardware_identity.cpp
    )
    target_link_libraries(quadrille-datalink-esp32c3
        PUBLIC quadrille-datalink idf::freertos idf::esp_driver_uart idf::lwip
        PRIVATE idf::esp_hw_support quadrille-warnings
    )

    # The module relays the bulk lane, a megabyte a second, with 16 KB of cache for all its code:
    # the whole of datalink is optimised on it.
    target_compile_options(quadrille-datalink PRIVATE -O2)
    target_compile_options(quadrille-datalink-esp32c3 PRIVATE -O2)

    # The checks of datalink on the module, run by the board check of the module, under one time
    # and one diag: the scenario in memory, and, by the path of the speed test, the speed test over
    # the UART, the speed test over UDP, or the relay. It generates the test messages itself and
    # takes the scenario, the speed test, the relay and the test doubles from tests/; tests/ is
    # public too, for the path in speed_test_settings.hpp, which the board check reads. The UDP
    # link binds the port of the discovery, as the programs of the laptop do.
    add_library(datalink-esp32c3-check STATIC
        tests/esp32c3/check_managers.cpp
        tests/esp32c3/datalink_check.cpp
        tests/esp32c3/link_check_task.cpp
        tests/esp32c3/module_speed_test.cpp
        tests/esp32c3/relay_check.cpp
        tests/esp32c3/uart_speed_check.cpp
        tests/esp32c3/udp_speed_check.cpp
    )
    quadrille_nanopb(datalink-esp32c3-check PROTOS tests/proto/test_messages.proto)
    target_include_directories(datalink-esp32c3-check PUBLIC tests/esp32c3 tests)
    target_compile_definitions(datalink-esp32c3-check
        PRIVATE QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT})
    target_link_libraries(datalink-esp32c3-check
        PUBLIC quadrille-datalink-esp32c3
        PRIVATE
            quadrille-diag-esp32c3
            idf::esp_hw_support
            idf::esp_system
            quadrille-warnings
    )
endif()
