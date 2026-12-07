# datalink: the messages between the nodes, the drone and the ground
# (docs/architecture/components/datalink.md).
#
# quadrille-datalink is the same on every node. What differs is the driver of its thread and its
# lock, and the links, one target per node, which the program links with it
# (rules/coding-rules/cpp.md, CPP-10). The messages are Protocol Buffers, made by nanopb
# (docs/process/build.md).

add_library(quadrille-datalink STATIC
    src/models/destination.cpp
    src/services/datalink_manager.cpp
    src/services/frame_queue.cpp
    src/services/framing_decoder.cpp
    src/services/ground_receive_streams.cpp
    src/services/ground_sender_base.cpp
    src/services/ground_stream.cpp
    src/services/ground_watch.cpp
    src/services/link_layer.cpp
    src/services/message_watch.cpp
    src/services/node_layer.cpp
    src/services/node_table.cpp
    src/services/node_watch.cpp
    src/types/node_type.cpp
    src/utilities/crc16.cpp
    src/utilities/envelope_codec.cpp
    src/utilities/stream_frame.cpp
)
quadrille_nanopb(quadrille-datalink PROTOS proto/datalink.proto)
target_include_directories(quadrille-datalink PUBLIC include)
target_link_libraries(quadrille-datalink
    PUBLIC quadrille-time quadrille-diag
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    # The laptop: a thread of the OS, a link over UDP, and a random number from the OS.
    find_package(Threads REQUIRED)
    add_library(quadrille-datalink-linux STATIC
        src/linux/random_number.cpp
        src/linux/thread_datalink_driver.cpp
        src/linux/udp_link.cpp
    )
    target_link_libraries(quadrille-datalink-linux
        PUBLIC quadrille-datalink Threads::Threads
        PRIVATE quadrille-warnings
    )

    # What the tests of datalink share with the tests of the components that use it: the messages
    # of the tests, the test doubles and the fixture of three managers (tests/), with the manual
    # clock of the tests of time and the capture sink of the tests of diag.
    add_library(datalink-test-support STATIC)
    quadrille_nanopb(datalink-test-support PROTOS tests/proto/test_messages.proto)
    target_include_directories(datalink-test-support PUBLIC tests ../time/tests ../diag/tests)
    target_link_libraries(datalink-test-support
        PUBLIC quadrille-datalink GTest::gtest
        PRIVATE quadrille-warnings
    )

    quadrille_unit_test(datalink-tests
        SOURCES
            tests/test_crc16.cpp
            tests/test_datalink_manager.cpp
            tests/test_datalink_over_udp.cpp
            tests/test_envelope_codec.cpp
            tests/test_frame_queue.cpp
            tests/test_framing.cpp
            tests/test_ground_receive_streams.cpp
            tests/test_ground_stream.cpp
            tests/test_link_layer.cpp
            tests/test_node_id_text.cpp
            tests/test_node_layer.cpp
            tests/test_node_table.cpp
            tests/test_random_number.cpp
            tests/test_thread_datalink_driver.cpp
            tests/test_udp_link.cpp
        LIBS datalink-test-support quadrille-datalink-linux quadrille-time-linux
    )
endif()
