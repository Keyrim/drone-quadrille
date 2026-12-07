# datalink: the messages between the nodes, the drone and the ground
# (docs/architecture/components/datalink.md).
#
# quadrille-datalink is the same on every node. What differs is the driver of its thread and its
# lock, and the links, one target per node, which the program links with it
# (rules/coding-rules/cpp.md, CPP-10). The messages are Protocol Buffers, made by nanopb
# (docs/process/build.md).

add_library(quadrille-datalink STATIC
    src/models/destination.cpp
    src/services/frame_queue.cpp
    src/services/framing_decoder.cpp
    src/types/node_type.cpp
    src/utilities/crc16.cpp
    src/utilities/stream_frame.cpp
)
target_include_directories(quadrille-datalink PUBLIC include)
target_link_libraries(quadrille-datalink
    PUBLIC quadrille-time quadrille-diag
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    # The laptop: a thread of the OS, a link over UDP, and a random number from the OS. It has no
    # source yet: it is added with the first of them.

    quadrille_unit_test(datalink-tests
        SOURCES
            tests/test_crc16.cpp
            tests/test_frame_queue.cpp
            tests/test_framing.cpp
            tests/test_node_id_text.cpp
        LIBS quadrille-datalink quadrille-time-linux
    )
endif()
