# The C++ code base: one build, one preset per node (CMakePresets.json). The preset sets
# QUADRILLE_NODE; each node adds the targets of the containers that run on it, and nothing else.
# docs/process/build.md says why.
cmake_minimum_required(VERSION 3.25)

project(quadrille LANGUAGES C CXX ASM)

# The configuration of the project: the defaults, then the values of this machine, which win when
# local.cmake exists (docs/process/build.md).
include(config/default.cmake)
include(config/local.cmake OPTIONAL)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Debug everywhere, at -Og: debug information, optimised only as far as debugging stays easy.
set(CMAKE_C_FLAGS_DEBUG "-Og -g")
set(CMAKE_CXX_FLAGS_DEBUG "-Og -g")

set(nodes linux stm32f405 esp32c3)
if(NOT QUADRILLE_NODE IN_LIST nodes)
    message(FATAL_ERROR "QUADRILLE_NODE='${QUADRILLE_NODE}': configure with a preset, one of ${nodes}.")
endif()

# The warnings of the code of cpp/ (rules/coding-rules/cpp.md, CPP-4): every target of cpp/ links
# it; the third-party code keeps its own flags.
add_library(quadrille-warnings INTERFACE)
target_compile_options(quadrille-warnings INTERFACE -Wall -Wextra -Werror)

# Included, not added as a subdirectory: what a node defines (on esp32c3, the CONFIG_ variables
# of ESP-IDF) must be seen by the programs of every directory.
include(node/${QUADRILLE_NODE}/node.cmake)

# The libraries of ACT-Cpp-Packages the code of cpp/ links, each built with its own flags.
add_subdirectory(../libs/ACT-Cpp-Packages/lib/act_foundation libs/act_foundation)
add_subdirectory(../libs/ACT-Cpp-Packages/lib/act_os libs/act_os)
add_subdirectory(../libs/ACT-Cpp-Packages/lib/act_ao libs/act_ao)
add_subdirectory(../libs/ACT-Cpp-Packages/lib/act_timer libs/act_timer)

# The unit tests run on the laptop only: GoogleTest, one test program per library of cpp/,
# discovered by CTest (docs/process/build.md).
if(QUADRILLE_NODE STREQUAL "linux")
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    add_subdirectory(../libs/googletest libs/googletest EXCLUDE_FROM_ALL)
    include(GoogleTest)

    # yaml-cpp: the YAML files read on the laptop, the rates of telemetry and the flight sequences.
    # Third-party code built with its own flags (rules/coding-rules/cpp.md, CPP-4), library only.
    set(YAML_CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
    set(YAML_CPP_BUILD_CONTRIB OFF CACHE BOOL "" FORCE)
    set(YAML_CPP_INSTALL OFF CACHE BOOL "" FORCE)
    add_subdirectory(../libs/yaml-cpp libs/yaml-cpp EXCLUDE_FROM_ALL SYSTEM)
    enable_testing()

    # Makes the test program <target> of a library, from its test_*.cpp files.
    function(quadrille_unit_test target)
        cmake_parse_arguments(arg "" "" "SOURCES;LIBS" ${ARGN})
        add_executable(${target} ${arg_SOURCES})
        target_link_libraries(${target} PRIVATE ${arg_LIBS} GTest::gtest_main quadrille-warnings)
        gtest_discover_tests(${target} DISCOVERY_MODE PRE_TEST)
    endfunction()
endif()

# nanopb: the Protocol Buffers of the messages between the drone and the ground, third-party code
# built with its own flags (rules/coding-rules/cpp.md, CPP-4).
set(nanopb_dir ${CMAKE_CURRENT_SOURCE_DIR}/../libs/nanopb)
add_library(nanopb STATIC
    ${nanopb_dir}/pb_common.c
    ${nanopb_dir}/pb_encode.c
    ${nanopb_dir}/pb_decode.c
)
target_include_directories(nanopb SYSTEM PUBLIC ${nanopb_dir})

# Boost.SML, state machines written as a table of transitions: one third-party header, included as
# those of the system (rules/coding-rules/cpp.md, CPP-4).
add_library(boost-sml INTERFACE)
target_include_directories(boost-sml SYSTEM INTERFACE ../libs/sml/include)

# Makes every file of quadrille_nanopb() and nothing else: for clang-tidy, which reads the sources
# without building them (scripts/lint-cpp.sh).
add_custom_target(quadrille-nanopb)

# Makes <name>.pb.c and <name>.pb.h of each .proto file of PROTOS, in the binary folder of
# <target>, and builds them into it. The generator runs with the Python of the image, which has
# protobuf: the Python of ESP-IDF, first on the path on esp32c3, has not. --cpp-descriptors adds
# the nanopb::MessageDescriptor of each message. A .options file next to the .proto, of the same
# name, is read by the generator. The target quadrille-nanopb makes them too.
#
# NANOPB_PB2_TEMP_DIR: the generator first makes a Python module of its own, nanopb_pb2.py. Without
# it, every generator writes that module at the same place in libs/nanopb, and one of those that
# ninja runs at once may read it half written. With it, each makes its own, in a folder it removes.
function(quadrille_nanopb target)
    cmake_parse_arguments(arg "" "" "PROTOS" ${ARGN})
    set(out_dir ${CMAKE_CURRENT_BINARY_DIR}/${target}-nanopb)
    file(MAKE_DIRECTORY ${out_dir})
    foreach(proto ${arg_PROTOS})
        cmake_path(ABSOLUTE_PATH proto BASE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} OUTPUT_VARIABLE proto_path)
        cmake_path(GET proto_path PARENT_PATH proto_dir)
        cmake_path(GET proto_path STEM name)
        set(options_path ${proto_dir}/${name}.options)
        set(depends ${proto_path})
        if(EXISTS ${options_path})
            list(APPEND depends ${options_path})
        endif()
        add_custom_command(
            OUTPUT ${out_dir}/${name}.pb.c ${out_dir}/${name}.pb.h
            COMMAND ${CMAKE_COMMAND} -E env NANOPB_PB2_TEMP_DIR=${CMAKE_BINARY_DIR}
                /usr/bin/python3 ${nanopb_dir}/generator/nanopb_generator.py --cpp-descriptors
                -I ${proto_dir} -D ${out_dir} ${proto_path}
            DEPENDS ${depends} ${nanopb_dir}/generator/nanopb_generator.py
            COMMENT "nanopb: ${name}.proto"
            VERBATIM)
        target_sources(${target} PRIVATE ${out_dir}/${name}.pb.c)
        list(APPEND generated ${out_dir}/${name}.pb.c ${out_dir}/${name}.pb.h)
    endforeach()
    add_custom_target(${target}-nanopb DEPENDS ${generated})
    add_dependencies(quadrille-nanopb ${target}-nanopb)
    target_include_directories(${target} SYSTEM PUBLIC ${out_dir})
    target_link_libraries(${target} PUBLIC nanopb)
endfunction()

# The libraries of cpp/, built on every node.
add_subdirectory(lib/chip)
add_subdirectory(lib/time)
add_subdirectory(lib/i2c)
add_subdirectory(lib/uart)
add_subdirectory(lib/imu)
add_subdirectory(lib/attitude)
add_subdirectory(lib/baro)
add_subdirectory(lib/rc)
add_subdirectory(lib/esc)
add_subdirectory(lib/motor)
add_subdirectory(lib/power)
add_subdirectory(lib/led)
add_subdirectory(lib/flight)
add_subdirectory(lib/hmi)
add_subdirectory(lib/diag)
add_subdirectory(lib/wifi)
add_subdirectory(lib/datalink)
add_subdirectory(lib/telemetry)

# The libraries of cpp/ for the laptop only.
if(QUADRILLE_NODE STREQUAL "linux")
    add_subdirectory(lib/sim)
endif()

if(QUADRILLE_NODE STREQUAL "linux")
    add_subdirectory(app/flight-controller/sim)
    add_subdirectory(app/flight-controller/scripted)
    add_subdirectory(app/backend)
    # The test programs of the laptop, built with every target: the CI compiles them.
    add_subdirectory(check/linux)
elseif(QUADRILLE_NODE STREQUAL "stm32f405")
    add_subdirectory(app/flight-controller/board)
    # The test program of the board, built with every target: the CI compiles it.
    add_subdirectory(check/stm32f405)
elseif(QUADRILLE_NODE STREQUAL "esp32c3")
    # ESP-IDF makes the image of one program per build: the gateway, or, in the build that
    # esp32c3-board-check configures, the board check. Set by that target only, never by hand.
    if(NOT DEFINED QUADRILLE_ESP32C3_PROGRAM)
        set(QUADRILLE_ESP32C3_PROGRAM gateway)
    endif()

    # Included too: ESP-IDF makes the image and the flash targets of a program in the directory
    # of idf_build_process(), this one, and fails when the program is in another.
    if(QUADRILLE_ESP32C3_PROGRAM STREQUAL "gateway")
        include(app/gateway/CMakeLists.txt)

        # The board check of the Wi-Fi module: cpp/ configured a second time, in board-check/ of
        # this build, for the check program. Out of the build of every target: it builds ESP-IDF
        # a second time. The CI builds it by name (docs/process/build.md).
        include(ExternalProject)
        ExternalProject_Add(esp32c3-board-check
            SOURCE_DIR ${CMAKE_SOURCE_DIR}
            BINARY_DIR ${CMAKE_BINARY_DIR}/board-check
            CMAKE_ARGS
                -DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE}
                -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
                -DQUADRILLE_NODE=esp32c3
                -DQUADRILLE_ESP32C3_PROGRAM=esp32c3-board-check
            INSTALL_COMMAND ""
            BUILD_ALWAYS ON
            EXCLUDE_FROM_ALL ON
            USES_TERMINAL_CONFIGURE ON
            USES_TERMINAL_BUILD ON)
    else()
        include(check/esp32c3/CMakeLists.txt)
    endif()
endif()
