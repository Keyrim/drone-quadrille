# The C++ code base: one build, one preset per node (CMakePresets.json). The preset sets
# QUADRILLE_NODE; each node adds the targets of the containers that run on it, and nothing else.
# docs/process/build.md says why.
cmake_minimum_required(VERSION 3.25)

project(quadrille LANGUAGES C CXX ASM)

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

if(QUADRILLE_NODE STREQUAL "linux")
    add_subdirectory(app/flight-controller/sim)
    add_subdirectory(app/backend)
elseif(QUADRILLE_NODE STREQUAL "stm32f405")
    add_subdirectory(app/flight-controller/board)
elseif(QUADRILLE_NODE STREQUAL "esp32c3")
    # Included too: ESP-IDF makes the image and the flash targets of a program in the directory
    # of idf_build_process(), this one, and fails when the program is in another.
    include(app/gateway/CMakeLists.txt)
endif()
