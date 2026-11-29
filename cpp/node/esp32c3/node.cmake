# The Wi-Fi module: ESP-IDF, included as a CMake library rather than as an idf.py project, so that
# this node builds with the same commands as the others (docs/process/build.md).
#
# ESP-IDF builds the components a program needs, the bootloader and the partition table. It has
# one configuration, sdkconfig, written in the build directory, for every program of the preset.
# It supports one program per build: idf_build_executable() records the program it makes the
# image of in a global property.
include($ENV{IDF_PATH}/tools/cmake/idf.cmake)

idf_build_process(esp32c3
    COMPONENTS freertos esptool_py
    SDKCONFIG ${CMAKE_BINARY_DIR}/sdkconfig
    SDKCONFIG_DEFAULTS ${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults
    BUILD_DIR ${CMAKE_BINARY_DIR})

# Makes the program of the module: <target>.elf, and <target>.bin, the image of the application.
# ESP-IDF calls its app_main().
function(quadrille_esp32c3_executable target)
    add_executable(${target} ${ARGN})
    target_link_libraries(${target} PRIVATE idf::freertos idf::esp_system quadrille-warnings)
    # No C++ exceptions and no RTTI on a board (rules/coding-rules/cpp.md, CPP-5 and CPP-6).
    # sdkconfig.defaults turns them off in the components of ESP-IDF, which do not pass the
    # flags on to the program.
    target_compile_options(${target} PRIVATE
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)
    set_target_properties(${target} PROPERTIES SUFFIX .elf)
    # As ESP-IDF does for an idf.py project: its RAM segments are both written and executed.
    target_link_options(${target} PRIVATE -Wl,--no-warn-rwx-segments)
    idf_build_executable(${target})
endfunction()
