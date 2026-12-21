# The Wi-Fi module: ESP-IDF, included as a CMake library rather than as an idf.py project, so that
# this node builds with the same commands as the others (docs/process/build.md).
#
# ESP-IDF builds the components a program needs, the bootloader and the partition table. It has
# one configuration, sdkconfig, written in the build directory, for every program of the preset.
# It supports one program per build: idf_build_executable() records the program it makes the
# image of in a global property. It builds the components named here, with those they require,
# and fetches none from the registry. The Wi-Fi needs esp_wifi, esp_netif, esp_event and lwip.
include($ENV{IDF_PATH}/tools/cmake/idf.cmake)

idf_build_process(esp32c3
    COMPONENTS freertos esp_timer esp_driver_uart esp_driver_usb_serial_jtag esptool_py
        esp_wifi esp_netif esp_event lwip
    SDKCONFIG ${CMAKE_BINARY_DIR}/sdkconfig
    SDKCONFIG_DEFAULTS ${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults
    BUILD_DIR ${CMAKE_BINARY_DIR})

# act_os runs on the FreeRTOS of ESP-IDF.
set(ACT_OS_PORT act_os_espidf)

# The headers of ESP-IDF, as system headers for the code of cpp/ only: their warnings are theirs
# (rules/coding-rules/cpp.md, CPP-4). Not on the components of ESP-IDF themselves, whose order of
# includes it would change. GCC keeps -isystem for a folder also given with -I.
add_library(esp32c3-idf-headers INTERFACE)
idf_build_get_property(idf_components BUILD_COMPONENTS)
foreach(component IN LISTS idf_components)
    idf_component_get_property(component_lib ${component} COMPONENT_LIB)
    if(TARGET ${component_lib})
        target_include_directories(esp32c3-idf-headers SYSTEM INTERFACE
            $<TARGET_PROPERTY:${component_lib},INTERFACE_INCLUDE_DIRECTORIES>)
    endif()
endforeach()
target_include_directories(esp32c3-idf-headers SYSTEM INTERFACE ${CMAKE_BINARY_DIR}/config)
link_libraries(esp32c3-idf-headers)

# No C++ exceptions and no RTTI on a board (rules/coding-rules/cpp.md, CPP-5 and CPP-6), for every
# C++ file of cpp/ and of its libraries: the targets made from here on. The components of ESP-IDF,
# made above, have them from sdkconfig.defaults.
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)

# ESP_PLATFORM: ESP-IDF defines it for its own components only. Without it, FreeRTOS.h does not
# include idf_additions.h, and the port act_os_espidf, built here as a library of cpp/, does not
# find xTaskCreateStaticPinnedToCore().
add_compile_definitions(ESP_PLATFORM)

# Makes the program of the module: <target>.elf, and <target>.bin, the image of the application.
# ESP-IDF calls its app_main().
function(quadrille_esp32c3_executable target)
    add_executable(${target} ${ARGN})
    target_link_libraries(${target} PRIVATE idf::freertos idf::esp_system quadrille-warnings)
    set_target_properties(${target} PROPERTIES SUFFIX .elf)
    # As ESP-IDF does for an idf.py project: its RAM segments are both written and executed.
    target_link_options(${target} PRIVATE -Wl,--no-warn-rwx-segments)
    idf_build_executable(${target})
endfunction()

