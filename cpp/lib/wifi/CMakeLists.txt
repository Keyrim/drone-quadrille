# wifi: the connection of a node to the Wi-Fi network (docs/architecture/components/wifi.md).
#
# quadrille-wifi is the same on every node. What differs is the driver of the chip, one target per
# node, which the program links with it (rules/coding-rules/cpp.md, CPP-10).

# quadrille_wifi_values(): the header of the SSID and the password, for the targets that join.
include(${PROJECT_SOURCE_DIR}/cmake/wifi_values.cmake)

add_library(quadrille-wifi STATIC src/services/wifi_manager.cpp)
target_include_directories(quadrille-wifi PUBLIC include)
target_link_libraries(quadrille-wifi
    PUBLIC quadrille-time quadrille-diag act_foundation act_timer
    PRIVATE quadrille-warnings
)

if(QUADRILLE_NODE STREQUAL "linux")
    quadrille_unit_test(wifi-tests
        SOURCES tests/test_wifi_manager.cpp tests/test_wifi_values.cpp
        LIBS quadrille-wifi quadrille-time-linux quadrille-diag-linux
    )
    # The manual clock of the tests of time and the capture sink of the tests of diag.
    target_include_directories(wifi-tests PRIVATE ../time/tests ../diag/tests)

    # The Wi-Fi values of the tests, not those of the configuration: a quote, a backslash, a
    # semicolon and spaces, in bracket arguments so that CMake reads them as written.
    set(wifi_test_ssid [=[my "net"; \ x]=])
    set(wifi_test_password [=[p@ss "w;rd" \\ end]=])
    quadrille_wifi_values(wifi-tests wifi_test_ssid wifi_test_password)
endif()

if(QUADRILLE_NODE STREQUAL "esp32c3")
    add_library(quadrille-wifi-esp32c3 STATIC src/esp32c3/esp_wifi_driver.cpp)
    target_link_libraries(quadrille-wifi-esp32c3
        PUBLIC quadrille-wifi idf::esp_wifi idf::esp_netif idf::esp_event
        PRIVATE quadrille-warnings
    )

    # The check of the Wi-Fi on the module, for the board check of the module: it joins the
    # network of the configuration (docs/process/build.md).
    add_library(wifi-esp32c3-check STATIC tests/esp32c3/wifi_check.cpp)
    quadrille_wifi_values(wifi-esp32c3-check QUADRILLE_WIFI_SSID QUADRILLE_WIFI_PASSWORD)
    target_include_directories(wifi-esp32c3-check PUBLIC tests/esp32c3)
    target_link_libraries(wifi-esp32c3-check
        PUBLIC quadrille-wifi-esp32c3
        PRIVATE idf::freertos quadrille-warnings
    )
endif()
