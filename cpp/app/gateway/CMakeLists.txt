# Included by the CMakeLists.txt of cpp/, in its directory (it says why): paths start from here.
quadrille_esp32c3_executable(gateway ${CMAKE_CURRENT_LIST_DIR}/main.cpp)
target_link_libraries(gateway PRIVATE
    quadrille-time-esp32c3 quadrille-diag-esp32c3 quadrille-diag-ground quadrille-wifi-esp32c3
    quadrille-datalink-esp32c3)
target_compile_definitions(gateway PRIVATE
    QUADRILLE_DATALINK_PORT=${QUADRILLE_DATALINK_PORT}
    QUADRILLE_DATALINK_UART_BAUD=${QUADRILLE_DATALINK_UART_BAUD})
# The network the module joins, from the configuration (docs/process/build.md#configuration).
quadrille_wifi_values(gateway QUADRILLE_WIFI_SSID QUADRILLE_WIFI_PASSWORD)
