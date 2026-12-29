# The configuration of the project: its default values, the same for every preset.
# cpp/config/local.cmake, not committed, may set any of them again (docs/process/build.md).

# The minimum level of the logs that are compiled: a log below it is not built, neither its call
# nor its text (docs/architecture/components/diag.md). One of TRACE DEBUG INFO WARNING ERROR FATAL
# NONE; NONE compiles no log.
set(QUADRILLE_LOG_MIN_LEVEL DEBUG)

# The UDP port of the discovery of datalink: every node over UDP binds it, shared, and broadcasts
# its beacons to it (docs/architecture/components/datalink.md).
set(QUADRILLE_DATALINK_PORT 14700)

# The baud rate of the UART of datalink between the flight controller board and the Wi-Fi module,
# the same at both ends: the fastest of USART1, twice what the datasheet of the module gives
# (docs/architecture/components/datalink.md).
set(QUADRILLE_DATALINK_UART_BAUD 10500000)

# The Wi-Fi network the Wi-Fi module joins; empty leaves its Wi-Fi off.
set(QUADRILLE_WIFI_SSID "")
set(QUADRILLE_WIFI_PASSWORD "")
