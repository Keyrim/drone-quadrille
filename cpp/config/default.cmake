# The configuration of the project: its default values, the same for every preset.
# cpp/config/local.cmake, not committed, may set any of them again (docs/process/build.md).

# The minimum level of the logs that are compiled: a log below it is not built, neither its call
# nor its text (docs/architecture/components/diag.md). One of TRACE DEBUG INFO WARNING ERROR FATAL
# NONE; NONE compiles no log.
set(QUADRILLE_LOG_MIN_LEVEL DEBUG)

# The UDP port of the backend on the laptop: the backend binds it, and a simulated
# flight-controller sends to it.
set(QUADRILLE_DATALINK_PORT 14700)

# The Wi-Fi network the Wi-Fi module joins; empty leaves its Wi-Fi off.
set(QUADRILLE_WIFI_SSID "")
set(QUADRILLE_WIFI_PASSWORD "")
