#!/usr/bin/env bash
# Shows the logs of a board, from its first line, until Ctrl-C (docs/process/setup.md):
# - stm32f405: read over RTT through the J-Link. The GDB server of the J-Link serves RTT on a
#   telnet port; the reader connects first, then the board is reset, so that no line is read
#   before it is there. The lines of the previous run that nobody read come first. JLinkRTTLogger,
#   the tool made for it, does not find the control block of RTT through the J-Link of the
#   bench, an ST-LINK turned into a J-Link.
# - esp32c3: its USB serial port, in picocom; reset the module to see the first lines. ESPPORT
#   picks the port, /dev/ttyACM0 by default.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/logs.sh stm32f405|esp32c3
set -euo pipefail

usage="usage: scripts/logs.sh stm32f405|esp32c3"
preset=${1:?$usage}

case $preset in
    stm32f405)
        rtt_port=19021
        script=$(mktemp)
        printf '%s\n' r g exit > "$script"
        JLinkGDBServerCLExe -device STM32F405RG -if SWD -speed 4000 -port 2331 -nogui -silent \
            -nohalt -RTTTelnetPort "$rtt_port" > /dev/null &
        server=$!
        trap 'kill "$server" 2> /dev/null; rm -f "$script"' EXIT

        # The server opens its RTT port once it is connected to the board. It takes one client
        # only, so the port is watched in /proc rather than tried (no ss in the image).
        hex_port=$(printf '%04X' "$rtt_port")
        until awk -v port=":$hex_port" '$4 == "0A" && substr($2, length($2) - 4) == port { found = 1 }
                END { exit !found }' /proc/net/tcp /proc/net/tcp6; do
            kill -0 "$server" 2> /dev/null || { echo "ERROR: the J-Link GDB server stopped" >&2; exit 1; }
            sleep 0.1
        done
        exec 3<> "/dev/tcp/127.0.0.1/$rtt_port"

        # The reset, through a second connection to the J-Link, once the reader is connected.
        JLinkExe -device STM32F405RG -if SWD -speed 4000 -autoconnect 1 -NoGui 1 -ExitOnError 1 \
            -CommanderScript "$script" > /dev/null

        cat <&3
        ;;
    esp32c3)
        exec picocom "${ESPPORT:-/dev/ttyACM0}"
        ;;
    *)
        echo "$usage" >&2
        exit 1
        ;;
esac
