#!/usr/bin/env bash
# Shows the logs of a board, from its first line, until Ctrl-C (docs/process/setup.md):
# - stm32f405: read over RTT through the J-Link. The board is reset first, then the GDB server of
#   the J-Link is started; it serves RTT on a telnet port, and the reader connects to it. The
#   J-Link of the bench, an ST-LINK turned into a J-Link, stops reading RTT after a reset made
#   while it reads, so the reset cannot come after the reader. The lines written before the
#   reader connects wait in the RTT buffer of the board (1 KB) and come first. JLinkRTTLogger,
#   the tool made for it, does not find the control block of RTT through this J-Link.
#   What is typed goes to the board, over the same connection, at each Enter: the keys of a program
#   that reads some. With no terminal, the standard input is sent as it comes, and its end, or none
#   at all, only ends the keys.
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
        # A closed standard input becomes an empty one, before another file takes its number.
        { : <&0; } 2> /dev/null || exec < /dev/null

        rtt_port=19021
        script=$(mktemp)
        printf '%s\n' r g exit > "$script"
        server=
        keys=
        trap 'kill "$server" 2> /dev/null || true; kill "$keys" 2> /dev/null || true
            rm -f "$script"' EXIT

        # The reset comes first: the J-Link stops reading RTT after one made while it reads. It does
        # not read the keys.
        JLinkExe -device STM32F405RG -if SWD -speed 4000 -autoconnect 1 -NoGui 1 -ExitOnError 1 \
            -CommanderScript "$script" < /dev/null > /dev/null || {
            echo "ERROR: the reset of the board failed" >&2
            exit 1
        }

        JLinkGDBServerCLExe -device STM32F405RG -if SWD -speed 4000 -port 2331 -nogui -silent \
            -nohalt -RTTTelnetPort "$rtt_port" > /dev/null &
        server=$!

        # The server opens its RTT port once it is connected to the board. It takes one client
        # only, so the port is watched in /proc rather than tried (no ss in the image).
        hex_port=$(printf '%04X' "$rtt_port")
        until awk -v port=":$hex_port" '$4 == "0A" && substr($2, length($2) - 4) == port { found = 1 }
                END { exit !found }' /proc/net/tcp /proc/net/tcp6; do
            kill -0 "$server" 2> /dev/null || { echo "ERROR: the J-Link GDB server stopped" >&2; exit 1; }
            sleep 0.1
        done
        exec 3<> "/dev/tcp/127.0.0.1/$rtt_port"

        # The keys, in the background. SIGTTIN is ignored: in a script run in the background of a
        # terminal, this read would stop the logs with it, and fails instead.
        (trap '' TTIN && exec cat) <&0 >&3 2> /dev/null &
        keys=$!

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
