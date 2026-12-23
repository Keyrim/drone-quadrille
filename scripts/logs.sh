#!/usr/bin/env bash
# Shows the logs of a board, from its first line, until Ctrl-C (docs/process/setup.md):
# - stm32f405: read over RTT through the J-Link. The board is reset first, then the GDB server of
#   the J-Link is started; it serves RTT on a telnet port, and the reader connects to it. The
#   J-Link of the bench, an ST-LINK turned into a J-Link, stops reading RTT after a reset made
#   while it reads, so the reset cannot come after the reader. The lines written before the
#   reader connects wait in the RTT buffer of the board (1 KB) and come first. JLinkRTTLogger,
#   the tool made for it, does not find the control block of RTT through this J-Link.
#   The keys typed go to the board, over the same connection, for a program that reads some: in a
#   terminal, each one as it is typed, with no Enter, Ctrl-Z, Ctrl-S and Ctrl-Q included; those
#   typed before the connection are thrown away, and that of Ctrl-C (0x03) is sent in their place:
#   the program knows that keys may have been hit until then. With no terminal, the standard input
#   is sent as it comes, its ends of line too, which the program may take for keys; its end, or none
#   at all, only ends the keys. In the background of a terminal, none is sent.
#   Whatever ends the script, it first sends a last key, that of Ctrl-C (0x03): it tells the program
#   of the board that nobody reads any more. With the connection lost, no key works, and the
#   script, run again to reset the board, may not reach it: cut first the power of what it drives.
#   It starts nothing while the RTT port is taken, by a J-Link server left by a script killed by
#   SIGKILL for instance: it would connect to that one. The board is then not reset, and its program
#   goes on, with what it drives. A J-Link server that does not serve that port is not seen.
# - esp32c3: its USB serial port, in picocom; reset the module to see the first lines. ESPPORT
#   picks the port, /dev/ttyACM0 by default.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/logs.sh stm32f405|esp32c3
set -euo pipefail

usage="usage: scripts/logs.sh stm32f405|esp32c3"
preset=${1:?$usage}

# True in the foreground of a terminal. In its background, a change of its settings would stop the
# script.
holds_terminal() {
    local group foreground
    [[ -t 0 ]] || return
    read -r _ _ _ _ group _ _ foreground _ < "/proc/$$/stat"
    [[ $group == "$foreground" ]]
}

# True when a program of this machine listens on the TCP port $1. Read in /proc: the RTT port of the
# J-Link takes one client only, so it is watched rather than tried (no ss in the image).
listens() {
    awk -v port=":$(printf '%04X' "$1")" '$4 == "0A" && substr($2, length($2) - 4) == port { found = 1 }
        END { exit !found }' /proc/net/tcp /proc/net/tcp6
}

# The way out of the logs of the flight controller board, whatever ends them.
leave() {
    set +e
    # Nothing cuts it short: neither a second Ctrl-C, nor a connection that is lost.
    trap '' HUP INT PIPE TERM
    if [[ -n $keys ]]; then
        # No key may follow the last one.
        kill "$keys"
        wait "$keys"
        # The server passes the last key on to the board: it is given the time to.
        printf '\003' >&3 && sleep 0.3
    fi
    [[ -z $server ]] || kill "$server"
    rm -f "$script"
    if [[ -n $settings ]] && holds_terminal; then stty "$settings"; fi
} 2> /dev/null

case $preset in
    stm32f405)
        # A closed standard input becomes an empty one, before another file takes its number.
        { : <&0; } 2> /dev/null || exec < /dev/null

        rtt_port=19021
        ! listens "$rtt_port" || {
            echo "ERROR: the board was not reset, its program goes on: the RTT port $rtt_port is taken, by a J-Link server perhaps; find it with: pgrep -af JLink" >&2
            exit 1
        }
        script=$(mktemp)
        printf '%s\n' r g exit > "$script"
        server=
        keys=
        settings=
        trap leave EXIT

        # The reset comes first: the J-Link stops reading RTT after one made while it reads. It does
        # not read the keys.
        JLinkExe -device STM32F405RG -if SWD -speed 4000 -autoconnect 1 -NoGui 1 -ExitOnError 1 \
            -CommanderScript "$script" < /dev/null > /dev/null || {
            echo "ERROR: the reset of the board failed" >&2
            exit 1
        }

        # In a session of its own, out of reach of the Ctrl-C of the terminal: it carries the last
        # key.
        setsid JLinkGDBServerCLExe -device STM32F405RG -if SWD -speed 4000 -port 2331 -nogui \
            -silent -nohalt -RTTTelnetPort "$rtt_port" > /dev/null &
        server=$!

        # The server opens its RTT port once it is connected to the board.
        until listens "$rtt_port"; do
            kill -0 "$server" 2> /dev/null || { echo "ERROR: the J-Link GDB server stopped" >&2; exit 1; }
            sleep 0.1
        done
        exec 3<> "/dev/tcp/127.0.0.1/$rtt_port"

        # Each key is read as it is typed, not at each Enter. Ctrl-Z, Ctrl-S and Ctrl-Q are among
        # them: the terminal would suspend the script, or freeze the logs, and send none.
        if holds_terminal; then
            settings=$(stty -g)
            stty -icanon -ixon susp undef min 1 time 0
            # What the terminal kept until now was not typed for the program that has just started.
            # Each read ends after 0.1 s, or at a NUL. One key tells the program of those thrown away:
            # the next ones may be hit in the same hurry.
            while read -r -d '' -t 0.1; do :; done
            printf '\003' >&3
        fi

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
