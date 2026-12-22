#!/usr/bin/env bash
# Builds a program, then opens it in gdb (docs/process/setup.md):
# - linux: the program runs on the laptop, under gdb;
# - stm32f405: the program is loaded on the flight controller board through the J-Link, and
#   gdb stops it at its reset; the GDB server of the J-Link runs for the session only, and
#   shows the tasks of FreeRTOS as threads (`info threads`).
# The Wi-Fi module is not debugged.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/debug.sh linux <target>
#   scripts/debug.sh stm32f405 <target>
#   scripts/debug.sh <preset>              list the targets, and pick one in a terminal
set -euo pipefail

usage="usage: scripts/debug.sh linux|stm32f405 <target>"
preset=${1:?$usage}
target=${2:-}

root="$(cd "$(dirname "$0")/.." && pwd)"
build="$root/cpp/build/$preset"

[[ $preset == linux || $preset == stm32f405 ]] || { echo "$usage" >&2; exit 1; }

# With no target: the programs of the preset, to pick one from in a terminal.
if [[ -z $target ]]; then
    mapfile -t targets < <("$root/scripts/build.sh" "$preset" --list)
    if [[ ! -t 0 ]]; then
        echo "$usage" >&2
        printf 'Targets of %s:\n' "$preset" >&2
        printf '  %s\n' "${targets[@]}" >&2
        exit 1
    fi
    PS3="Target of $preset: "
    select target in "${targets[@]}"; do
        [[ -n $target ]] && break
    done
    [[ -n $target ]] || exit 1
fi

"$root/scripts/build.sh" "$preset" "$target"

# The one that CMake names: an older one of the same name may be elsewhere in the build folder.
program=$(python3 -I "$root/scripts/cmake_programs.py" "$build" "$target")

if [[ $preset == linux ]]; then
    exec gdb "$program"
fi

JLinkGDBServerCLExe -device STM32F405RG -if SWD -speed 4000 -port 2331 -nogui -silent \
    -rtos /opt/SEGGER/JLink/GDBServer/RTOSPlugin_FreeRTOS.so &
server=$!
trap 'kill "$server" 2> /dev/null' EXIT

# The server listens once it has reached the board.
for _ in {1..50}; do
    if (exec 3<> /dev/tcp/localhost/2331) 2> /dev/null; then
        break
    fi
    kill -0 "$server" 2> /dev/null || { echo "ERROR: the J-Link GDB server stopped" >&2; exit 1; }
    sleep 0.1
done

gdb-multiarch -ex "target remote localhost:2331" -ex "monitor reset" -ex load \
    -ex "monitor reset" "$program"
