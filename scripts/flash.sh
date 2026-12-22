#!/usr/bin/env bash
# Builds a program of a board, then flashes it (docs/process/setup.md):
# - stm32f405: <target>.bin, through the J-Link, at the start of the flash;
# - esp32c3: the bootloader, the partition table and <target>.bin, through the USB serial of
#   the module, at the addresses of flash_project_args. ESPPORT picks the port, /dev/ttyACM0
#   by default. The module then waits in its bootloader, running nothing, until it is reset (its
#   button, or the RTS line of its USB serial port): the program starts when the developer
#   chooses, not at the flash.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/flash.sh stm32f405 <target>
#   scripts/flash.sh esp32c3 <target>
#   scripts/flash.sh <preset>              list the targets, and pick one in a terminal
set -euo pipefail

usage="usage: scripts/flash.sh stm32f405|esp32c3 <target>"
preset=${1:?$usage}
target=${2:-}

root="$(cd "$(dirname "$0")/.." && pwd)"
build="$root/cpp/build/$preset"

[[ $preset == stm32f405 || $preset == esp32c3 ]] || { echo "$usage" >&2; exit 1; }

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

# Sets image to the <target>.bin of the build, next to the program that CMake names: an older one
# of the same name may be elsewhere in the build folder.
find_image() {
    local program
    program=$(python3 -I "$root/scripts/cmake_programs.py" "$build" "$target")
    image=${program%.elf}.bin
    [[ -f $image ]] || { echo "ERROR: the build made no $image" >&2; exit 1; }
}

case $preset in
    stm32f405)
        find_image
        script=$(mktemp)
        trap 'rm -f "$script"' EXIT
        printf '%s\n' r "loadfile $image 0x08000000" r g exit > "$script"
        JLinkExe -device STM32F405RG -if SWD -speed 4000 -autoconnect 1 -NoGui 1 \
            -ExitOnError 1 -CommanderScript "$script"
        ;;
    esp32c3)
        # ESP-IDF makes the image of the gateway, the bootloader and the partition table in
        # targets of their own, of the default build: the program alone leaves the image of an
        # older build, which would be flashed. The board check makes all of its own.
        "$root/scripts/build.sh" "$preset"
        # ESP-IDF makes the image of one program per build, the one flash_project_args names: the
        # board check has its own build, in board-check/.
        find_image
        # shellcheck disable=SC1091 # in the image
        . "$IDF_PATH/export.sh" > /dev/null
        cd "$(dirname "$image")"
        esptool --chip esp32c3 --port "${ESPPORT:-/dev/ttyACM0}" --baud 460800 \
            --before default-reset --after no-reset write-flash @flash_project_args
        ;;
    *)
        echo "$usage" >&2
        exit 1
        ;;
esac
