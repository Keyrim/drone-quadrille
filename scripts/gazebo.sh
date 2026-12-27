#!/usr/bin/env bash
# Starts Gazebo on a world of the simulated drone, running, until Ctrl-C or its window is closed
# (docs/process/setup.md).
#
# One Gazebo at a time: of two with one GZ_PARTITION, only the first lets the program of the drone
# join.
#
# It first builds the plugin of the drone, which Gazebo loads, and with its window, the plugins of
# the window. Then it downloads the world, the first time (scripts/gazebo_worlds.py).
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/gazebo.sh                              prints the list of the worlds
#   scripts/gazebo.sh --world <world>              with its window, on the display of the host
#   scripts/gazebo.sh --world <world> --headless   without: the onboard view is still drawn, with no
#                                                  display
set -euo pipefail

scripts=$(cd "$(dirname "$0")" && pwd)
usage="usage: scripts/gazebo.sh --world <world> [--headless]"
options=(-r)
headless=
world=

wrong_usage() {
    echo "$usage" >&2
    exit 1
}

while [ $# -gt 0 ]; do
    case $1 in
        --headless)
            [ -z "$headless" ] || wrong_usage
            headless=1
            options+=(-s --headless-rendering)
            shift
            ;;
        --world)
            [ -z "$world" ] || wrong_usage
            # Without a name after it, the list too.
            world=${2-}
            [ -n "$world" ] || break
            shift 2
            ;;
        *)
            wrong_usage
            ;;
    esac
done

[ -n "$world" ] || {
    echo "$usage"
    exec python3 -I "$scripts/gazebo_worlds.py"
}

[ -n "$headless" ] || [ -n "${DISPLAY-}" ] || {
    echo "ERROR: no display for the window of Gazebo; start it with --headless" >&2
    exit 1
}

if running=$(pgrep '^gz-sim-'); then
    echo "ERROR: Gazebo already runs, process" $running >&2
    exit 1
fi

targets=(quadrille-sim-plugin)
[ -n "$headless" ] || targets+=(quadrille-sim-chase-camera quadrille-sim-sticks-panel)
"$scripts/build.sh" linux "${targets[@]}"
plugin_dir=$(cd "$scripts/../cpp/build/linux/lib/sim" && pwd)
export GZ_SIM_SYSTEM_PLUGIN_PATH=$plugin_dir${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}
if [ -z "$headless" ]; then
    export GZ_GUI_PLUGIN_PATH=$plugin_dir${GZ_GUI_PLUGIN_PATH:+:$GZ_GUI_PLUGIN_PATH}
fi

# Two lines: the file of the world, and where its models are.
made=$(python3 -I "$scripts/gazebo_worlds.py" "$world")
{
    read -r world_file
    read -r GZ_SIM_RESOURCE_PATH
} <<< "$made"
export GZ_SIM_RESOURCE_PATH
exec gz sim "${options[@]}" "$world_file"
