#!/usr/bin/env bash
# Starts Gazebo on the world of the simulated drone, running, until Ctrl-C or its window is closed
# (docs/process/setup.md).
#
# One Gazebo at a time: of two with one GZ_PARTITION, only the first lets the program of the drone
# join.
#
# It first builds the plugin of the drone, which Gazebo loads, and with its window, the plugins of
# the window.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/gazebo.sh                 with its window, on the display of the host
#   scripts/gazebo.sh --headless      without: the onboard view is still drawn, with no display
set -euo pipefail

usage="usage: scripts/gazebo.sh [--headless]"
options=(-r)
headless=

for option; do
    case $option in
        --headless)
            [ -z "$headless" ] || { echo "$usage" >&2; exit 1; }
            headless=1
            options+=(-s --headless-rendering)
            ;;
        *)
            echo "$usage" >&2
            exit 1
            ;;
    esac
done

[ -n "$headless" ] || [ -n "${DISPLAY-}" ] || {
    echo "ERROR: no display for the window of Gazebo; start it with --headless" >&2
    exit 1
}

if running=$(pgrep '^gz-sim-'); then
    echo "ERROR: Gazebo already runs, process" $running >&2
    exit 1
fi

"$(dirname "$0")/build.sh" linux quadrille-sim-plugin
plugin_dir=$(cd "$(dirname "$0")/../cpp/build/linux/lib/sim" && pwd)
export GZ_SIM_SYSTEM_PLUGIN_PATH=$plugin_dir${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}
if [ -z "$headless" ]; then
    for target in quadrille-sim-chase-camera quadrille-sim-sticks-panel; do
        "$(dirname "$0")/build.sh" linux "$target"
    done
    export GZ_GUI_PLUGIN_PATH=$plugin_dir${GZ_GUI_PLUGIN_PATH:+:$GZ_GUI_PLUGIN_PATH}
fi

world_dir=$(cd "$(dirname "$0")/../cpp/lib/sim/gazebo" && pwd)
export GZ_SIM_RESOURCE_PATH=$world_dir
exec gz sim "${options[@]}" "$world_dir/flight.sdf"
