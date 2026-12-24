#!/usr/bin/env bash
# Starts Gazebo on the world of the simulated drone, running, until Ctrl-C or its window is closed
# (docs/process/setup.md).
#
# The drone flies with an autopilot, which hides the commands of its motors; with --own-motors, it
# has none, and its motors turn at the speeds that its program gives.
#
# One Gazebo at a time: of two with one GZ_PARTITION, only the first lets the program of the drone
# join.
#
# It first builds the plugin of the drone, which Gazebo loads.
#
# Usage, in the devcontainer, from anywhere in the repository, the options in any order:
#   scripts/gazebo.sh                 with its window, on the display of the host
#   scripts/gazebo.sh --headless      without
#   scripts/gazebo.sh --own-motors    with the drone without an autopilot
set -euo pipefail

usage="usage: scripts/gazebo.sh [--headless] [--own-motors]"
options=(-r)
headless=
drone=autopilot

for option; do
    case $option in
        --headless)
            [ -z "$headless" ] || { echo "$usage" >&2; exit 1; }
            headless=1
            options+=(-s)
            ;;
        --own-motors)
            [ "$drone" = autopilot ] || { echo "$usage" >&2; exit 1; }
            drone=own-motors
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

world_dir=$(cd "$(dirname "$0")/../cpp/lib/sim/gazebo" && pwd)
export GZ_SIM_RESOURCE_PATH=$world_dir/$drone:$world_dir/common
exec gz sim "${options[@]}" "$world_dir/flight.sdf"
