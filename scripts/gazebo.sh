#!/usr/bin/env bash
# Starts Gazebo on the world of the simulated drone, running, until Ctrl-C or its window is closed
# (docs/process/setup.md).
#
# One Gazebo at a time: two would send two clocks to the same drone.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/gazebo.sh               with its window, on the display of the host
#   scripts/gazebo.sh --headless    without
set -euo pipefail

usage="usage: scripts/gazebo.sh [--headless]"
options=(-r)

[ $# -le 1 ] || {
    echo "$usage" >&2
    exit 1
}

case ${1-} in
    "")
        [ -n "${DISPLAY-}" ] || {
            echo "ERROR: no display for the window of Gazebo; start it with --headless" >&2
            exit 1
        }
        ;;
    --headless)
        options+=(-s)
        ;;
    *)
        echo "$usage" >&2
        exit 1
        ;;
esac

if running=$(pgrep '^gz-sim-'); then
    echo "ERROR: Gazebo already runs, process" $running >&2
    exit 1
fi

world_dir=$(cd "$(dirname "$0")/../cpp/lib/sim/gazebo" && pwd)
export GZ_SIM_RESOURCE_PATH=$world_dir
exec gz sim "${options[@]}" "$world_dir/flight.sdf"
