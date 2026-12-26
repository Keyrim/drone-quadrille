#!/usr/bin/env bash
# Plays flight sequences in Gazebo, with no window and nobody at the radio, and leaves one folder
# per sequence in the folder of the run, logs/sequences/<date>-<commit>/, which is the last line it
# prints (docs/process/sequences.md). It exits with 0 when each was played to its end, whatever
# became of the drone, with 1 otherwise.
#
# It first builds what it starts: the plugin of the drone, which Gazebo loads, the backend and
# flight-controller-scripted. scripts/play_sequences.py does the rest.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/play.sh                    every sequence of cpp/sequences/
#   scripts/play.sh <sequence>...      those named, without folder nor extension: hover
#   scripts/play.sh --filter kalman    the same, flown by the Kalman filter, and not by the simple one
set -euo pipefail

scripts=$(cd "$(dirname "$0")" && pwd)
for target in quadrille-sim-plugin backend flight-controller-scripted; do
    "$scripts/build.sh" linux "$target"
done

# In the place of this script, which so gets no signal of its own.
exec python3 -I "$scripts/play_sequences.py" "$@"
