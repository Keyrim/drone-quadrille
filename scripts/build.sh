#!/usr/bin/env bash
# Configures and builds one preset of cpp/, with the commands of docs/process/build.md. For
# esp32c3, loads the environment of ESP-IDF first, which the preset needs.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/build.sh <preset>                build every target of the preset
#   scripts/build.sh <preset> <target>...    build these targets, at once
#   scripts/build.sh <preset> --list         configure only, and list the programs of the preset
set -euo pipefail

preset=${1:?usage: scripts/build.sh <preset> [<target>...|--list]}
shift
targets=("$@")

cd "$(dirname "$0")/../cpp"
build="build/$preset"

# --list prints the programs only: what ESP-IDF and CMake say goes away, unless they fail.
log=/dev/stderr
if [[ ${targets[*]} == --list ]]; then
    log=$(mktemp)
    trap 'rm -f "$log"' EXIT
fi

if [[ $preset == esp32c3 ]]; then
    # shellcheck disable=SC1091 # in the image
    . "$IDF_PATH/export.sh" > /dev/null 2>> "$log" || { cat "$log" >&2; exit 1; }
fi

# The file API of CMake answers this query at each configure: cmake_programs.py reads its reply.
mkdir -p "$build/.cmake/api/v1/query"
touch "$build/.cmake/api/v1/query/codemodel-v2"

# One build of a preset at a time: gazebo.sh, backend.sh and fly.sh each build, and two CMake in one
# folder break each other. The lock goes with the script and its CMake, however they end.
exec {lock}> "$build/.lock"
flock --nonblock "$lock" || {
    echo "build.sh waits for another build of $preset" >&2
    flock "$lock"
}

cmake --preset "$preset" > /dev/null 2>> "$log" || { [[ $log == /dev/stderr ]] || cat "$log" >&2; exit 1; }

if [[ ${targets[*]} == --list ]]; then
    python3 -I ../scripts/cmake_programs.py "$build"
    exit 0
fi

# Without a target, every one of the preset.
[[ ${#targets[@]} -eq 0 ]] || targets=(--target "${targets[@]}")
cmake --build --preset "$preset" "${targets[@]}"
