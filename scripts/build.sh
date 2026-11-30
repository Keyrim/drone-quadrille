#!/usr/bin/env bash
# Configures and builds one preset of cpp/, with the commands of docs/process/build.md. For
# esp32c3, loads the environment of ESP-IDF first, which the preset needs.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/build.sh <preset>             build every target of the preset
#   scripts/build.sh <preset> <target>    build one target
#   scripts/build.sh <preset> --list     configure only, and list the programs of the preset
set -euo pipefail

preset=${1:?usage: scripts/build.sh <preset> [<target>|--list]}
target=${2:-}

cd "$(dirname "$0")/../cpp"
build="build/$preset"

if [[ $preset == esp32c3 ]]; then
    # shellcheck disable=SC1091 # in the image
    . "$IDF_PATH/export.sh" > /dev/null
fi

# The file API of CMake answers this query at each configure: --list reads its reply.
mkdir -p "$build/.cmake/api/v1/query"
touch "$build/.cmake/api/v1/query/codemodel-v2"
cmake --preset "$preset" > /dev/null

if [[ $target == --list ]]; then
    python3 -I - "$build" << 'PYTHON'
import json, pathlib, sys
reply = pathlib.Path(sys.argv[1], ".cmake/api/v1/reply")
index = json.loads(max(reply.glob("index-*.json")).read_text())
model = json.loads((reply / index["reply"]["codemodel-v2"]["jsonFile"]).read_text())
for entry in model["configurations"][0]["targets"]:
    target = json.loads((reply / entry["jsonFile"]).read_text())
    if target["type"] == "EXECUTABLE":
        print(target["name"])
PYTHON
    exit 0
fi

cmake --build --preset "$preset" ${target:+--target "$target"}
