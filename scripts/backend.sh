#!/usr/bin/env bash
# Builds the backend, then runs it until Ctrl-C (docs/process/setup.md).
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/backend.sh [<folder of the logs> [<YAML file of telemetry>]]
# By default, logs/ of the repository, and the example, cpp/config/telemetry.yaml.
set -euo pipefail

[ $# -le 2 ] || {
    echo "usage: scripts/backend.sh [<folder of the logs> [<YAML file of telemetry>]]" >&2
    exit 1
}

root=$(cd "$(dirname "$0")/.." && pwd)
"$root/scripts/build.sh" linux backend

# In the place of this script: Ctrl-C reaches the backend, which writes its last rows, then ends.
exec "$root/cpp/build/linux/app/backend/backend" \
    "${1:-$root/logs}" "${2:-$root/cpp/config/telemetry.yaml}"
