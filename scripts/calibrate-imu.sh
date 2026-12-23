#!/usr/bin/env bash
# Finds the calibration of the IMU of the flight controller board again (docs/process/setup.md):
# flashes imu-calibration-record, records the raw measures through the J-Link, says each gesture
# once the one before is seen, with a beep, then prints the values to write in
# cpp/lib/imu/include/imu/stm32f405/drone_imu_config.hpp, or what to do again. The record is kept,
# to compute them again with scripts/imu_calibration.py. The board keeps the recording program:
# flash another one after.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/calibrate-imu.sh
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
records="$root/cpp/build/imu-calibration"
record="$records/$(date +%Y-%m-%d-%H%M%S).log"

mkdir -p "$records"
echo "The GY-86 is fixed on the drone, its battery and its motors in place, away from metal."
echo "Leave the drone on level ground, and do not touch it."
"$root/scripts/flash.sh" stm32f405 imu-calibration-record > "$record.flash" 2>&1 || {
    tail -n 20 "$record.flash" >&2
    echo "ERROR: the flash failed; its log: $record.flash" >&2
    exit 1
}

# timeout, once stopped, stops logs.sh, which stops its J-Link server itself, by its trap; the time
# given to timeout is only a limit.
timeout 3600 "$root/scripts/logs.sh" stm32f405 > "$record" 2>&1 &
logs=$!
trap 'kill "$logs" 2> /dev/null || true' EXIT

python3 -I "$root/scripts/imu_calibration.py" --guide "$record" || {
    echo "The record: $record" >&2
    exit 1
}
kill "$logs" 2> /dev/null || true
wait "$logs" 2> /dev/null || true
trap - EXIT
echo "The record: $record"
echo
python3 -I "$root/scripts/imu_calibration.py" "$record"
