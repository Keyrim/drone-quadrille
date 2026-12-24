#!/usr/bin/env bash
# Finds the calibration of the IMU of the flight controller board again (docs/process/setup.md):
# flashes imu-calibration-record, records the raw measures through the J-Link, says each gesture
# once the one before is seen, with a beep, then prints the values to write in
# cpp/lib/imu/include/imu/stm32f405/drone_imu_config.hpp, or what to do again. The record is kept,
# to compute them again with scripts/imu_calibration.py. The board keeps the recording program:
# flash another one after.
#
# PROPELLERS REMOVED, before it is run: the whole drone is turned by hand, with its battery, which
# powers the ESC too. The program flashed before may have armed the ESC, and the recording one does
# not drive its lines, which float: what the ESC makes of them is not known.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/calibrate-imu.sh
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
records="$root/cpp/build/imu-calibration"
record="$records/$(date +%Y-%m-%d-%H%M%S).log"

mkdir -p "$records"
echo "REMOVE THE PROPELLERS. If they are on, stop here, by Ctrl-C, and cut the power of the ESC first:"
echo "the board is about to be flashed, then you turn the drone by hand."
echo "The GY-86 is fixed on the drone, its battery and its motors in place, away from metal."
echo "Leave the drone on level ground, and do not touch it."
if [[ -t 0 ]]; then
    read -r -p "Enter, once the propellers are removed: "
fi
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
