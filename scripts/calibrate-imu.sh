#!/usr/bin/env bash
# Finds the calibration of the IMU of the flight controller board again (docs/process/setup.md):
# flashes imu-calibration-record, says each gesture when its time comes, with a beep, records the
# raw measures through the J-Link for 2 minutes, then prints the values to write in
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
# The time of each gesture, in seconds.
start=8
face=8
faces=5
turns=60
# The reset of the board and the J-Link take a few seconds before the first line.
margin=10

say() {
    printf '\a%s\n' "$1"
}

mkdir -p "$records"
echo "Leave the drone on level ground, away from metal, and do not touch it."
"$root/scripts/flash.sh" stm32f405 imu-calibration-record > "$record.flash" 2>&1 || {
    tail -n 20 "$record.flash" >&2
    echo "ERROR: the flash failed; its log: $record.flash" >&2
    exit 1
}

timeout $((margin + start + faces * face + turns)) "$root/scripts/logs.sh" stm32f405 \
    > "$record" 2>&1 &
logs=$!
trap 'kill "$logs" 2> /dev/null || true' EXIT

for ((waited = 0; waited < margin; waited++)); do
    grep -aq 'CAL ' "$record" && break
    sleep 1
done
grep -aq 'CAL ' "$record" || {
    tail -n 5 "$record" >&2
    echo "ERROR: no measure from the board: are the J-Link and the GY-86 plugged in?" >&2
    exit 1
}

say "1. Do not touch the drone: $start s."
sleep "$start"
say "2. Show its $faces other faces up, each held still for 3 s against something: nose up, nose
   down, one side up, the other side up, upside down. A beep every $face s says to change."
for ((shown = 1; shown <= faces; shown++)); do
    say "   Face $shown of $faces."
    sleep "$face"
done
say "3. Turn it slowly in every direction, upside down too, until the beep:
   about $turns s."
# timeout ends the logs with an error of its own.
wait "$logs" || true
trap - EXIT
say "Done. The record: $record"

echo
python3 -I "$root/scripts/imu_calibration.py" "$record"
