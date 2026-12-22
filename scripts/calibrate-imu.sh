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
turns=60
# The reset of the board and the J-Link take a few seconds before the first line.
margin=10
# On the drone, and on the GY-86 alone (its mounting: docs/hardware/hardware.md). In this order, the
# board turns on its edge like a wheel, then over: the gravity sees it turn around its three axes.
faces=(
    "nose up          (the Y arrow of the GY-86 down)"
    "left side up     (its X arrow up)"
    "nose down        (its Y arrow up)"
    "right side up    (its X arrow down)"
    "upside down      (its chips down)"
)

say() {
    printf '\a%s\n' "$1"
}

fail() {
    tail -n 5 "$record" >&2
    echo "ERROR: $1 The record: $record" >&2
    exit 1
}

# Waits for the time of a gesture, and stops at once when the board tells nothing more.
hold() {
    local second size last=-1 silent=0
    for ((second = 0; second < $1; second++)); do
        sleep 1
        size=$(stat -c %s "$record")
        silent=$((size > last ? 0 : silent + 1))
        last=$size
        ((silent < 3)) || fail "the board tells nothing more: check the wires of the J-Link."
    done
}

mkdir -p "$records"
echo "The GY-86 is fixed on the drone, its battery and its motors in place, away from metal."
echo "Leave the drone on level ground, and do not touch it."
"$root/scripts/flash.sh" stm32f405 imu-calibration-record > "$record.flash" 2>&1 || {
    tail -n 20 "$record.flash" >&2
    echo "ERROR: the flash failed; its log: $record.flash" >&2
    exit 1
}

# timeout, once stopped, stops all that logs.sh started; its own time is only a limit.
timeout $((margin + start + ${#faces[@]} * face + turns + 60)) \
    "$root/scripts/logs.sh" stm32f405 > "$record" 2>&1 &
logs=$!
trap 'kill "$logs" 2> /dev/null || true' EXIT

for ((waited = 0; waited < margin; waited++)); do
    grep -aq 'CAL ' "$record" && break
    sleep 1
done
grep -aq 'CAL ' "$record" || fail "no measure from the board: check the wires of the GY-86."

say "1. Do not touch the drone."
hold "$start"
# The compass is read from the first line on: lost there, it stays so.
! grep -aq 'CAL .* lost' "$record" || fail "the compass of the GY-86 does not answer: check its wires."
say "2. At each beep, show the next face up, against something, and hold it still. Go from one to
   the next without laying the drone flat in between, and not too fast."
for name in "${faces[@]}"; do
    say "   $name"
    hold "$face"
done
say "3. Turn it slowly in every direction, upside down too, until the beep: about $turns s."
hold "$turns"
kill "$logs" 2> /dev/null || true
wait "$logs" 2> /dev/null || true
trap - EXIT
say "Done. The record: $record"

echo
python3 -I "$root/scripts/imu_calibration.py" "$record"
