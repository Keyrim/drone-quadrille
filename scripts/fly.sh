#!/usr/bin/env bash
# Runs flight-controller-sim in a Gazebo already started (scripts/gazebo.sh), to fly again after a
# crash: at each Enter, it stops the program, puts the drone back at its start, and starts the
# program again (docs/process/setup.md). Ctrl-C ends it, and the program with it.
#
# A new program each time: the gyroscope does not see the drone being moved.
#
# Gazebo keeps the speed of a drone that it moves, so the drone is put back once it rests.
#
# It refuses to start while another program commands the motors of the drone.
#
# Usage, in the devcontainer, from anywhere in the repository, with the GZ_PARTITION of that
# Gazebo if it has one:
#   scripts/fly.sh
set -euo pipefail

usage="usage: scripts/fly.sh"
[ $# -eq 0 ] || { echo "$usage" >&2; exit 1; }

program=$(cd "$(dirname "$0")/.." && pwd)/cpp/build/linux/app/flight-controller/sim/flight-controller-sim
[ -x "$program" ] || {
    echo "ERROR: flight-controller-sim is not built: scripts/build.sh linux flight-controller-sim" >&2
    exit 1
}

# The world of the drone, in this partition: its service that moves the drone has a provider.
set_pose=/world/flight/set_pose
if ! mapfile -t gazebo < <(pgrep '^gz-sim-') || [ ${#gazebo[@]} -eq 0 ] ||
    ! gz service -i -s "$set_pose" | grep -q 'gz.msgs.Pose'; then
    echo "ERROR: no Gazebo runs the world of the drone: start it first, with scripts/gazebo.sh" >&2
    exit 1
fi

# One program at a time commands the motors: with two, the stops of one come between the commands of
# the other. Gazebo tells it, whatever the program is; pgrep, which sees 15 characters of a name,
# only helps to find it.
motors=/quad/command/motor_speed
commanders=$(gz topic -i -t "$motors") || true
case $commanders in
    "No publishers on topic"*) ;;
    "Publishers "*)
        echo "ERROR: another program commands the motors of the drone: stop it first" >&2
        pgrep -a '^(flight-controll|(attitude|flight|motor)-sim-ch)' >&2 || true
        exit 1
        ;;
    *)
        echo "ERROR: Gazebo did not tell what commands the motors: ${commanders:-no answer}" >&2
        exit 1
        ;;
esac

pid=

stop_program() {
    [ -n "$pid" ] || return 0
    kill "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
    pid=
}

trap 'exit 0' INT TERM HUP
trap "trap '' INT TERM HUP; stop_program" EXIT

start_program() {
    "$program" </dev/null &
    pid=$!
    echo "fly.sh: Enter puts the drone back, Ctrl-C ends."
    echo "fly.sh: to arm: move a stick, throttle down, then the arm switch (A) off, then on."
}

check_gazebo() {
    local process
    for process in "${gazebo[@]}"; do
        kill -0 "$process" 2>/dev/null || {
            echo "ERROR: Gazebo stopped" >&2
            exit 1
        }
    done
}

# The position and the orientation of the drone, seven numbers, or nothing if Gazebo gave none. A
# value that is 0 is left out of the message.
drone_pose() {
    timeout 5 gz topic -e -n 1 -t /world/flight/dynamic_pose/info | awk '
        /^pose \{/ { drone = 0 }
        $1 == "name:" && $2 == "\"quad\"" { drone = 1; seen = 1 }
        drone && $1 == "position" { part = "p" }
        drone && $1 == "orientation" { part = "o" }
        drone && $1 ~ /^[xyzw]:$/ { value[part substr($1, 1, 1)] = $2 }
        END {
            if (seen)
                print value["px"] + 0, value["py"] + 0, value["pz"] + 0, value["ox"] + 0,
                    value["oy"] + 0, value["oz"] + 0, value["ow"] + 0
        }'
}

# Whether two poses of the drone are the same, to 1 cm, and about 1 degree.
same_pose() {
    awk -v before="$1" -v after="$2" 'BEGIN {
        if (split(before, a, " ") != 7 || split(after, b, " ") != 7)
            exit 1
        for (i = 1; i <= 7; i++)
            if (a[i] - b[i] > 0.01 || b[i] - a[i] > 0.01)
                exit 1
    }'
}

wait_for_rest() {
    local before after said=
    after=$(drone_pose) || true
    while true; do
        before=$after
        sleep 0.2
        check_gazebo
        after=$(drone_pose) || true
        same_pose "$before" "$after" && return
        [ -n "$said" ] || echo "fly.sh: the drone still moves: it is put back once it rests."
        said=1
    done
}

put_drone_back() {
    local answer
    answer=$(gz service -s "$set_pose" --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
        --timeout 2000 --req 'name: "quad" position { z: 0.035 } orientation { w: 1 }') || true
    [ "$answer" = "data: true" ] || {
        check_gazebo
        echo "ERROR: Gazebo did not put the drone back: ${answer:-no answer}" >&2
        exit 1
    }
}

start_program
while true; do
    # One second at most: the program and Gazebo are looked at in between.
    entered=0
    read -r -t 1 _ || entered=$?
    check_gazebo
    if ! kill -0 "$pid" 2>/dev/null; then
        status=0
        wait "$pid" || status=$?
        pid=
        echo "fly.sh: flight-controller-sim ended by itself, status $status" >&2
        exit "$status"
    fi
    if [ "$entered" -eq 0 ]; then
        stop_program
        wait_for_rest
        put_drone_back
        # The Enters pressed meanwhile ask for this same restart.
        while read -r -t 0 && read -r _; do :; done
        start_program
    elif [ "$entered" -le 128 ]; then
        # No more input, no more Enter.
        exit 0
    fi
done
