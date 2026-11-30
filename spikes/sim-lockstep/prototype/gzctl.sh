#!/usr/bin/env bash
# Control a running Gazebo world: ./gzctl.sh <cmd> [arg]   (WORLD=shapes by default)
#   pause | play | step N | rtf X | dt SECONDS (max step size) | reset
#   set_physics sets both: 'rtf' resets the step to DT (1 ms by default), 'dt' the RTF to RTF (1).
#   So: DT=0.004 gzctl.sh rtf 4. 'rtf 0' is ignored by gz-sim 10.7: use 'rtf 100' for max speed.
set -euo pipefail
W=${WORLD:-shapes}
ctl() { gz service -s /world/$W/control --reqtype gz.msgs.WorldControl \
          --reptype gz.msgs.Boolean --timeout 2000 --req "$1"; }
phys() { gz service -s /world/$W/set_physics --reqtype gz.msgs.Physics \
          --reptype gz.msgs.Boolean --timeout 2000 --req "$1"; }
case "${1:-}" in
  pause) ctl 'pause: true' ;;
  play)  ctl 'pause: false' ;;
  step)  ctl "pause: true, multi_step: ${2:-1}" ;;
  rtf)   phys "max_step_size: ${DT:-0.001}, real_time_factor: $2" ;;
  dt)    phys "max_step_size: $2, real_time_factor: ${RTF:-1}" ;;
  reset) ctl 'reset: {all: true}' ;;
  *) sed -n '2,6p' "$0"; exit 1 ;;
esac
