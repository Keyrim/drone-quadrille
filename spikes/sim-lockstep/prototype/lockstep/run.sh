#!/usr/bin/env bash
# Sandbox: one measurement run.  ./run.sh <out_dir> <world.sdf> <drone args or "-"> -- <actions...>
#   drone args: "-" = no drone, "L" = LOCKSTEP=1 sandbox, "U" = the same over UDP (world shapes_lockstep_udp.sdf), "C" = /clock sandbox; e.g. "L:1000" adds a period
#   actions: "sleep N" | "gz <gzctl args>" | "kill" (kill drone) | "drone" (start drone again) | "drone2" (a 2nd drone)
set -u
here=$(cd "$(dirname "$0")" && pwd); cpp=$(cd "$here/../../.." && pwd)
out=$1; world=$2; drone=$3; shift 4
mkdir -p "$out"
export GZ_PARTITION=ls$$_$RANDOM GZ_SIM_SYSTEM_PLUGIN_PATH=$cpp/build/lockstep
bin=$cpp/build/linux/app/sandbox/sandbox
gz sim -s -r "$world" > "$out/gz.log" 2>&1 & G=$!
sleep 3
n=0; D=; D2=
start_drone() {
  local mode=${drone%%:*} period=${drone#*:}; [ "$period" = "$drone" ] && period=1000
  if [ "$mode" = U ]; then LOCKSTEP=udp:14600 stdbuf -oL "$bin" "$period" > "$out/drone$n.log" 2>&1 &
  elif [ "$mode" = L ]; then LOCKSTEP=1 stdbuf -oL "$bin" "$period" > "$out/drone$n.log" 2>&1 &
  else stdbuf -oL "$bin" "$period" > "$out/drone$n.log" 2>&1 & fi
  echo $!
}
[ "$drone" != - ] && { n=$((n+1)); D=$(start_drone); }
for a in "$@"; do
  set -- $a
  echo "[$(date +%T.%N | cut -c1-12)] $a" >> "$out/actions.log"
  case $1 in
    sleep) sleep "$2" ;;
    gz) shift; WORLD=${WORLD:-shapes} "$here/../gzctl.sh" "$@" >> "$out/actions.log" 2>&1 ;;
    kill) kill "$D" ;;
    drone) n=$((n+1)); D=$(start_drone) ;;
    drone2) n=$((n+1)); D2=$(start_drone) ;;
  esac
done
[ -n "$D" ] && kill "$D" 2>/dev/null; [ -n "$D2" ] && kill "$D2" 2>/dev/null
sleep 0.3; kill "$G"; wait 2>/dev/null
