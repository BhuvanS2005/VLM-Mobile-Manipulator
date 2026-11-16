#!/usr/bin/env bash
# Safe shutdown: zero velocity, SIGINT the launch (lets nodes shut down), then TERM/KILL stragglers.
# Only touches processes started from scripts/env.sh (marker MAJOR_PROJECT_SESSION in their environment).
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$ROOT/scripts/env.sh"

SELF=$$
from_self() {   # true if pid $1 is this script or one of its helpers (they inherit the env marker)
  local p=$1 i
  for i in 1 2 3 4; do
    [ "$p" = "$SELF" ] && return 0
    p=$(awk '{print $4}' /proc/$p/stat 2>/dev/null) || return 1
    [ -z "$p" ] || [ "$p" -le 1 ] && return 1
  done
  return 1
}
project_pids() {
  local self=$$ p
  for e in /proc/[0-9]*/environ; do
    p=${e#/proc/}; p=${p%/environ}
    [ "$p" = "$self" ] || [ "$p" = "$BASHPID" ] && continue
    from_self "$p" && continue
    grep -qz '^MAJOR_PROJECT_SESSION=1$' "$e" 2>/dev/null || continue
    # never touch shells (e.g. a user terminal that sourced env.sh) or this script
    case "$(cat /proc/$p/comm 2>/dev/null)" in bash|sh|dash|zsh|fish|"") continue;; esac
    case "$(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null)" in *stop_major_project*) continue;; esac
    echo "$p"
  done
}
timeout 3 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1
gz_pids() {   # this project's Gazebo server/GUI, matched on our world file even without the marker
  local p
  for e in /proc/[0-9]*/cmdline; do
    p=${e#/proc/}; p=${p%/cmdline}
    case "$(cat /proc/$p/comm 2>/dev/null)" in bash|sh|dash|zsh|fish|"") continue;; esac
    from_self "$p" && continue
    # compare inside bash: a grep child would carry the pattern in its own command line
    [[ "$(tr '\0' ' ' < "$e" 2>/dev/null)" == *"$ROOT/worlds/lab_world.sdf"* ]] && echo "$p"
  done
}
all_pids() { { project_pids; gz_pids; } | sort -u; }
wait_gone() {   # $1 = seconds
  local end=$(( $(date +%s) + $1 ))
  while [ "$(date +%s)" -lt "$end" ]; do [ -z "$(all_pids)" ] && return 0; sleep 0.5; done
  return 1
}
TIMEOUT=${STOP_TIMEOUT:-20}
L=$(for p in $(project_pids); do tr '\0' ' ' < /proc/$p/cmdline | grep -q "ros2 launch" && echo $p; done)
[ -n "$L" ] && kill -INT $L 2>/dev/null
P=$(project_pids); [ -n "$P" ] && kill -INT $P 2>/dev/null   # standalone ros2 run nodes too
if ! wait_gone "$TIMEOUT"; then
  P=$(all_pids); [ -n "$P" ] && kill -TERM $P 2>/dev/null
  if ! wait_gone 5; then
    P=$(all_pids); [ -n "$P" ] && kill -KILL $P 2>/dev/null
    wait_gone 5
  fi
fi
LEFT=$(all_pids)
if [ -n "$LEFT" ]; then
  echo "major_project stop: WARNING, still running: $LEFT" >&2
  exit 1
fi
echo "major_project stopped (Gazebo server and all project processes have exited)"
