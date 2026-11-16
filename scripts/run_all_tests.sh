#!/usr/bin/env bash
# Final test campaign (M6): every suite runs on a freshly started system (stop -> start -> test -> stop),
# so a failure cannot cascade. Results: logs/final/<suite>.txt and logs/final/summary.txt
#   ./scripts/run_all_tests.sh [suite ...]     suites: unit m1 m2 m3 m4pick m4miss m5 m6
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
OUT="$ROOT/logs/final"
mkdir -p "$OUT"
SUITES=("$@")
[ ${#SUITES[@]} -eq 0 ] && SUITES=(unit m1 m2 m3 m4pick m4miss m5 m6)
CLEAN_ENV=(env -i HOME="$HOME" TERM="${TERM:-xterm}" PATH=/usr/local/bin:/usr/bin:/bin USER="$USER")
filter() { grep -vE "LOCALHOST_ONLY|localhost_only|^\s*$"; }

stop() { "$ROOT/stop_major_project.sh" >/dev/null 2>&1; sleep 3; }
bringup() {   # bringup.launch.py with args; waits for the stack (same readiness as the milestone runs)
  ( source "$ROOT/scripts/env.sh"; source "$ROOT/install/setup.bash"
    ros2 launch launch/bringup.launch.py "$@" > "$OUT/bringup_$SUITE.log" 2>&1 & )
  sleep 95
}
start_clean() {   # validates start_major_project.sh from a clean shell (no profile, no sourced ROS)
  "${CLEAN_ENV[@]}" bash --noprofile --norc -c "cd '$ROOT' && ./start_major_project.sh $*" \
    > "$OUT/start_$SUITE.log" 2>&1
  local rc=$?
  echo "start_major_project.sh (clean shell) exit $rc: $(grep -E 'Ready|\[start\] [a-zA-Z]' "$OUT/start_$SUITE.log" | tail -1)" \
    | sed 's/\x1b\[[0-9;]*m//g'
  return $rc
}
py() { ( source "$ROOT/scripts/env.sh"; source "$ROOT/install/setup.bash"; python3 "$@" ); }

for SUITE in "${SUITES[@]}"; do
  echo "=== $SUITE $(date +%H:%M:%S)"
  stop
  case $SUITE in
    unit) py -m pytest tests/unit -q 2>&1 | tail -3 ;;
    m1)
      ( source "$ROOT/scripts/env.sh"; source "$ROOT/install/setup.bash"
        ros2 launch launch/sim.launch.py > "$OUT/bringup_m1.log" 2>&1 & ); sleep 45
      ( source "$ROOT/scripts/env.sh"; source "$ROOT/install/setup.bash"
        timeout 70 python3 tests/simulation/check_sensors.py --window 40 > "$OUT/m1_sensors.txt" 2>&1 & )
      py tests/simulation/check_motion.py 2>&1 | filter; sleep 15; filter < "$OUT/m1_sensors.txt" ;;
    m2) bringup x:=3.0 y:=-1.4 yaw:=-1.5708 manip:=false execute:=false
        py tests/simulation/test_m2_scenarios.py 2>&1 | filter | grep -E "PASS|FAIL|passed|not ready|Traceback|Error:" ;;
    m3) bringup nav:=localization execute:=false   # M3 tests check TASK_VALID; no executor motion
        py tests/simulation/test_m3_navigation.py 2>&1 | filter | grep -E "PASS|FAIL|passed|not ready|Traceback|Error:" ;;
    m4pick) bringup nav:=localization x:=2.8 y:=-1.60 yaw:=-1.5708
        py tests/simulation/test_m4_manipulation.py --steps pick 2>&1 | filter | grep -E "PASS|FAIL|passed|not ready|Traceback|Error:" ;;
    m4miss) bringup nav:=localization x:=2.8 y:=-1.60 yaw:=-1.5708
        py tests/simulation/test_m4_manipulation.py --steps miss 2>&1 | filter | grep -E "PASS|FAIL|passed|not ready|Traceback|Error:" ;;
    m5) start_clean && py tests/simulation/test_m5_website.py --steps missing e2e cancel 2>&1 | filter \
          | grep -E "PASS|FAIL|passed|Traceback|Error:" ;;
    m6) start_clean && py tests/simulation/test_m6_failures.py --steps midroute sensor 2>&1 | filter \
          | grep -E "PASS|FAIL|passed|Traceback|Error:" ;;
    startstop)
      start_clean
      echo "website /api/health: $(curl -s -o /dev/null -w '%{http_code}' http://127.0.0.1:8000/api/health)"
      echo "project processes while running: $(for e in /proc/[0-9]*/environ; do grep -qz '^MAJOR_PROJECT_SESSION=1$' "$e" 2>/dev/null && echo x; done | wc -l)"
      "${CLEAN_ENV[@]}" bash --noprofile --norc -c "cd '$ROOT' && ./stop_major_project.sh"
      sleep 2
      echo "project processes after stop_major_project.sh: $(for e in /proc/[0-9]*/environ; do grep -qz '^MAJOR_PROJECT_SESSION=1$' "$e" 2>/dev/null && echo x; done | wc -l)"
      echo "gz servers after stop: $(pgrep -c -f lab_world.sdf)" ;;
    *) echo "unknown suite $SUITE" ;;
  esac 2>&1 | tee "$OUT/$SUITE.txt"
done
stop
echo "=== stop_major_project.sh: remaining project processes: $(for e in /proc/[0-9]*/environ; do grep -qz '^MAJOR_PROJECT_SESSION=1$' "$e" 2>/dev/null && echo x; done | wc -l)"
grep -hE "PASS|FAIL|passed|exit [0-9]" "$OUT"/{unit,m1,m2,m3,m4pick,m4miss,m5,m6}.txt 2>/dev/null > "$OUT/summary.txt"
