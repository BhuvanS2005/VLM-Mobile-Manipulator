#!/usr/bin/env bash
# One-command startup with readiness checks. Each stage starts only when what it depends on is ready:
#   1 Gazebo + world, robot spawn, bridges, controllers    5 perception (map frame needed)
#   2 MoveIt move_group + grasp server                     6 language, verification, task executor
#   3 arm to the observe pose (MoveIt-validated)           7 website backend -> prints the URL
#   4 localization (AMCL) + Nav2
# Usage: ./start_major_project.sh [--x X --y Y --yaw YAW] [--gui] [--no-build]
#        (start pose default = robot_start in config/world/lab_layout.yaml)
# (no set -u: ROS setup scripts reference unset variables)
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
X="" Y="" YAW="" GUI=false BUILD=true
while [ $# -gt 0 ]; do
  case "$1" in
    --x) X="$2"; shift 2;; --y) Y="$2"; shift 2;; --yaw) YAW="$2"; shift 2;;
    --gui) GUI=true; shift;; --no-build) BUILD=false; shift;;
    -h|--help) sed -n 2,8p "$0"; exit 0;;
    *) echo "unknown option $1"; exit 2;;
  esac
done
RUN="$ROOT/logs/run_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"
say()  { printf '\033[1;34m[start]\033[0m %s\n' "$*"; }
fail() { printf '\033[1;31m[start] %s\033[0m\n' "$*"; [ -n "${2:-}" ] && { echo "--- last 30 lines of $2"; tail -30 "$2"; }
         "$ROOT/stop_major_project.sh" >/dev/null 2>&1; exit 1; }

# ---------------------------------------------------------------- dependency checks
[ -f /opt/ros/jazzy/setup.bash ] || fail "ROS 2 Jazzy not found (/opt/ros/jazzy)"
source "$ROOT/scripts/env.sh"
for c in ros2 gz colcon ollama curl; do command -v $c >/dev/null || fail "missing command: $c"; done
python3 -c "import fastapi, uvicorn, jsonschema, cv2, yaml" 2>/dev/null || \
  fail "missing Python packages (see requirements.txt / docs/architecture/inspection.md)"
for p in nav2_bringup slam_toolbox moveit_ros_move_group ros_gz_sim gz_ros2_control robot_localization; do
  ros2 pkg prefix $p >/dev/null 2>&1 || fail "missing ROS package: $p"
done
curl -s -m 3 http://localhost:11434/api/tags >/dev/null || fail "Ollama server is not running (ollama serve)"
curl -s -m 3 http://localhost:11434/api/tags | grep -q '"qwen2.5vl:3b"' || fail "model missing: ollama pull qwen2.5vl:3b"
[ -f "$ROOT/maps/lab.yaml" ] || fail "no map: run 'bringup.launch.py nav:=mapping' + scripts/build_map.py first"
if pgrep -f "lab_world.sdf" >/dev/null; then fail "the simulation is already running: ./stop_major_project.sh"; fi
say "dependencies OK (logs: $RUN)"

# ---------------------------------------------------------------- build if needed
if $BUILD; then
  if [ ! -f "$ROOT/install/setup.bash" ] || [ -n "$(find "$ROOT/src" -newer "$ROOT/install/.built" -type f 2>/dev/null | head -1)" ] \
     || [ ! -f "$ROOT/install/.built" ]; then
    say "building workspace..."
    colcon build --base-paths src --symlink-install > "$RUN/build.log" 2>&1 || fail "build failed" "$RUN/build.log"
    touch "$ROOT/install/.built"
  fi
fi
source "$ROOT/install/setup.bash"

# start pose (needed by Gazebo spawn and AMCL)
read -r SX SY SYAW < <(python3 - "$X" "$Y" "$YAW" <<'EOF'
import sys, yaml
s = yaml.safe_load(open('config/world/lab_layout.yaml'))['robot_start']
v = [a if a else str(s.get(k, 0.0)) for a, k in zip(sys.argv[1:], ('x', 'y', 'yaw'))]
print(*v)
EOF
)
W() { python3 "$ROOT/scripts/wait_ready.py" "$@"; }
bg() { local name=$1; shift; "$@" > "$RUN/$name.log" 2>&1 & }
P="--ros-args -p use_sim_time:=true"

# ---------------------------------------------------------------- 1 simulation
say "1/7 Gazebo + world + robot ($SX, $SY, yaw $SYAW) + bridges + controllers"
bg sim ros2 launch launch/sim.launch.py x:=$SX y:=$SY yaw:=$SYAW gui:=$GUI map_to_odom:=false
W --timeout 180 --topic /clock --topic /scan --topic /joint_states \
  --action /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  --action /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  || fail "simulation not ready" "$RUN/sim.log"

# ---------------------------------------------------------------- 2 MoveIt + grasp server
say "2/7 MoveIt move_group + grasp server"
bg manipulation ros2 launch launch/manipulation.launch.py
W --timeout 120 --action /move_action moveit_msgs/action/MoveGroup \
  --service /check_state_validity moveit_msgs/srv/GetStateValidity \
  --action /manipulation/pick mm_interfaces/action/Pick || fail "MoveIt not ready" "$RUN/manipulation.log"

# ---------------------------------------------------------------- 3 arm observe pose
say "3/7 arm -> observe pose (path validated by MoveIt)"
timeout 120 ros2 run robot_control arm_posture $P --params-file config/controllers/arm_poses.yaml \
  > "$RUN/arm_posture.log" 2>&1 || fail "arm posture failed" "$RUN/arm_posture.log"

# ---------------------------------------------------------------- 4 localization + Nav2
say "4/7 localization (AMCL on maps/lab.yaml) + Nav2"
bg navigation ros2 launch launch/navigation.launch.py mode:=localization x:=$SX y:=$SY yaw:=$SYAW
W --timeout 150 --localization-ok --topic /scan_filtered \
  --action /navigate_to_pose nav2_msgs/action/NavigateToPose \
  --action /navigation/approach mm_interfaces/action/ApproachTarget || fail "navigation not ready" "$RUN/navigation.log"

# ---------------------------------------------------------------- 5 perception (needs the map frame from AMCL)
say "5/7 perception"
bg perception ros2 run perception object_perception $P --params-file config/perception/perception.yaml
W --timeout 90 --topic /perception/objects --topic /perception/surfaces || fail "perception not ready" "$RUN/perception.log"

# ---------------------------------------------------------------- 6 language, verification, executor
say "6/7 language understanding, task verification, task executor"
bg language ros2 run language_understanding command_parser $P --params-file config/language/language.yaml
bg verifier ros2 run task_verification task_verifier $P --params-file config/verification/verification.yaml --params-file config/place_spot.yaml
HOME_POSE=$(python3 -c "import sys; print(', '.join(str(float(v)) for v in sys.argv[1:]))" $SX $SY $SYAW)
bg executor ros2 run task_planning task_executor $P -p "home_pose:=[$HOME_POSE]" -p home_configured:=true
W --timeout 60 --service /language/parse_command mm_interfaces/srv/ParseCommand \
  --service /verification/verify_task mm_interfaces/srv/VerifyTask \
  --service /task/submit mm_interfaces/srv/SubmitCommand || fail "task nodes not ready" "$RUN/executor.log"

# ---------------------------------------------------------------- 7 website
say "7/7 website backend"
bg web ros2 run user_interface web_bridge $P
W --timeout 30 --http http://127.0.0.1:8000/api/health || fail "website not ready" "$RUN/web.log"

printf '\n\033[1;32m  Ready: open http://127.0.0.1:8000\033[0m\n'
echo "  First click 'Survey environment' so the robot looks around, then type a command."
echo "  Logs: $RUN    Stop: ./stop_major_project.sh"
