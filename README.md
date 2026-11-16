# VLM-Based Interface and Control for a Mobile Manipulator

A Gazebo Harmonic simulation of a mecanum mobile manipulator that takes a natural-language command from a
website, **verifies that the task is possible in the current environment**, and only then navigates, grasps,
transports and places the object. Success is reported only after the final placement has been verified.

```
website ──> backend (FastAPI + WebSocket) ──> task executor (state machine, safety supervisor)
   command        language (Qwen2.5-VL via Ollama, schema + grounding) ──> task verification
                  perception (RGB-D: objects + surfaces) ──> Nav2 (AMCL, MPPI, collision monitor)
                  manipulation (MoveIt 2 + planar IK) ──> final verification ──> shown + spoken
```

## Requirements
- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (ros_gz), Nav2, SLAM Toolbox, MoveIt 2.
- Ollama with `qwen2.5vl:3b` (`ollama pull qwen2.5vl:3b`).
- Extra apt packages (see `docs/architecture/inspection.md`):
  ```bash
  sudo apt install -y ros-jazzy-robot-localization ros-jazzy-moveit-py ros-jazzy-twist-mux ros-jazzy-topic-tools ros-jazzy-tf-transformations \
       python3-rosdep python3-transforms3d python3-pip python3-fastapi python3-uvicorn python3-websockets
  ```
- Python packages: `requirements.txt` (all available from apt as noted there).
- WSL2: `scripts/env.sh` routes OpenGL to the GPU (`GALLIUM_DRIVER=d3d12`). Without it, Gazebo renders on the CPU.

## Build
```bash
cd ~/major_project && source scripts/env.sh
colcon build --base-paths src --symlink-install      # --base-paths src: input/ holds the original robot package
```

## Run
```bash
./start_major_project.sh            # [--x X --y Y --yaw YAW] [--gui] [--no-build]
```
Startup is staged, and each stage waits for the readiness of what it depends on:
1. Gazebo, world, robot, bridges, controllers
2. MoveIt
3. arm observe pose
4. AMCL + Nav2
5. perception
6. language, verification, executor
7. website

Then open **http://127.0.0.1:8000**, click **Survey environment** (the robot looks around to learn what is
where), and type a command, for example *"Pick up the red bottle and put it in the placement area"*.
Stop everything safely with `./stop_major_project.sh`. Logs are written to `logs/run_<timestamp>/`.

The map is in `maps/`. To rebuild it: `ros2 launch launch/bringup.launch.py nav:=mapping` and then
`python3 scripts/build_map.py`. The world layout (objects, furniture, obstacles) is `config/world/lab_layout.yaml`;
the world is regenerated at every start.

**Scope reduction (M11):** the world has no shelves and no cylinders (objects: 3 bottles and 3 boxes on two
tables, a placement area, cabinets, crates and a moving cart). This was a deliberate decision to cut run time:
idle real-time factor 0.632 → 0.701, placement-area task 220 s → 173 s mean (9 runs). "The shelf" is a missing
destination.

## Website extras (display / input only)
- **Camera:** the "Show camera" panel streams what perception sees (annotated boxes) at 320×240. It only streams while the panel is open and the page is visible.
- **Open 3D view:** starts the Gazebo GUI on this computer, at most one per simulation. The backend needs a display, so start the system from a desktop terminal.
- **Mic:** press to talk; the recognised text goes into the command box and you press **Send**. *Auto-send voice* (off by default) presses Send for you. Voice and typed commands use exactly the same request and checks.
  - **Privacy note:** in Chrome and Edge, speech recognition (`SpeechRecognition`) sends the audio to the browser vendor's **cloud speech service**. It needs an internet connection and is not processed locally. Other browsers may not support it; then the Mic button is disabled and typing works as usual.
- **Speech output:** spoken notifications use the browser's local speech synthesis.

## What the robot refuses to do
- **Missing object:** "The red bottle is not present in the environment. Please check the environment and try again."
- **Missing destination:** "The requested destination is not present in the environment. Please check the environment and try again."
- **Ambiguous requests:** "the bottle" when several are present → asks which one.
- **No substitution:** it never picks a similar object instead.
- **No unsafe motion:** it never moves before TASK_VALID, and it stops on lost localization, stale sensors, a lost subsystem, no route, or user cancellation.

## Repository layout
| Path | Contents |
|---|---|
| `src/robot_description` | working copy of the user robot (changes: `docs/architecture/urdf_changes.md`) |
| `src/gazebo_environment` | YAML → SDF world generator |
| `src/perception` | RGB-D object + surface perception and tracking |
| `src/language_understanding` | Ollama client, JSON schema, grounding guards |
| `src/task_verification` | object / destination / identity verification |
| `src/task_planning` | state machine + task executor (safety supervisor, final verification) |
| `src/navigation` | obstacle clouds, localization monitor, approach / align / survey client |
| `src/manipulation` | planar IK + grasp server (MoveIt 2) |
| `src/robot_control`, `src/clock_throttle` | arm postures; 100 Hz `/clock` |
| `src/user_interface` | backend (`web_bridge`) + website (`web/`) |
| `config/` | all parameters (nav2, slam, moveit, perception, verification, world, ...) |
| `tests/unit`, `tests/simulation` | pytest unit tests; live simulation tests |
| `docs/` | architecture, methodology, test results |

## Tests
```bash
python3 -m pytest tests/unit -q                          # unit tests (no simulation)
./start_major_project.sh && python3 tests/simulation/test_m5_website.py   # tests 9, 10 through the website
```
Full campaign (every suite on a freshly started system, ~2.5 h): `./scripts/run_all_tests.sh`
(suites: unit m1 m2 m3 m4pick m4miss m5 m6 startstop). Recorded results, including failures, are in
`docs/testing/results.md`. The completion report is in `docs/completion_report.md`.

## Known limitations
Full list: `docs/completion_report.md`. In short:
- only bottles were grasped in simulation;
- browser speech was verified only as text handed to the speech API, not as audio;
- one task takes ~10–15 min at the simulation's ~0.5–0.6 real-time factor;
- the robot can only verify what its camera has seen, so run the survey first;
- not every test re-ran on the final commit (see `docs/testing/results.md`).
