# Test results (real runs only)

Environment: Ubuntu 24.04 (WSL2), ROS 2 Jazzy, Gazebo Harmonic 8.11, RTX 5050 through Mesa D3D12, headless `gz sim -s`.

## M1 — robot, world, sensors (2026-11-09)

### Unit tests: `python3 -m pytest tests/unit` → 17 passed
- `test_world_generator.py` (10): layout → SDF; all models present; objects are dynamic with mass and friction; object z placed on its surface;
  bad surface, off-surface offset, duplicate names and unknown colour are rejected; removing an object removes it; `gz sdf -k` Valid.
- `test_robot_description.py` (7): single tree; moving links have inertia and collision; joint limits; key design values unchanged;
  ros2_control joints = controller joints; controller path not hard-coded; optical frames exist.

### Simulation checks (live, `launch/sim.launch.py`, headless)
Controllers: joint_state_broadcaster, arm_controller and gripper_controller all **loaded and activated**.

`tests/simulation/check_sensors.py --window 30`, run while the robot drove and the arm moved. Rates are measured in sim time from header stamps:

| Topic | Hz | Configured | Changing | frame_id |
|---|---|---|---|---|
| /scan | 20.0 | 20 | yes | front_laser_link |
| /lidar_3d/points | 10.0 | 10 | yes | lidar_3d_link |
| /imu | 100.0 | 100 | yes | imu_link |
| /odom | 29.4 | 30 | yes | odom |
| /joint_states | 100.0 | 100 | yes | base_link |
| /depth_camera/image | 12.1 | 15 | yes | depth_camera_optical_frame |
| /depth_camera/depth_image | 10.8 | 15 | yes | depth_camera_optical_frame |
| /depth_camera/points | 10.4 | 15 | yes | depth_camera_optical_frame |
| /depth_camera/camera_info | 15.2 | 15 | yes | depth_camera_optical_frame |
| /ptz_camera/image_raw | 25.0 | 30 | yes | ptz_camera_optical_frame |
| /wrist_camera/image_raw | 27.3 | 30 | yes | wrist_camera_optical_frame |

TF: 21/21 frames resolve (all links to `base_footprint`, plus `odom → base_footprint`). **PASS**

`tests/simulation/check_motion.py` → **8/8 passed**. Displacement is Gazebo ground truth; the commands ran for 4 s of sim time:

| Check | Result |
|---|---|
| forward vx=0.2 | fwd +0.796 m, lat 0.000, yaw 0.000; odom 0.796 m |
| strafe vy=0.2 | lat +0.808 m, fwd 0.000, yaw 0.000; odom 0.808 m |
| rotate wz=0.4 | yaw +1.610 rad (truth), odom +1.611 rad, translation 0.000 |
| arm goal within limits [0.4, 0.5, −0.6, 0.3] | reached, max error 0.000 rad |
| arm back to zero | reached |
| arm goal beyond limit (shoulder 1.6 > 1.2) | joint stopped at 1.200 rad. **Note:** JTC accepted the goal and returned SUCCESS |
| gripper open 0.04 / close 0.0 | reached, error 0.0000 m |

Objects after settling (`gz model -p`): all 8 rest on their surfaces (z 0.400 on tables, 0.415 on shelf_2), and the cart is on the floor.

### Issues found and fixed during M1
- Software rendering (llvmpipe) gave RTF 0.43. `scripts/env.sh` now sets `GALLIUM_DRIVER=d3d12`, which brings RTF to 0.58–0.63.
- Odom yaw was 8.7% low (truth 1.749 vs odom 1.609 rad). Fixed by calibrating the MecanumDrive parameters (urdf_changes #5).
- The wheel-local `fdir1` was changed to a chassis frame **before** any test, based on Gazebo's mecanum example (urdf_changes #4).
  The original setting was never measured. With the change, strafing works (see table above).
- Test-harness bugs, not robot bugs: stale sim-time stamps after a blocking `gz model` call, and the robot left against a wall by earlier runs.
  Fixed: the test now flushes callbacks before timing and resets the robot pose (test setup only).

## M2 — perception, language, verification (2026-11-09)

### Unit tests: `python3 -m pytest tests/unit` → 70 passed
- `test_verifier.py` (28, synthetic tracks): found / missing (exact message, requested name) / no substitution
  (red box ≠ red bottle) / two matches → ambiguous / colour unspecified → ambiguous / uncertain-type rival /
  weak evidence (few obs, inconsistent, type, colour, missing depth) / stale / configurable thresholds /
  destination found, missing (exact message), unknown type, no free space, out of reach, two tables, stale /
  object checked before destination.
- `test_state_machine_language_tracker.py` (25): no motion state before TASK_VALID; terminal states; COMPLETED only
  after PLACING; language grounding (hallucinated colour removed, hallucinated destination replaced by the user's
  words, unknown object kept, missing destination → question, non-task → invalid, schema rejection); tracker
  (accumulation, colours kept apart, deletion when absent in view, kept when occluded, missing depth ignored);
  vision (projection round trip, cylinder vs box profile, red hue wrap).
- M1 tests (17) still pass.

### Language model check (real Qwen2.5-VL 3B via Ollama, `num_ctx` 2048, ~1–1.7 s per command when warm)
| Command | Result |
|---|---|
| Pick up the red bottle and put it in the placement area | ok: red bottle → placement_area |
| bring me the bottle | object bottle, no colour (identity resolved by verification) |
| put the green cylinder on the shelf | ok: green cylinder → shelf |
| grab the blue box and place it on the purple tray | model hallucinated "placement area"; guard → "purple tray" |
| what's the weather like? | invalid + explanation |
| Pick the yellow cup and drop it in the drop zone | model returned no object; extractor → yellow cup → placement_area |
| move the red one to the table | model invented "cylinder"; removed → ambiguous "Which red object…?" |

### Simulation tests 1–4 (`tests/simulation/test_m2_scenarios.py`, bringup spawned at (3.0, −1.4, −π/2)) → 13/13 passed
Survey (test setup): the robot rotated 2 rad to see the placement area and back. Commands were sent through `POST /api/command`.

| Test | Result |
|---|---|
| setup | placement area observed at (5.173, −0.395, 0.402); GT (5.200, −0.400, 0.400); error 2.7 cm; free spot r = 0.28 m |
| **1** red bottle detected and localized | (2.703, −2.444, 0.528); GT centre (2.700, −2.450, 0.525); **error 7.6 mm**; n = 82; type conf 0.98; height 0.247 m. Blue 7.0 mm, green 6.6 mm |
| **4** red, blue, green present → only red | RECEIVED→INTERPRETING→VERIFYING_OBJECT→VERIFYING_DESTINATION→**TASK_VALID**; object_id = red track; candidates = [red only]; no motion (0.0 mm, 0 joint change, 0 /cmd_vel) |
| extra: "the bottle" with 3 bottles | **WAITING_FOR_USER**, lists all 3, no object chosen |
| **2** red bottle removed (gz remove), blue present | perception dropped the red track (negative evidence), blue still tracked → **TASK_INVALID**; notification exactly "The red bottle is not present in the environment. Please check the environment and try again.", speak = true, also on `/api/status`; robot 0.0 mm / 0 rad, joints 0, /cmd_vel 0 |
| **3a** placement area removed | track dropped → object FOUND, then **TASK_INVALID** with exactly "The requested destination is not present in the environment. Please check the environment and try again."; no motion |
| **3b** "…on the purple tray" | **TASK_INVALID** with the destination message; no motion |

Also checked live:
- Box and cylinder classification (spawned facing table_2): red box → box, blue cylinder → cylinder, green box → box, green cylinder (shelf) → cylinder, all type conf 1.0, positions within about 1 cm.
- WebSocket `/ws` pushed every state and the notification. `GET /api/perception` returned the tracks.

**Not yet verified:** actual speech. The `speak` flag is set; browser speech synthesis comes with the website (M5).

### Issues found and fixed during M2
- At its zero pose the arm blocked the right half of the mast camera's view, hiding the red bottle. Added a
  startup `observe` posture (`robot_control/arm_posture`, limits checked against the URDF).
- A wall sliced at table height was detected as a 3.7 × 0.1 m "shelf". Patches now need a minimum width of 0.2 m.
- `arm_posture` raced controller activation, and its sim-time deadline expired at the first /clock message. Fixed with goal retry and wall-clock waits.
- The state machine refused a new command after an unexecuted TASK_VALID. Fixed (unit test added).
- Test harness: the test node used wall time, so its dwell was shorter than the sim-time absence timeouts. Switched to sim time.

## M3 — SLAM and Nav2 (2026-11-09)

### Map
`scripts/build_map.py` against `bringup.launch.py nav:=mapping` (SLAM Toolbox, `/scan_filtered`): start spin plus 6 waypoints → `maps/lab.{yaml,pgm}` (244 × 164 cells at 5 cm) and `maps/lab_posegraph`.
- The map origin was shifted by the start pose, so the map frame equals the world frame.
- Walls, cabinets, crates, pillar, cart and shelf sides are mapped. Tables and the placement area appear as 4 legs only, because the 2D lidar (z 0.25 m) is below their tops. The tops come from the depth and 3D-lidar voxel layers.
- Mapping runs: 4/6 waypoints reached in the first converted run, 6/6 in the final one. 2 of 7 spins failed with "collision ahead" near obstacles; the map was still complete.

### Unit tests: `python3 -m pytest tests/unit` → 80 passed
- New `test_navigation_geometry.py` (8): approach poses at the standoff; polygon (not circle) footprint collision; inscribed cost ≠ collision; off-grid = unknown; preferred heading across the nearest table edge; near a table edge only the perpendicular pose is free; enclosed → none; scan match ratio good vs kidnapped (> 0.95 vs < 0.4).
- New surface tests (2): orange crate top is not a placement area (measured colours); a wall slice is not a surface.

### Simulation (headless, `bringup.launch.py nav:=localization`, `tests/simulation/test_m3_navigation.py`)
Clearance = min 2D distance between the real footprint and obstacles, from Gazebo ground truth (test only). Every test resets its own start pose.

Final full run (`logs/m3_navigation_full.txt`):

| Test | Result |
|---|---|
| **5a** survey from distant start (−4.5, −2.0) → viewpoint (3.2, −0.2) + 360° spin | PASS: 8.93 m in 90.7 s sim, min clearance 0.139 m |
| **5b** task verified from survey memory | PASS: TASK_VALID, red bottle + placement area |
| **5c** approach the verified red bottle | PASS: bottle 0.870 m ahead (target 0.85), lateral −0.069 m; 0 recoveries; min clearance 0.179 m |
| **6** barrier of 3 boxes not in the map between robot and placement area | PASS: routed around the north end (crossed at y 0.44), final front-to-surface gap 0.162 m, min clearance 0.077 m |
| **7** cart driven across the route (0.35 m/s) | PASS: goal reached, collision monitor SlowZone engaged (10 msgs), 0 recoveries, min clearance 0.221 m |
| no route (separate run, `logs/m3_nav_noroute.txt`) | PASS: goal inside a sensed 0.5 m enclosure → explicit planner rejection `NO_ROUTE`, robot moved 0.00 m |
| localization unreliable (separate run, `logs/m3_nav_extras.txt`) | PASS: robot teleported 1.2 m mid-route → scan match 0.20 for 2 s → LOST → Nav2 goal cancelled, robot still afterwards |

In the final full run the last two checks failed for **test-setup** reasons, then passed after the setup was fixed:
- no route: localization was DEGRADED because the robot faced 4 unmapped boxes, so the client refused to move (correct behaviour).
- kidnap: the reset pose overlapped crate_1, so the planner refused.

### Issues found and fixed during M3
- **gz depth cloud** uses X-forward coordinates under the optical frame label. A new `navigation/obstacle_cloud` builds a correct depth cloud from depth image + camera_info.
- **Front lidar sees the robot's own front wheels** at (0.44, ±0.36). They sat in the collision-monitor stop zone and froze every motion. `/scan_filtered` removes self-hits (also used by SLAM, AMCL and costmaps). The 3D lidar sees the folded arm; that is filtered too.
- **1 kHz `/clock`** cost each Python node about 1 CPU core. A C++ `clock_throttle` publishes 100 Hz. `topic_tools throttle` forwarded nothing, so it was not used.
- **Mapping waypoints** were given in world coordinates while the SLAM map started at the robot: converted, and the map origin shifted.
- **Localization monitor** reported LOST on a single TF lookup 8 ms late. It now uses the latest recent TF, and LOST requires a sustained failure (2 s).
- **Survey spin failed** ("collision ahead"): the viewpoint was 0.60 m from crate_2 while the rotating footprint needs 0.68 m. Moved to open floor.
- **Placement area false positives:** orange crate tops (H19 S191) matched the yellow signature (H27 S164); wall slices matched "shelf". Signatures re-split from measured values, wall slices rejected (points above and below), adjacent-z duplicates merged.
- **Red bottle approach blocked by crate_2** (1 lethal cell, 3 cm). The bottle was moved 0.1 m along table_1 (layout `dx` −0.30 → −0.20); objects are not in the map.
- **T6 stall (root cause):** ending a full Nav2 approach ~7 cm from a surface put its edge inside the collision monitor's stop zone. A stop zone blocks *all* motion, including backing off, so MPPI, spin and backup all failed and the stop persisted into later tests. Fix (footprint, inflation 0.70 m and collision monitor unchanged): Nav2 goes to a pre-approach pose 0.30 m back, then Nav2 DriveOnHeading (always collision-checked) drives the last segment at 0.08 m/s; standoff 0.80 → 0.85 m. T6 passed on the first rerun.
- **Test harness:** per-test pose reset (teleport + AMCL `/initialpose` + costmap clear); no-route passes only on `NO_ROUTE`, never a timeout; ground truth read via gz-transport (the ros_gz TFMessage conversion drops entity names); gz-transport unsubscribed before exit (fixes the pybind11 GIL abort, absent in all 4 later runs).

## M4 — manipulation (2026-11-09)

### Approach (justified alternative to generic MoveIt IK)
All 4 arm joints rotate about y, so the arm is planar: the tool can only set (x, z, pitch). Generic
6-D IK (KDL) does not apply, and position-only IK cannot keep the gripper level, so:
- **IK:** closed form in `manipulation/kinematics.py`. The geometry is parsed from the URDF; every solution is checked against the URDF limits and verified by FK.
- **MoveIt 2 `move_group`:** SRDF (arm + gripper groups, 28 disabled pairs: adjacent links or chassis-fixed); the planning scene comes from perceived surfaces and objects; the carried object is attached.
- **Free-space moves:** planned and executed in joint space by MoveIt (OMPL RRTConnect).
- **Straight segments** (approach, lift, lower, retreat): IK waypoints, each validated with MoveIt `/check_state_validity`.
- **Base alignment:** planar arm → the base servoes the object to y ≈ 0 and x ≈ 0.88 m (middle of the reach band) on fresh perception, through the velocity smoother and collision monitor.

### Unit tests: 86 passed (`tests/unit`)
New `test_kinematics.py` (6): geometry read from the URDF; 100 random FK→IK round trips; limits respected; grasp/pre-grasp/lift/carry/place reachable; unreachable → empty; straight line continuous.

### Simulation (headless, real Gazebo contacts, `tests/simulation/test_m4_manipulation.py`)
| Run | Result |
|---|---|
| pick (spawn at table_1) | PASS: aligned to y +0.002 m; grasped on attempt 1, fingers 0.0109/0.0111 m (bottle 0.066 m); bottle GT lifted +0.108 m, tilt 0.1° |
| **T8 e2e** run 0 | PASS: COMPLETED; bottle GT (4.958, −0.523, 0.400), tilt 0.0°, on the placement area; perception-verified at (4.939, −0.513) |
| T8 e2e run 1 | **FAIL (safe):** final approach ended with the bottle 0.817 m ahead; pre-grasp 0.737 m below the reach band (0.75 m) → OUT_OF_REACH → FAILED, robot stopped, no false success |
| T8 e2e run 2 (after fix) | PASS: COMPLETED; aligned x 0.866 / y −0.0075; GT (5.009, −0.530, 0.400), tilt 0.0° |
| T8 e2e run 3 (after fix) | PASS: COMPLETED; aligned x 0.865 / y −0.0076; GT (5.003, −0.533, 0.400), tilt 0.0° |
| T8b grasp on nothing (bottle removed during PRE_GRASP) | PASS: fingers closed to 0.000 → GRASP_FAILED; open, retreat, observe pose; retry → NO_TARGET → stop; 2 attempts; no success reported |
| M2 regression (tests 1–4) | 13/13 PASS (placement-area error now 0.6 cm) |

State sequence of every passing e2e run: RECEIVED → INTERPRETING → VERIFYING_OBJECT → VERIFYING_DESTINATION →
TASK_VALID → NAVIGATING → APPROACHING → MANIPULATING → NAVIGATING → PLACING → COMPLETED.
Placement is verified by fresh perception after the release (same colour/type, on the surface, upright height, ≤ 6 cm from the intended point).

**Contact tuning:** none needed. Finger μ 4.0 (original URDF), object μ 1.0 and effort 10 N held the 0.25 kg bottle in every attempt.

### Issues found and fixed during M4
- **M2 observe pose self-collided in MoveIt** (forearm/wrist vs shoulder). Gazebo does not collide a model's links, so this was invisible before.
- **The first replacement observe pose was a dead end:** coplanar links cannot pass each other, so OMPL timed out (10 s) even to the zero pose. The new pose `[-0.23, -1.16, 0.35, 1.45]` came from a search that required camera clearance (≤ −48.8°), footprint, MoveIt validity, plannability to and from pre-grasp and carry, and a collision-free straight path from zero (`logs/m4_observe_search.txt`). `arm_posture` now validates its path with MoveIt when available.
- **Reach margin:** the bottle 0.817 m ahead put the pre-grasp out of reach. Alignment now also servoes the forward distance to 0.88 m (±0.015), and the grasp height adapts (0.15–0.18 m on the body).
- **Surface extent** was taken from 5 cm cell bounds (overestimate ≤ 1 cell per side). It now comes from the patch points (1–99 %). Remaining place-point inset: about 0.10 m inside the edge (target 0.15).

## M5 — website, backend, integration (2026-11-10)

### One-command startup (`./start_major_project.sh`)
The script checks dependencies, builds if needed, and starts 7 stages, each gated by `scripts/wait_ready.py`:
1. sim
2. MoveIt
3. arm posture (path validated by MoveIt)
4. AMCL + Nav2 (localization OK)
5. perception
6. language, verification, executor
7. website

- First full run: perception stalled. It needs the `map` frame, which only appears once AMCL is up, and it was started before AMCL. Fixed by reordering.
- Since then: 6/6 starts reached "Ready" with no stage failures.
- `stop_major_project.sh`: clean stop each time.

### Tests 9 and 10 through the real website
Headless Chrome 145 (the cached Playwright build), driven over the DevTools protocol by
`tests/simulation/test_m5_website.py`. The test types into the command box and clicks Send / Survey / Cancel, then reads the indicators, banner, verification card, log, toasts and progress bar.
- **Speech:** headless Chrome has no audio, so a recorder in front of `speechSynthesis.speak` checks that the page handed the exact notification text to the browser speech API. Actual audio was not verified.
- **Ground truth:** Gazebo poses, used for checking only.

Final results (current code):

| Test | Result |
|---|---|
| page loads + WebSocket | PASS: "Connected", 15 status indicators |
| **10a** missing object via website ("yellow cup") | PASS: TASK_INVALID; indicator **Object not found** (red); banner and toast show "The yellow cup is not present in the environment. Please check the environment and try again." and the same text was spoken; robot moved 0.0 mm |
| 10b-1 Survey button | PASS: "survey done (1 viewpoints)" |
| **10b** full task via website from the distant start | PASS: indicators Interpreting → Navigating → Avoiding obstacle → Manipulating → Navigating → Placing → **Task completed**; spoken "Task verified…" and "Task completed. The red bottle is on the destination, verified at (4.99, −0.54)."; progress 100 %; Cancel disabled at the end |
| **9** final verification before success | PASS: executor's independent check = red bottle (fresh track after release, on surface_placement_area_4, upright, not pre-existing) at (4.986, −0.537); GT (5.008, −0.559, 0.400), tilt 0.0°, on the placement area; verified vs GT **32 mm** |
| **10c** Cancel button during navigation | PASS: CANCELLED, banner "Task cancelled by the user", robot still afterwards |

### Failures on the way (all real, all fixed; no false success in any of them)
| Run | Failure | Cause → fix |
|---|---|---|
| 1 | 10b/9 read TASK_INVALID instantly | test bug: the page still showed the previous task → test waits for the new task id |
| 2 | 10b → WAITING_FOR_USER: "cannot confirm the red bottle reliably (inconsistent position, std 0.033 m)" | positions from a moving camera (image/TF time skew while driving/spinning from the distant start) → object positions only from frames with camera motion ≤ 0.15 rad/s and 0.15 m/s; sightings still count |
| 3 | SAFETY_STOP during alignment: /perception/objects 2.1 s old | perception published nothing while frames were skipped (TF at the image stamp missing while strafing) → publishes tracks as a heartbeat on every frame (each track keeps its own last_seen) |
| 4 | "Placing failed: observe pose: MoveIt … timeout" (bottle already placed upright) | 90 s wall-clock wait < the sim-time execution at RTF ~0.5 (MoveIt later reported SUCCEEDED) → waits scaled for RTF ≥ 0.4 |
| 5 | "Placing failed: retreat: no continuous IK" (bottle placed upright) | diagonal retreat ended at the edge of the level-tool reach band → retreat up 6 cm, then back (IK checked for place x 0.78–0.82) |
| 6 | — | 10b + 9 PASS |

Each failure ended FAILED / WAITING_FOR_USER with the reason shown and spoken, and the robot stopped. COMPLETED was never reported without verification.

### Unit tests: 87 passed (new: tracker ignores moving-camera positions)

## M6 — final testing (2026-11-10)

Campaign runner: `scripts/run_all_tests.sh`. Every suite runs on a freshly restarted system (stop → start → test → stop); the M5/M6 suites start it with `start_major_project.sh` from a clean shell. Git history begins at commit `18a19bf` (M6 checkpoint).

"Final code" = commit after the T6 fix (settle + spin, PoseProgressChecker reverted). Other rows show the code they ran on.

### Results per required test
| # | Test | Last result | Code | Evidence |
|---|---|---|---|---|
| 1 | Red bottle detected and localized | PASS | final | error 7.4 mm (blue 7.0, green 6.6), n = 133 |
| 2 | Red absent, blue present | PASS | final | TASK_INVALID, exact message on ROS + `/api/status`, speak flag; robot 0.0 mm, joints 0, /cmd_vel 0 |
| 3 | Destination absent | PASS | final | placement area removed, and "purple tray": exact destination message, no motion |
| 4 | Only red selected | PASS | final | TASK_VALID, candidates = [red only]; "the bottle" → WAITING_FOR_USER |
| 5 | Navigation from a distant start | PASS | run 4 (before final T6 change) | 8.94 m survey, min clearance 0.101 m; approach: bottle 0.849 m ahead, lateral −0.067 m |
| 6 | Static obstacles not in the map | **PASS 3/3** | final | routed around the barrier (y 0.46–0.48); front gap 0.126–0.131 m; min clearance 0.044–0.053 m (crate_2); each run used a +0.39–0.40 rad settle spin |
| 7 | Moving obstacle | PASS | final | goal reached, SlowZone engaged, min clearance to the cart 0.471 m |
| 8 | Grasp and place | PASS | pick: run 3; full task: M5 run 4 | bottle lifted +0.108 m by contact; placed upright on the area |
| 9 | Final verification before success | PASS | M5 run 4 | executor's independent check; verified vs GT 32–47 mm across runs |
| 10 | End-to-end through the website | PASS | M5 run 4 | headless Chrome: 10a missing object, 10b full task to "Task completed" (shown + spoken), 10c cancel |

### Failure handling
| Case | Result | Code |
|---|---|---|
| Cancel mid-task (website button) | PASS: CANCELLED, robot still afterwards | M5 run 4 |
| Sensor loss (perception killed while NAVIGATING) | PASS: SAFETY_STOP after /perception/objects 2.1 s stale, robot still | runs 2–3 |
| Route blocked mid-drive (first test of the M3 NO_ROUTE mapping) | PASS: planner code 208 → NO_ROUTE after 15 recoveries, robot still | runs 1–3 |
| No route at start (enclosed goal) | PASS: NO_ROUTE, moved 0.00 m | run 4 |
| Localization lost (kidnap) | PASS: match 0.18 → LOST → stopped | run 4 |
| Grasp failure (bottle removed during pre-grasp) | PASS: GRASP_FAILED → recover → retry → NO_TARGET, 2 attempts, no success reported | run 1 |
| M1 sensors / motion / TF | PASS 8/8 + 11 topics + TF 21/21 | final |
| `start_major_project.sh` / `stop_major_project.sh` from a clean shell | PASS: exit 0, health 200, 35 processes → 0, gz servers 0 | final |

Unit tests: 87 passed.

### Problems found in M6 and what was done
- **Perception crashed when started together with the simulation** (M2 bringup). The motion check subtracted 0.2 s from a sim time below 0.2 s, giving a negative time. Fixed with a guard; M2 then 13/13.
- **"Inconsistent position" (std 0.042 m) blocked a real bottle after the distant-start survey.** The spread comes from AMCL error differing between viewpoints (3.3–4.2 cm measured). `max_position_std` raised from 0.03 to 0.06 m. Same-colour objects are ≥ 0.2 m apart, and the grasp re-measures the object fresh.
- **M3 test harness:** must run with `execute:=false` (the executor otherwise runs the task by itself).
- **T6 (failed in runs 2–4):**
  1. Run 2: stop-zone deadlock (0.056 m gap). → Collision-monitor stop zone replaced by Nav2 *approach* mode (kept: evidence-based, no deadlock since, T7 passes).
  2. Run 3: the robot stalled 125° off heading → PoseProgressChecker. Did not change the outcome (run 4: stalled 23° off) → **reverted**.
  3. Diagnosis (read-only, offline costmap): the pre-approach footprint is 0.40 m from the east wall, inside the 0.70 m inflation band, and MPPI stalled 2 cm from the goal position but 23° short of the heading. → Fix: after 6 s within 0.10 m / 0.6 rad, cancel and finish the heading with Nav2's collision-checked Spin. **T6 then passed 3/3**, and T7 passed.
- **Runner race:** one start/stop validation found a Gazebo server still shutting down from the previous suite, so the start refused ("already running"). The rerun passed. That leftover process had no project marker, and its origin is unconfirmed.

### Not re-run on the final code
Tests 5, 8, 9, 10, the cancel / sensor-loss / NO_ROUTE / kidnap / grasp-failure cases ran on earlier M6 commits:
- the final change (pre-approach settle) is used by every approach, so those flows were not re-run after it;
- PoseProgressChecker was present in run 4 and has since been reverted.

## M7/M8 — camera panel, 3D view, voice input, final verification (2026-11-10)

### Stop script
`stop_major_project.sh` now waits (timeout 20 s, then TERM, then KILL) until **the Gazebo server and all project processes have exited**. The server is also matched by its world file, even without the project marker. Exit status 0 only when nothing is left.
- First version: reported its own `grep`/`tr` helpers as "still running", because they inherit the marker and carry the pattern. Fixed by excluding the script's own process tree.
- After the fix: 3/3 clean stops, and an immediate stop → start → test sequence worked in every run below.

### UI extras (`tests/simulation/test_m7_ui_extras.py`, headless Chrome, system running) → 9/9 PASS
| Check | Result |
|---|---|
| Camera panel shows the annotated perception stream | PASS: 320×240; backend subscribed only while viewed; **2.4–2.7 fps measured (wall)**, see the note below |
| Stream stops when the panel is hidden | PASS: clients 0, ROS subscription removed |
| Open 3D view | PASS: first click "The 3D view is opening." (gz sim -g started); second request "already_open"; the test closed the GUI afterwards |
| Listening indicator hidden while idle | PASS. The first run of this test passed but **missed a visual bug**: the indicator showed on page load (a CSS `display` rule overrode `hidden`). Found in the screenshot; CSS fixed and the test changed to check computed visibility |
| Mic: listening indicator, live transcript, final text into the box, **not sent** | PASS: interim "pick up the yel" shown; box filled; 0 `/api/command` calls |
| Voice errors | PASS: denied microphone, no speech, service unreachable (cloud), no microphone: each has a clear message |
| Auto-send uses the identical backend request | PASS: voice and typed both sent `POST /api/command {"text": "..."}`; both TASK_INVALID "Object not found" |
| No JavaScript errors | PASS |
| Browser without speech recognition | PASS: Mic disabled with a message; the typed command works |

Voice was driven by a fake `SpeechRecognition` that emits the browser's events. The page code is unchanged.

**Camera rate:** the annotated frame rate is bounded by perception's synchronised camera callback in sim time (~9 Hz sim at RTF ~0.6, capped at 8 Hz). The measured wall rate is below the requested 5–10 fps. It was not raised, because that would add load to perception.

### Final verification on the final code
| Test | Result |
|---|---|
| **4** red, blue, green present → only red (0.06 m limit) | PASS: TASK_VALID, candidates = [red only]; "the bottle" → WAITING_FOR_USER; tests 1, 2, 3a also PASS |
| M2 extra check T3b ("purple tray") | **Not completed:** the test crashed with `TypeError: 'NoneType' object is not subscriptable` after T3a. Likely the test's ground-truth query (`gz model -p`) returned nothing; not investigated (passed in all earlier runs) |
| **9** final verification | PASS: executor check red bottle at (5.021, −0.414) |
| **10** website: missing object / full task / cancel | PASS 7/7 with the **camera panel open throughout** |

### Task time and memory (camera panel open)
| | M5 baseline (4 runs) | Final run |
|---|---|---|
| TASK_VALID → COMPLETED (wall) | 202, 205, 212, 215 s | **197 s** |
| Project processes total RSS | not recorded in M5 | max 3164 MB (median 3110) |
| System MemAvailable | not recorded in M5 | min 7303 MB of 11 GiB |

Not slower, so the stream rate and resolution were not reduced. (RSS is summed per process, so shared libraries are counted more than once; Ollama is not included.)

### Only checkable manually
- speaking into a real microphone, and recognition quality (Chrome/Edge send the audio to a cloud service);
- hearing spoken notifications;
- seeing the Gazebo 3D window;
- watching the camera stream look right with the robot moving.

### M2 T3b re-run (2026-11-10, after M7/M8)
`python3 tests/simulation/test_m2_scenarios.py --only T3b` (bringup x:=3.0 y:=-1.4 yaw:=-1.5708 manip:=false execute:=false),
with a headless Chrome page connected (M5 harness, speech recorder): **3/3 PASS**.
- States RECEIVED → INTERPRETING → VERIFYING_OBJECT → VERIFYING_DESTINATION → **TASK_INVALID**.
- Robot 0.0 mm / 0.0000 rad, joints 0.0000 rad, 0 `/cmd_vel`.
- Notification exactly "The requested destination is not present in the environment. Please check the environment and try again.", speak = true, on `/api/status`.
- Page: banner + toast, indicator **Destination not found**, and the same text handed to `speechSynthesis.speak`.

The earlier crash (`TypeError: 'NoneType' object is not subscriptable`) did **not reproduce**, so no traceback could be captured. The likely cause is unconfirmed: `gz model -p` returning nothing under load, then indexed by the test's motion check. That is a test-script weakness, not a robot bug. The script now retries the ground-truth query 3 times and fails with an explicit message instead of a TypeError.


## M9: destination references, clarification buttons, free place spot (2026-11-10)
Harness: `tests/simulation/test_m9_destinations.py` (headless Chrome through the website; Gazebo ground truth
via gz-transport for checking only; nothing moved in Gazebo). Unit tests: 109 passed.

| Test | Result | Evidence |
|---|---|---|
| Missing destination "purple tray" | PASS | TASK_INVALID; exact message shown and spoken; indicator Destination not found; robot moved 0.0 mm |
| Bare "put it on the table" (2 tables) | PASS | WAITING_FOR_USER; buttons "table 1 (2.9, -2.6)", "table 2 (3.6, 2.4)"; robot moved 0.0 mm |
| Click "table 2" | PASS | same task id resumed to NAVIGATING with the north table; log "Using table 2 at (3.56, 2.41), chosen by you."; then cancelled |
| "put it on the other table" | PASS | north table; verifier: "the object stands on table 1"; then cancelled |
| E2E "Pick up the red bottle and put it on table 2" | FAIL, FAIL, PASS (attempt 3) | see below |
| Placement-area regression | FAIL x3 (different causes) | see below |

E2E attempts:
1. FAIL: "table 2" resolved to the SOUTH table (a brief, partial table track took number 1). Also a safety stop
   "localization lost" while carrying (AMCL 0.25 m / 11 deg off GT; nobody touched Gazebo). Fix: number only
   well-observed tables; coordinates in the message.
2. FAIL: correct table; the front edge was full so the spot slid to 0.08 m from the table end, the base stopped
   0.04 m further and the place was refused ("surface is not in front of the arm"); arm did not move. The bottle stayed
   in the gripper and the NEXT task's pick opened the gripper and dropped it on the floor (bug). Fixes: end margin
   0.15 m; grasp server refuses to pick while holding (ALREADY_HOLDING).
3. PASS: COMPLETED in 255 s; spot on the west edge; GT bottle (3.182, 2.321, 0.400), tilt 0.0 deg, on table_2;
   centre distances red box 0.137 m, blue cylinder 0.424 m, green box 0.721 m; final check by perception at
   (3.18, 2.32); spoken "Task completed. The red bottle is on the destination, verified at (3.18, 2.32)."
   Note: planned spot y 2.39, actual 2.32: lateral error 0.07 m exceeds the 0.05 m margin.

Placement-area regression ("Pick up the blue bottle and put it in the placement area"):
1. FAIL as a consequence of e2e 1 (localization already LOST; survey refused, no motion).
2. FAIL: bottle placed on the area upright (GT 5.075, -0.509, 0.400) but the stale attached red bottle (from e2e 2)
   blocked the observe pose in MoveIt; the red bottle had been dropped (bug above, fixed).
3. FAIL: bottle placed on the area upright (GT 5.046, -0.455, 0.400, tilt 0.0) but "placement not confirmed by
   perception within 15.0 s (best candidate None)": no blue bottle track seen in the window. NOT diagnosed (stopped
   after 3 attempts). The task correctly did not report success.


## M10 Part 1 fixes + placement-area regression (2026-11-10)
Fixes: cancel requests logged with source/client/connected clients; stale attached MoveIt object cleared when
nothing is held; placement-check window in SIM time (15 s, wall cap 37.5 s) with per-track logging. Final check unchanged.
Pre-run: GT red/blue/green bottles on table 1 (z 0.400); gripper fingers 0.0 (nothing held).
Cancel log check (no task): `cancel requested: source=manual check (curl)..., client=127.0.0.1 (curl/8.5.0), websocket clients connected=0`.

| Test | Result | Evidence |
|---|---|---|
| Placement-area regression (blue bottle) | PASS | COMPLETED in 329 s; GT (5.023, -0.553, 0.400), tilt 0.0 deg, on area; perception verified (4.997, -0.530) at t+2.4 s sim |

Type flip confirmed (marginal pass): the placed bottle's track `blue_obj_14` (n 28 -> 32) was typed **cylinder** with
confidence 0.57 -> 0.53 -> 0.52 -> 0.50 during the check (votes from frames while held in the gripper), and only became
"bottle" when new votes tipped the majority. Earlier failure (run 100838) is consistent with this. Held-frame type fix pending approval.


## M10 held-flag fix: test 4 + placement-area regression x3 (2026-11-10)
Fix: grasp server publishes the held track (/manipulation/held; set on close; cleared on release, failure, cancel,
restart; perception expires it after 3 s silence). While held, same-colour detections within 0.12 m of the TCP update
the held track with no type vote and never create tracks; no type votes within 0.20 m of the TCP at any time.
Final-check thresholds and minimum observations unchanged. Unit tests: 131 passed (flag clearing on release /
failure / cancel / restart / silence, tracker behaviour, real cylinder 0.03 x 0.12 m never classified as bottle).

Item 3 evidence (run A, run_20261110_142538): no near-gripper detections of the target before the fingers closed
(hidden by the arm during approach); wrong votes right after release with the fingers around the bottle: box at
0.082 m, cylinder at 0.164-0.176 m from the TCP. Run A also showed a bug (flag carried MoveIt's name
object_blue_obj_3 instead of the track id) -> fixed; run A not counted.

| Test | Result | Evidence |
|---|---|---|
| M2 suite incl. test 4 (held-flag code) | PASS 13/13 | only red_obj_1 selected; candidates ['red_obj_1']; 0.0 mm, 0 /cmd_vel; T2/T3 exact messages, no motion |
| Placement run 1 (final code) | PASS | pre: bottles z 0.4, gripper 0.0; COMPLETED 289 s; GT (5.025, -0.540, 0.400) tilt 0.0, on area; verified (4.993, -0.513) |
| Placement run 2 (final code) | PASS | pre: same; COMPLETED 184 s; GT (5.009, -0.524, 0.400) tilt 0.0, on area; verified (4.984, -0.505) |
| Placement run 3 (final code) | PASS | pre: same; COMPLETED 186 s; GT (5.015, -0.583, 0.400) tilt 0.0, on area; verified (4.986, -0.563) |

Result: 3/3 confirmed placements. Remaining limitation (not fixed): the placed bottle still ends up as a NEW track
and a second same-colour track with a wrong type remains at the same spot (run 3: blue_obj_13 box 0.45 n=23 next to
blue_obj_14 bottle 1.00; run 2: bottle 0.39; run 1: a stale cylinder track). Cause seen in run 3: during the retreat
the fingers are still partly in view at 0.21-0.26 m from the TCP (beyond the 0.20 m zone), giving cylinder/box votes.


## M11: simplified world, phantom-object fix, verification (2026-11-10)
Scope reduction (user decision): shelves, cylinders and the pillar removed via `config/world/lab_layout.yaml`
(blue_box moved to table_2); shelf no longer an observable surface
type. Map rebuilt with SLAM Toolbox (`scripts/build_map.py`, 5/6 waypoints reached; 97 % of cells known vs 94 %).
Localization from the standard start: state OK, scan match 1.00, AMCL (-4.500, -2.000) = GT (-4.5, -2.0).

| Measure | Before | After |
|---|---|---|
| Idle full-system real-time factor (60 s, mean / median) | 0.632 / 0.709 | 0.701 / 0.769 |
| Placement-area task (wall clock) | 289, 184, 186 s (mean 220) | 181, 196, 166, 177, 170, 165, 173, 166, 166 s (mean 173) |

| Test (headless) | Result | Evidence |
|---|---|---|
| M2 suite: T1, test 4, T2 (red absent), T3a, T3b purple tray, T3c shelf | PASS 14/14 | T4 candidates ['red_obj_1'], 0.0 mm; T2/T3a/T3b/T3c exact messages, 0.0 mm, 0 /cmd_vel |
| M3: T5a/b/c, T6, T7, no route, lost localization | PASS 7/7 | T6 barrier passed at max y 0.46; T7 SlowZone, min clearance 0.233 m (cart-specific clearance logged as nan); NO_ROUTE moved 0.00 m; KIDNAP -> LOCALIZATION_LOST, robot still |

Phantom-object fix (item 6, then two evidence-driven follow-ups; the duplicate merge of item 7 was NOT needed):
1. arm-busy no-type-vote zone (pick approach -> observe pose after place). Placements 3/3 (181/196/166 s) but
   extra blue tracks at the pick spot after every run (4-5 blue tracks vs 2 in Gazebo) -> FAIL (phantoms).
2. held track moved to the release point; no new tracks on the arm path. Placements 3/3 (177/170/165 s) but still
   3 blue tracks: the new-track log showed `d_tcp=None` (arm TF not available at the image stamp) -> FAIL.
3. gripper position from the base pose at the image stamp + latest arm TF (used in ~2/3 of frames:
   stamp 56-65, latest 135-144, none 0). Result below -> PASS.

| Placement run (attempt 3, final code) | Result | GT blue bottle | Objects afterwards |
|---|---|---|---|
| 1 | PASS, 173 s | (5.084, -0.554, 0.400), tilt 0.0, on area; verified (5.031, -0.552) | blue_obj_2 bottle (n 189) at area, blue_obj_5 box; 2 blue = 2 in Gazebo |
| 2 | PASS, 166 s | (5.005, -0.561, 0.400), tilt 0.0, on area; verified (4.958, -0.564) | blue_obj_2 bottle (n 186), blue_obj_5 box; 2 = 2 |
| 3 | PASS, 166 s | (5.044, -0.528, 0.400), tilt 0.0, on area; verified (4.983, -0.538) | blue_obj_3 bottle (n 177), blue_obj_5 box; 2 = 2 |

All runs: pre-check bottles on table 1 (z 0.40), gripper 0.0. The placed bottle keeps its original track id
(released track moved=True). Unit tests: 139 passed.


## M11 Part D: first test pass (2026-11-10, paused by the user; full output logs/m11_partd_first_run.txt)
| Step | Result | Evidence / cause |
|---|---|---|
| Voice V1: question spoken, auto-listen after speech, "table 2" | PASS | spoken "I can see 2 tables. Which one should I use? ..."; /api/choose source voice; table 2 chosen; never listened while speaking (13 recognitions); no JS errors |
| Voice V5 "stop" mid-task and V2-V8 | FAIL (8/11 overall) | the mic was pressed while the robot was speaking a status message; the page refused to listen ("Waiting for the robot to finish speaking"), "stop" was never heard, the robot completed the table-2 task (bottle on table_2) and later checks ran against the wrong state. Fix: a mic press during speech now listens when the speech ends |
| moveA (red bottle moved by set_pose to table_2 west end) | FAIL (test setup) | only 4 of 5 required observations from the survey point (2.7 m) -> correctly UNCERTAIN, no motion. Spot changed to table_1 west end (2.3 m) |
| moveB (red bottle moved to table_1 east end; robot at start; search button) | search PASS, task not finished | "I can't see the red bottle. Search the room?" with buttons, robot still; Yes -> viewpoints (-3.0,0.3) and (1.8,2.6) did not see it, (3.2,-0.2) did ("object verified after viewpoint 3"). Then two placement-area tracks 1 cm apart -> correctly asked "which one"; test stopped. Fix: same-type surface tracks within 0.30 m are merged (surfaces only) |
| m9, m2, m7 | not run (paused) | resume with `./scripts/resume_m11_tests.sh` |


## M11 Part D: resumed test pass (2026-11-11; full output logs/m11_partd_resume_run.txt)
| Step | Result | Evidence |
|---|---|---|
| m9: purple tray, bare "the table" + buttons, click "table 2", "the other table", e2e "on table 2" | PASS 6/6 | e2e COMPLETED 277 s; GT bottle (3.151, 2.402, 0.400) tilt 0.0, on table_2; red box 0.213 m away |
| m2: T1, test 4, T2 (asks "Search the room?", "No" -> exact message, 0.0 mm), T3a/b/c | PASS 15/15 | |
| m7 website extras (camera, 3D view, mic dictation, error messages, unsupported browser) | PASS 8/8 | |
| moveB: red bottle moved by set_pose to table_1 east end, robot at start; "Search the room?" -> button | PASS 3/3 | robot still while asking (0.0 mm); viewpoints 1 (-3.0,0.3) and 2 (1.8,2.6) did not see it, viewpoint 3 (3.2,-0.2) did; COMPLETED 546 s; GT red (5.155, -0.639, 0.400) tilt 0.0, on area |
| voice V1-V8 | FAIL 2/11 (not a voice fault; see below) | "the table" matched ONE table (table_2 not confirmed in this survey) so no question was asked; the robot took the bottle to table_1 and lost localization; the remaining checks ran against the wrong state. Never listened while speaking (13 recognitions); no JS errors |
| moveA: red bottle moved by set_pose to table_1 west end, survey, pick and place | FAIL | localization lost during the pre-approach (scan match 0.32) |

### Known limitation (stopped after 3 occurrences): localization loss west of table_1
All three losses happened while navigating to the approach pose (1.66-1.69, -2.56..-2.58, heading 0) on the
WEST side of table_1: M9 attempt 1 (old world, 2026-11-10), voice run 05:40 and moveA 05:54 (new world, new map).
Scan match 0.31-0.34 for 2 s -> safety stop (correct behaviour; the robot stopped). Not caused by dragging
(nobody touched Gazebo). Cause not yet diagnosed; the west edge of table_1 is chosen when the bottle is at the
west end or when that edge has the free place spot. Approaches from the north side of table_1, to table_2 and
to the placement area were not affected in these runs.
Second finding: with only one CONFIRMED table, "the table" resolves to it without asking, even if a second table
was seen too few times to be confirmed.


## M12: table_1 localization diagnosis (read-only, 2026-11-11) and "partly seen" tables
Drive (Nav2): start -> survey point (3.2, -0.2) -> table_1 west pre-approach (1.36, -2.58, 0 deg);
`tests/simulation/diag_table1_localization.py`. Arm in the observe pose, nothing carried.
- Leg to the survey point: match ratio min 0.87 (AMCL pose) / 0.94 (true pose), always OK.
- Leg to the west pre-approach: not reached; state went DEGRADED -> LOST. Worst sample at GT (2.57, -1.50),
  heading -100 deg (turning round the table_1 north-west corner): ratio 0.17 with the AMCL pose but **1.00 with the
  true pose**; AMCL laser pose error 0.19 m / **18.1 deg**.
- Unmatched beams at the true pose: 0 of 540 -> the map matches the world there; no LiDAR occlusion by arm, mast
  or robot (filtered = raw: 540 valid; the 24 beams < 0.8 m hit mapped table/crate and match).
- Map structure: 1324 occupied cells within range, 52 within 2 m (same as the north-side pick pose).
Conclusion: AMCL loses its heading during the rotation near that corner (pose error, not a map or sensor problem).
Fix pending approval (scan-match threshold and safety stop unchanged).

Bug fix: a bare "the table" now asks when another table was seen but not confirmed (choices "table 1" and
"table (partly seen)"); choosing the partly seen one is still verified (UNCERTAIN -> no motion). Unit test added (142 pass).
Voice tests now cancel right after the task resumes (no long drive).


## M12: localization fix at table_1 (2026-11-11) - 3 attempts, limitation recorded
Read-only check (logs/m12_diag2.txt): over the drive start -> survey point -> table_1 west pre-approach, the
MecanumDrive wheel-odometry heading drifted **+50.8 deg** from ground truth on the turns near (2.5, -1.5); the IMU
stayed within 0.77 deg; the map matched 100 % at the true pose. -> cause: wheel slip in the odometry.

| Attempt | Change | Max AMCL error per drive (3 drives) | States | Pose reached |
|---|---|---|---|---|
| before | wheel odometry only | 0.19 m / 18.1 deg (diag 1), 0.17 m / 20.6 deg (diag 2) | LOST | no |
| 1 | robot_localization EKF: wheel vx/vy + IMU gyro yaw rate -> odom TF | 0.28 / 1.4, 0.25 / 0.9, 0.13 / 1.1 (m / deg) | OK, DEGRADED | 2 of 3 |
| 2 | + AMCL alpha3/4/5 0.1 -> 0.3, update_min_d 0.05 | 0.18 / 1.3, 0.24 / 1.0, 0.22 / 1.0 | OK, DEGRADED | 1 of 3 |
| 3 | + AMCL laser model sigma_hit 0.08, z_hit 0.9, z_rand 0.1, 180 beams | 0.107 / 1.0, 0.26 / 1.0, 0.20 / 0.9 | OK only | 1 of 3 |

Result: heading error fixed (EKF drift <= 1.2 deg vs wheel odometry 8-64 deg); localization was never LOST in
9 drives (the original safety stops did not recur); attempt 3 stayed OK throughout. NOT met: the 0.1 m / 5 deg
target - a position error of ~0.2 m remains at about (2.8, -1.27) while turning south-west, although the scan
matches 99-100 % at the true pose there. In 5 of 9 drives the plain Nav2 goal to the west pre-approach was not
reached (diagnostic uses a plain NavigateToPose, without the task's settle + spin); cause not diagnosed.
Scan-match threshold and safety stop unchanged. Stopped after 3 attempts (limitation).


## M13: user-session fixes, go back to the start, crate_2 removed (2026-11-11)
From the user's website sessions (run_20261111_075830, 082546, 084514), fixed (unit tests: 164 pass):
"go to the origin" now a go_to task (fixed phrases incl. "origin place", "your place", "the exact place");
answers to the robot's questions ("red box", then "placement area") complete the previous command; objects
seen in the survey are remembered for 30 min (the robot drives there and re-confirms with fresh data before any
grasp); duplicate tracks of one object (2 cm apart) merged; boxes refused before motion ("I can only grasp
bottles"); the page shows "Task completed" for completed tasks.

User run 084514: "go back to the start" wedged at table_1's NW corner - the path ran 0.71 m from the table
(robot corner radius 0.68 m) through the 1.15 m crate_2/table_1 gap; the collision monitor (approach zone)
correctly blocked every rotation; MPPI "failed to make progress" x4; spin recovery timed out. Fixes: global
costmap inflation 1.0 m / scaling 2.0 (prefer room to turn), and crate_2 removed from the world (user request).

Map rebuilt: 6/6 waypoints, 97 % known.

| Test (new world, headless) | Result | Evidence |
|---|---|---|
| Localization at the start | PASS | OK, scan match 1.00, AMCL (-4.500, -2.000) = GT |
| "go back to the start" from the placement area, run 1 | PASS | COMPLETED 84 s; GT (-4.45, -2.03), 0.05 m from start; 0 "failed to make progress" |
| run 2 | PASS | COMPLETED 87 s; GT (-4.47, -2.02), 0.04 m; 0 |
| run 3 | PASS | COMPLETED 84 s; GT (-4.47, -2.03), 0.04 m; 0 |
| M3: T5a/b/c, T6, T7, no route, lost localization | PASS 7/7 | T5 min clearance 0.459 m; T6 barrier passed (max y 0.72); T7 SlowZone, min clearance 0.353 m (cart-specific value logged as nan); NO_ROUTE 0.00 m; KIDNAP -> LOST, robot still |
Still pending: voice V1-V8 and moveA reruns (`./scripts/resume_m11_tests.sh voice moveA`).
