# Methodology

## Task consistency verification (M2)

### Pipeline
`/task/submit` → **task_executor** (state machine) → `/language/parse_command` (Qwen2.5-VL + guards) →
`/verification/verify_task` scope=object → scope=destination → TASK_VALID | TASK_INVALID | WAITING_FOR_USER | FAILED.
The executor is the only node that may command motion. In M2 it commands none. The state machine rejects
NAVIGATING/APPROACHING/MANIPULATING/PLACING unless TASK_VALID was reached (unit-tested).

### Language: the model output is never trusted directly
1. Ollama structured output (`format` = JSON schema), temperature 0.
2. jsonschema validation. Invalid output → "I could not understand the command".
3. Normalisation to the vocabulary (cube→box, drop zone→placement_area, …).
4. **Grounding:** a colour, object or destination the user did not say is removed.
   Observed: for "...on the purple tray" the model returned "placement area". The guard removed it, and the
   user's own words ("purple tray") were restored by a deterministic extractor.
5. Completeness rules give ok / ambiguous (with a question) / invalid. A destination is required.

### Perception evidence (what verification consumes)
- RGB-D (mast camera, arm folded into the `observe` pose so it is out of view): HSV colour blobs, then depth
  (dominant layer) back-projected, transformed with TF at the image stamp to `map`.
- Shape from 3D: height ≥ 0.18 m → bottle (plus a neck cue). Otherwise cylinder vs box from the curvature of the
  horizontal depth profile (circle fit vs two-line fit), plus height. Centre corrected for the visible-surface bias.
- Tracker: same colour within 0.15 m → same track. Records n_observations, position std, type votes,
  first/last seen. **Negative evidence:** a track that is in view, unoccluded (depth check at its pixel) and
  undetected for 3 s is deleted. Occluded or out-of-view tracks are kept but age.
- Surfaces: horizontal patches from depth (1 cm z histogram, 5 cm grid), typed by colour signature
  (yellow = placement area, wood = table), with occupancy and the largest free spot. Shelves were removed
  from the world and from the observable types in M11 (scope reduction), so "the shelf" is a missing destination.
- Missing depth: such blobs are never localised and mark the track `depth_valid = false`.

### Decision rules (thresholds in `config/verification/verification.yaml`)
| Situation | Status | Task state |
|---|---|---|
| exactly one matching track, ≥5 obs, std ≤ 6 cm, type ≥ 0.7, colour ≥ 0.6, seen ≤ 120 s ago, depth valid | FOUND | continue |
| no matching track observed | NOT_FOUND + mandatory message | TASK_INVALID |
| ≥2 qualifying tracks, or one plus an unconfirmed same-colour rival | AMBIGUOUS (lists candidates) | WAITING_FOR_USER |
| only weak evidence (few obs, inconsistent, type/colour uncertain, missing depth) | UNCERTAIN | WAITING_FOR_USER |
| only observations older than max_age | STALE | WAITING_FOR_USER |
| destination type not observable, or none observed | NOT_FOUND + mandatory message | TASK_INVALID |
| destination out of reach (0.25–0.80 m) or no free spot ≥ 6 cm | UNSUITABLE | TASK_INVALID |
| two destinations of the requested type | AMBIGUOUS | WAITING_FOR_USER |
| no perception data for 2 s | PERCEPTION_UNAVAILABLE | FAILED (never "not present") |

A different object is never substituted: a red box is not accepted for "red bottle", and "the bottle" with
three bottles asks the user. Negative decisions wait for a fresh observation window (3 s sim).

### Known limitation: verification only knows what the camera has seen
"Not present" means not observed by the robot's sensors. An object or destination that exists but was never in
the camera's view is reported as missing. This was observed in M2: spawned facing table_2, the robot reported the
placement area missing. The navigation milestone must add a mapping/survey phase that builds this memory
(objects ≤ 120 s, furniture ≤ 600 s), plus re-verification with fresh observations on approach before any grasp.
Stale positions are never used for manipulation.

### Consistency limit: why 0.06 m (changed in M6)
- **What the limit is for:** `max_position_std` guards against an object that is *moving*, or two objects merged into one track. It does not set grasp accuracy: the grasp re-measures the object fresh, with the robot stationary and aligned, before closing the gripper.
- **Why 0.03 m was too strict:** after a survey from the distant start, a static bottle had a spread of 3.3–4.2 cm. AMCL's few-centimetre error differs between viewpoints, and that alone produces this spread. So 0.03 m rejected a real, unique, static bottle (WAITING_FOR_USER).
- **Why 0.06 m keeps identity safe:** identity is checked separately, by colour and type, by counting matching tracks (two or more → ask), and by unconfirmed rivals of the same colour. The nearest same-type objects are 0.2 m apart (red and blue bottles on table_1); different types of the same colour sit on different furniture. A 6 cm spread is far below any of those separations.
- **Re-checked on the final code (M7):** test 4 (red, blue and green bottles present; only red selected) and the "the bottle" ambiguity check were re-run. See results.md.
- **Moving-camera frames (M5):** these no longer feed the position estimate; they only count as sightings.

## Navigation and manipulation methodology

### Localization and mapping
- **Map:** built once with SLAM Toolbox (`scripts/build_map.py`) from the self-filtered front lidar. The origin is shifted so that map = world frame.
- **Localization:** AMCL (Omni motion model) on the saved map.
- **Localization quality:** `localization_monitor` projects every scan into the map with the current estimate and measures the fraction of endpoints on mapped obstacles (match ratio), together with the AMCL covariance.
  - OK: ratio ≥ 0.6.
  - DEGRADED: anything in between.
  - LOST: ratio < 0.4 for 2 s, or no transform for 2 s.
  - Motion is refused unless OK, and is cancelled on LOST.

### Obstacles
- **Nav2 voxel layers:** front scan + a depth cloud built from the depth image (gz's own RGB-D cloud is mislabelled) + mast 3D lidar.
  - All are robot-self-filtered.
  - Table tops (above the 2D lidar) come only from these 3-D sources.
- **Footprint and inflation:** footprint from the real geometry; inflation 0.70 m (≥ circumscribed radius).
- **Collision monitor:**
  - slows to 30 % within 0.35 m of the footprint;
  - **approach** zone (footprint + 3 cm): the velocity is limited so that no collision can occur within 1.2 s along the *current* motion.
  - M6 change: the original *stop* zone blocked all motion, including backing away, once anything was inside it. That deadlocked the robot next to furniture twice (M3; M6 run 2: 0.056 m gap). Approach mode still prevents motion towards obstacles (T7 passes) and allows moving away.

### Approaching a target with a planar arm
1. **Candidate poses:** on a circle (radius = standoff 0.85 m) facing the target. Each is checked against the global costmap with the real polygon footprint; the approach across the nearest edge of the supporting surface is preferred.
2. **Route check:** a route must exist (ComputePathToPose) before the robot moves; otherwise NO_ROUTE, without moving.
3. **Two-stage approach:** Nav2 goes to a pre-approach pose 0.30 m back; the last segment is a slow, always collision-checked DriveOnHeading. Ending a full Nav2 approach close to a surface had put the surface inside the collision monitor's stop zone, which blocks every motion (deadlock).
   - **Settling (M6):** if the robot stays within 0.10 m / 0.6 rad of the pre-approach goal for 6 s without Nav2 finishing, the goal is cancelled and Nav2's collision-checked Spin finishes the heading.
   - Why: next to the east wall the footprint lies in the inflation band, and MPPI repeatedly stalled about 23° short of the goal heading (2 cm from the goal position) until the 300 s timeout.
   - Since the fix, T6 passed 3/3, each time with a +0.39–0.40 rad spin.
4. **Align:** a slow visual servo on fresh perception moves the object to y ≈ 0 (arm plane) and x ≈ 0.88 m (middle of the reach band). It drives through the velocity smoother and collision monitor, after a costmap check.
5. **Mid-drive blockage:** if Nav2 aborts because the planner rejects every route (the route became blocked mid-drive), the result is NO_ROUTE.

### Manipulation
- **IK:** closed-form planar IK (`manipulation/kinematics.py`). The geometry is parsed from the URDF; solutions are verified by FK and limit-checked. Generic 6-D IK does not apply to this arm.
- **MoveIt 2 move_group:** plans and executes the free-space joint moves (OMPL). Its planning scene comes from perceived surfaces/objects; the held object is attached.
- **Straight segments** (approach, lift, lower, retreat): IK waypoints, each validated with `/check_state_validity`.
- **Grasp:** level tool, TCP 0.15–0.18 m above the object's bottom, fingers across the object.
  - Success = finger opening between 0.004 and 0.035 m after closing, and again after the lift and the carry move.
  - At most 2 retries, only for grasp failures.
- **Place:** 0.15 m inside the edge facing the robot, after a free-space check.
  - Sequence: lower; open; retreat up 6 cm, then back; observe pose.
  - Verified by fresh perception.
- **Observe pose** `[-0.23, -1.16, 0.35, 1.45]`, chosen by a search that required:
  - out of the camera view;
  - inside the footprint;
  - MoveIt-valid;
  - plannable to and from the work poses (coplanar links cannot pass each other: an earlier pose was a dead end);
  - a collision-free straight path from zero.

### Real-time factor
The simulation runs at RTF ≈ 0.5–0.6. All rates are in sim time, `/clock` is throttled to 100 Hz, and wall-clock
waits assume RTF ≥ 0.4.
