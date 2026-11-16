# Completion report (2026-11-10, updated after M7/M8)

## What works
- **One command:** `./start_major_project.sh` brings the whole system up in 7 readiness-checked stages, and the website runs at http://127.0.0.1:8000. `./stop_major_project.sh` shuts it down. Both were validated from a clean shell.
- **Language:** a natural-language command goes through Qwen2.5-VL (Ollama), a JSON schema and grounding guards. Ambiguous or invalid commands get a clarification question.
- **Task consistency verification** with live sensor data, before any motion:
  - missing objects and destinations get the exact mandatory messages (shown and spoken), with no motion;
  - identity ambiguity → asks the user;
  - no substitution of a similar object;
  - stale or uncertain evidence → asks the user.
- **Execution** (Gazebo Harmonic, real sensors, real contacts):
  - Nav2 navigation with SLAM map + AMCL, obstacle avoidance and replanning, slowing for moving obstacles;
  - perception-servo alignment;
  - MoveIt 2 + planar-IK grasp, transport, place;
  - COMPLETED only after an independent final verification of identity and position.
- **Website extras (display / input only):**
  - live annotated camera panel (320×240, streams only while viewed);
  - "Open 3D view" button (one Gazebo GUI);
  - browser voice input: transcript into the command box, auto-send off by default, same backend path as typing.
  - A failure in these extras cannot reach the executor, perception or the safety supervisor: the camera is a separate subscription in the web backend, and perception's drawing is wrapped.
- **Safety:** stops on lost localization, stale sensors, a lost subsystem, no route (also mid-drive), user cancel, or grasp failure (max 2 retries). Success is never reported unverified.

## What was tested (details: docs/testing/results.md)
- **All 10 required tests passed in the M6 campaign.** Tests 1–4, 6, 7 and the M1 sensor/motion checks ran on the final code; T6 passed 3/3 after its fix.
- **Failure handling passed:** cancel mid-task, sensor loss, route blocked mid-drive, no route at start, kidnapped robot, grasp failure.
- **87 unit tests.**
- **Website tests** drive the real page in headless Chrome.

## Final verification after M7/M8 (final code)
- **Test 4** (identity with the 0.06 m limit) passed.
- **Tests 9 and 10** through the website passed (7/7) with the camera open; task time 197 s vs 202–215 s in M5.
- **UI extras:** 9/9.
- **Stop script:** now waits until Gazebo and all processes have exited.

## Scope reduction (M11)
Shelves and cylinders were removed from the world (YAML only) to cut run time; the map was rebuilt.
Measured: idle real-time factor 0.632 → 0.701 (median 0.709 → 0.769); placement-area task 289/184/186 s
(mean 220 s) before → 181/196/166, 177/170/165 and 173/166/166 s (mean 173 s, 9 runs) after. "The shelf" is now a missing
destination (tested: M2 T3c). Objects in the world: bottles and boxes only.

## Honest limitations
- **Bottles only:** only bottles were grasped in simulation. Boxes are detected and classified, but never grasped (cylinders were removed from the world in M11; the classifier still distinguishes them).
- **Voice input not verified with a real microphone:** headless tests use a fake recogniser. Chrome/Edge send the audio to a cloud speech service.
- **Camera panel below the requested rate:** 2.4–2.7 fps (wall), bounded by perception's camera callback at RTF ~0.6; not raised.
- **M2 T3b** ("purple tray") crashed once in the test harness; re-run alone it passed (shown + spoken, no motion). The crash did not reproduce; its cause (likely a ground-truth query returning nothing) is unconfirmed, and the query is now retried.
- **Speech not verified audibly:** browser speech was checked as "the page hands the exact text to `speechSynthesis.speak`" (headless, no audio). Real audio output was not verified, and browsers may need one user click first.
- **10–15 minutes per task** at the simulation's real-time factor (~0.5–0.6); waits assume RTF ≥ 0.4.
- **Not every test re-ran on the final commit.** Tests 5, 8, 9, 10 and most failure cases ran on earlier M6 commits. The final change (pre-approach heading settle + spin) affects every approach and was verified only through T6 ×3 and T7.
- **T6 was intermittent before its fix** (MPPI stalls next to walls inside the inflation band). The fix finishes the heading with a spin; 3/3 runs since. Other tight spots near walls may still need it.
- **Verification only knows what the camera has seen:** run "Survey environment" first. One survey viewpoint is configured.
- **Tolerances:**
  - placement point ~0.10 m inside the edge (target 0.15);
  - placement verified-vs-GT error 2–5 cm;
  - consistency threshold relaxed to 0.06 m because of AMCL viewpoint spread.
- **Grasp workspace:** level side grasps only (reach band x 0.75–1.00 m at grasp height); objects deeper than ~0.2 m from a surface edge are unreachable.
- **Cancel while holding:** the object stays in the gripper (robot stopped).
- **Many unmapped obstacles in view** → localization DEGRADED → the robot refuses to start (conservative).
- **Shelf as a destination** is not verified in simulation.
- **Clearance:** the closest measured pass to an obstacle was 4.4 cm (T6, crate_2). There were no collisions.
- **Start/stop:** once, a start refused because a Gazebo server from the previous test suite was still exiting; the origin of that process is unconfirmed. The rerun passed.
