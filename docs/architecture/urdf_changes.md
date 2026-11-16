# URDF changes (working copy vs. user original)

Original: `input/robot/industrial_mobile_manipulator/` (unchanged; identical to `~/ros2_ws/src/industrial_mobile_manipulator`).
Working copy: `src/robot_description/` (ROS package renamed to `robot_description`).
Main file: `urdf/industrial_mobile_manipulator.urdf.xacro`. Changes in the file are marked `[M1]`.

## Mechanical design: unchanged
All links, joints, origins, dimensions, masses, inertias, joint limits, arm, gripper, wheels and sensor mounts are identical.
`tests/unit/test_robot_description.py::test_design_preserved` pins key values.

## Validation of the original (M1)
| Check | Result |
|---|---|
| xacro → URDF, `check_urdf` | OK: one tree rooted at `base_footprint`, 25 links, 24 joints |
| Joint limits | All 4 revolute and 2 prismatic joints have lower < upper and positive effort/velocity |
| Inertials / collisions | Every link on a moving joint has both. 11 links have neither (4 wheel brackets, `base_footprint`, 6 sensor frames). All are on fixed joints, so SDF merges them into their parent. No change |
| TF names | Unique and descriptive. Camera frames were X-forward with no optical frames (fixed, see 3) |

## Changes
| # | What | Why |
|---|---|---|
| 1 | gz_ros2_control `<parameters>`: `/home/bhuvan_s/ros2_ws/src/.../ros2_controllers.yaml` → `$(arg controllers_config)` (new xacro arg, passed by `launch/sim.launch.py`) | The hard-coded path pointed outside the project and would have loaded another workspace's config. The YAML now lives in `config/controllers/ros2_controllers.yaml`, contents unchanged |
| 2 | MecanumDrive `odom_topic`: `/model/robotnik_mobile_manipulator/odometry` → `/odom` | Wrong model name; standard topic name |
| 3 | Added `ptz_camera_optical_frame`, `depth_camera_optical_frame`, `wrist_camera_optical_frame` (fixed, rpy −π/2 0 −π/2 from each camera link) and pointed each camera's `gz_frame_id` at them | Images and camera_info must be in a REP-103 optical frame (z forward) to project depth into 3D. Sensor poses are unchanged |
| 4 | Wheel `fdir1` now has `gz:expressed_in="base_footprint"` with the same directions as before (FL/RR `1 -1 0`, FR/RL `1 1 0`) | A wheel-local `fdir1` rotates with the spinning wheel, so the friction direction would change continuously. Changed before testing, following Gazebo's mecanum example; the original was not measured. `base_link` is lumped into `base_footprint` in SDF, hence that frame name. Verified: strafe gives 0.808 m lateral and 0.000 m forward drift |
| 5 | MecanumDrive `wheelbase` 0.58 → 0.533 and `wheel_separation` 0.66 → 0.607 (plugin kinematics only; the wheel joints stay at ±0.29/±0.33) | Yaw calibration. Commanded 1.60 rad turned the robot 1.749 rad (ground truth) while odom reported 1.609 rad. Effective lx+ly = 0.570 m. After the change: ground truth 1.610 rad, odom 1.611 rad. Forward and strafe kinematics do not use these values |
| 6 | Package: name `industrial_mobile_manipulator` → `robot_description`; real description/license; removed the unused `ros_gz_sim` build dependency; dropped 15 backup `.xacro*` files, the empty `src/` and `include/`, and the old `worlds/mobile_manipulator_world.sdf` (replaced by the generated lab world) | No duplicate package names with `~/ros2_ws`. Only the main xacro is used |

## Not changed (noted for later milestones)
- Simple isotropic arm inertias (`0.002·m`) from the original `inertial` macro. The arm is stable in simulation (it tracks goals with 0.000 rad error), so they were left alone.
- The `ros2_control` hardware uses position command interfaces. How gz_ros2_control applies them, and so how much squeeze force the gripper gets (effort limit 10 N), is unverified. To be measured in M3.
- The header comment "Arm joints are fixed in a showcase pose" is out of date (the joints are actuated). Comment only.
