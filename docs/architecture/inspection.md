# M0 Environment Inspection — 2026-11-09

## Robot input (`input/robot/industrial_mobile_manipulator/`)
- Main file: `urdf/industrial_mobile_manipulator.urdf.xacro` (839 lines). Its `urdf/` folder also holds about 16 backup copies, which are ignored.
- `xacro` and `check_urdf` both pass. The model has 25 links and 24 joints (4 continuous wheels, 4 revolute arm joints, 2 prismatic fingers).
- **No meshes are referenced.** All geometry is primitive shapes. The only `filename=` entries are Gazebo plugins (mecanum drive, gz_ros2_control).
- Sensors: imu, front_laser (gpu_lidar), lidar_3d, ptz_camera, depth_camera (rgbd), wrist_camera.
- Arm joints all rotate about Y, so the arm is planar. Limits are ±1.2/±1.5/±1.8/±1.5 rad and the gripper fingers travel 0–0.05 m.

## Host
- Ubuntu 24.04.4 (WSL2), 24 cores, 11 GiB RAM (only ~1 GiB free when checked), 932 GB disk free.
- GPU: NVIDIA RTX 5050 Laptop, 8 GB, driver 592.19, reached through WSL `/dev/dxg`.

## Installed
| Component | Version |
|---|---|
| ROS 2 | Jazzy (desktop 0.11.0) |
| Gazebo | Harmonic (gz-sim 8.11.0) |
| ros_gz / bridge / sim | 1.0.24 / 1.0.22 / 1.0.22 |
| gz_ros2_control | 1.2.20 |
| ros2_controllers | 4.42.1 |
| Nav2 | 1.3.13 (incl. MPPI) |
| SLAM Toolbox | 2.8.5 |
| MoveIt 2 | 2.12.4 (setup assistant, configs_utils) |
| xacro, RSP, JSP, vision_msgs, cv_bridge | present |
| Ollama | 0.40.9: `qwen2.5vl:3b` (3.2 GB), `qwen2.5:3b` (1.9 GB) |

- The VLM in Ollama is `qwen2.5vl:3b`. Its runner reports **100% GPU**.

## Missing (install with apt; 25 debs, about 7 MB; needs sudo)
```bash
sudo apt install -y ros-jazzy-moveit-py ros-jazzy-twist-mux ros-jazzy-topic-tools \
  ros-jazzy-tf-transformations python3-rosdep python3-transforms3d \
  python3-pip python3-fastapi python3-uvicorn python3-websockets
sudo rosdep init && rosdep update
```
- `pip` is not installed. The Ollama Python client is not needed: the REST API is called with `requests`, which is already installed.
- Voice uses the browser's `speechSynthesis`, so nothing extra is installed for it.
- Optional, decided in M3: `ros-jazzy-pick-ik` (an IK plugin that handles under-actuated arms).
