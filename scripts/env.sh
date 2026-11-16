#!/usr/bin/env bash
# Source this file: isolates the project from other ROS 2 / Gazebo sessions on this machine.
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PROJECT_ROOT
export MAJOR_PROJECT_SESSION=1   # marker inherited by every process we start (used by stop_major_project.sh)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export GZ_PARTITION=${GZ_PARTITION:-major_project}
export ROS_LOCALHOST_ONLY=0
source /opt/ros/jazzy/setup.bash
[ -f "$PROJECT_ROOT/install/setup.bash" ] && source "$PROJECT_ROOT/install/setup.bash"
# WSL2: Mesa defaults to llvmpipe (CPU). Route OpenGL/EGL to the NVIDIA GPU via D3D12 so Gazebo
# sensor rendering runs on the GPU (measured: RTF 0.43 on llvmpipe).
if grep -qi microsoft /proc/version 2>/dev/null; then
  export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}
fi
