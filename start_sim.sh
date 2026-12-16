#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
WORLD_SDF="${WORLD_SDF:-$HOME/ardupilot_gazebo/worlds/iris_maze.sdf}"

open_term() {
  local title="$1"
  local cmd="$2"

  if command -v gnome-terminal >/dev/null 2>&1; then
    gnome-terminal --title="$title" -- bash -lc "$cmd; exec bash"
  elif command -v xfce4-terminal >/dev/null 2>&1; then
    xfce4-terminal --title="$title" -e "bash -lc '$cmd; exec bash'"
  elif command -v konsole >/dev/null 2>&1; then
    konsole --new-tab -p tabtitle="$title" -e bash -lc "$cmd; exec bash"
  elif command -v xterm >/dev/null 2>&1; then
    xterm -T "$title" -hold -e bash -lc "$cmd; exec bash" &
  else
    echo "No supported terminal emulator found."
    exit 1
  fi
}

rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true

ROS_INIT="set +u; source /opt/ros/jazzy/setup.bash; source '$PROJECT_DIR/install/setup.bash'; export FASTRTPS_DEFAULT_PROFILES_FILE='$HOME/course_project/fastdds_udp.xml'; set -u"

echo "1. Starting Gazebo Sim (iris_maze)..."
GPU_ENV="__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __VK_LAYER_NV_optimus=NVIDIA_only"
open_term "Gazebo - iris_maze" "$ROS_INIT && $GPU_ENV gz sim -v4 -r '$WORLD_SDF'"
sleep 3

echo "2. Starting ArduPilot SITL..."
open_term "ArduPilot SITL" \
  "cd '$ARDUPILOT_DIR/Tools/autotest' && python3 sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --out=127.0.0.1:14550 --map --console"
sleep 3

echo "3. Starting ros_gz_bridge (/odometry + /clock)..."
open_term "ROS2 Bridge" \
  "$ROS_INIT && ros2 run ros_gz_bridge parameter_bridge '/model/iris_with_gimbal/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry' '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' --ros-args -r /model/iris_with_gimbal/odometry:=/odometry"
sleep 2

echo "4. Starting ROS2 Flight Node (Variant 27: dx=5.8, dy=1.1)..."
open_term "ROS2 FlightTest (Var 27)" \
  "$ROS_INIT && echo 'Waiting for EKF/GPS initialization (14 s)...' && sleep 14 && ros2 run fpv_lab2 flight_test"

echo "All 4 components launched. Flight will start automatically in 14 seconds."
