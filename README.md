# FPV Lab 2 — Autonomous UAV Point-to-Point Flight

ROS 2 Jazzy + ArduPilot SITL + Gazebo Harmonic (Variant 27: dx = 5.8 m, dy = 1.1 m).

## Build & Run
```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select fpv_lab2 --symlink-install
./start_sim.sh
```
