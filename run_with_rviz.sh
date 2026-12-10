#!/bin/bash
cd ~/ws_lidar
sudo -E bash -c '
set -e
source /opt/ros/jazzy/setup.bash
source /home/robotpi/ws_lidar/install/setup.bash
ros2 launch imu_lidar_sensor_fusion fusion_launch.py use_rviz:=true
