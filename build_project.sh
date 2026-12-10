#!/bin/bash
cd ~/ws_lidar
source /opt/ros/jazzy/setup.bash
colcon build
source ~/ws_lidar/install/setup.bash
