#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source /data/ros2_joycon_rlds/install/setup.bash

ros2 launch xarm_sys_ros2 xarm_joycon_rlds.launch.py
