#!/bin/bash

set -e

if [ -z "$1" ]; then
  echo "Usage: $0 <xarm_ip>"
  exit 1
fi

XARM_IP="$1"

echo "Setting up ROS environment..."
source ~/ros_ws/devel/setup.bash

echo "Starting JoyCon teleop only, xArm IP: ${XARM_IP}"
rosrun xarm_sys scripts/xarm_joycon/examples/lerobot_joycon_gpos_xarm6_new.py --ip "${XARM_IP}" --control-real
