#!/bin/bash
set -euo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
cd ros_ws
colcon test --packages-select "$1" --event-handlers console_cohesion+ --return-code-on-test-failure