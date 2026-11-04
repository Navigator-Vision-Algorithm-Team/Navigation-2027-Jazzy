#!/usr/bin/env bash
set -euo pipefail

: "${ROS_DISTRO:?ROS_DISTRO must be set to jazzy or lyrical}"

apt-get update -qq
apt-get install -y "ros-${ROS_DISTRO}-ros-gz"