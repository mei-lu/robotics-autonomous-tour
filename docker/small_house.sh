#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export GZ_SIM_RESOURCE_PATH="/opt/small_house/models:/opt/ros/jazzy/share/turtlebot3_gazebo/models:${GZ_SIM_RESOURCE_PATH:-}"
exec gz sim -r "$@" /opt/small_house/small_house.world
