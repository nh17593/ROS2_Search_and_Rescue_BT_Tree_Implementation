#!/usr/bin/env bash
set -eo pipefail

project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$project_dir/ros2_ws/install/setup.bash"
set -u
export TURTLEBOT3_MODEL=waffle
fastdds_profile="$project_dir/ros2_ws/install/midterm/share/midterm/config/fastdds_udp_only.xml"
export FASTRTPS_DEFAULT_PROFILES_FILE="$fastdds_profile"
export FASTDDS_DEFAULT_PROFILES_FILE="$fastdds_profile"
exec ros2 launch midterm final_project.launch.py "$@"
