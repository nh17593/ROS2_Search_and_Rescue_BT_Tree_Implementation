#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
set -u
sudo apt-get update
sudo apt-get install -y \
  curl \
  ros-humble-py-trees \
  ros-humble-py-trees-ros \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-turtlebot3-gazebo \
  ros-humble-cv-bridge \
  python3-opencv \
  python3-pytest

model_dir="$(dirname "${BASH_SOURCE[0]}")/ros2_ws/src/midterm/models"
model_path="${model_dir}/object_detection_yolox_2022nov.onnx"
model_url="https://media.githubusercontent.com/media/opencv/opencv_zoo/main/models/object_detection_yolox/object_detection_yolox_2022nov.onnx"
model_sha256="c5c2d13e59ae883e6af3b45daea64af4833a4951c92d116ec270d9ddbe998063"
mkdir -p "${model_dir}"
if ! printf '%s  %s\n' "${model_sha256}" "${model_path}" | sha256sum --check --status; then
  echo "Downloading OpenCV Zoo YOLOX detector model..."
  curl --fail --location --retry 3 --output "${model_path}.download" "${model_url}"
  printf '%s  %s\n' "${model_sha256}" "${model_path}.download" | sha256sum --check
  mv "${model_path}.download" "${model_path}"
fi

cd "$(dirname "${BASH_SOURCE[0]}")/ros2_ws"
rosdep install --from-paths src --ignore-src -r -y
