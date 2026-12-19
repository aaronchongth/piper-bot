#!/usr/bin/env bash
# Build the RealSense driver's container image into images/realsense_driver.tar. Needs Docker, and most of an hour the first time.
#   tools/build_camera_image.sh [WORKSPACE]    the colcon workspace, by default ../ros_cameras_ws beside this repository
set -euo pipefail
cd "$(dirname "$0")/.."
here=$PWD
ws=$(realpath -m "${1:-../ros_cameras_ws}")
drivers=$ws/src/intrinsic-ros-camera-drivers
mkdir -p "$ws/src"
# Pinned: the driver is an open pull request, https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers/pull/56.
get() {     # folder, repository, commit
  [ -d "$1" ] || { git clone --quiet --no-checkout "https://github.com/intrinsic-ai/$2.git" "$1"; git -C "$1" checkout --quiet --detach "$3"; }
}
get "$ws/src/sdk-ros" sdk-ros f55424c9f7ebff70ffe180e2a2e11a5dd0be63f5
get "$drivers" intrinsic-ros-camera-drivers 979c28617d54e9ca1e6b9d357e1a8968a828fca3
cd "$ws"
"$drivers/scripts/setup_docker.sh" > /dev/null
"$drivers/docker_scripts/build_container.sh" --builder_name container-builder \
  --service_name realsense_driver --service_package flowstate_realsense \
  --dockerfile "$drivers/flowstate_realsense/flowstate/Dockerfile.flowstate_service"
cp images/realsense_driver/realsense_driver.tar "$here/images/"
echo "Wrote images/realsense_driver.tar"
