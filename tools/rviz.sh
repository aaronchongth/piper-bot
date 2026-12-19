#!/usr/bin/env bash
# RViz on the arm as the solution believes it to be. Needs ros-lyrical-desktop and ros-lyrical-rmw-zenoh-cpp.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/lyrical/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=0    # the bridge's, whatever this shell uses
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/127.0.0.1:17447"]'
# choom: if memory runs out, the kernel stops RViz and not the cluster.
exec choom -n 1000 -- ros2 run rviz2 rviz2 -d configs/piper.rviz "$@"
