load("@intrinsic-core//intrinsic/assets/build_defs:solution.bzl", "intrinsic_solution")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/build_defs:asset.bzl", "intrinsic_asset_instance")
load("//bazel:imported_asset.bzl", "imported_asset_bundle")

package(default_visibility = ["//visibility:public"])

# The arm in simulation: ICON, the motion planner, Gazebo and the ROS 2 bridge for RViz. See docs/intrinsic.md.
intrinsic_solution(
    name = "piper_solution",
    assets = [
        "@intrinsic-core//intrinsic/simulation/gazebo/asset:gazebo_simulator_type",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/machines/common:generic_icon_mainloop_type",
        "@intrinsic-core//incode/motion_planning/skills:move_robot_skill",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/service:motion_planner_service_asset",
        "//models/piper_arm",
        "//models/piper_grinder",
        "//models/post",
        "//models/table",
        ":flowstate_ros_bridge_asset",
    ],
    default_operation_mode = "sim",
    instances = [
        ":flowstate_ros_bridge",
        ":gazebo_simulator",
        ":icon",
        ":motion_planner_service",
        ":piper_arm",
        ":piper_grinder",
        ":post",
        ":table",
    ],
    object_world_updates = ["//configs:scene.updates.pbtxt"],
)

intrinsic_asset_instance(
    name = "piper_arm",
    asset = "com.piperbot.piper_arm",
    instance_name = "piper_arm",
)

intrinsic_asset_instance(
    name = "piper_grinder",
    asset = "com.piperbot.piper_grinder",
    instance_name = "piper_grinder",
)

# Parked out of reach; tools/move/demo.py puts it in the way.
intrinsic_asset_instance(
    name = "post",
    asset = "com.piperbot.post",
    instance_name = "post",
)

intrinsic_asset_instance(
    name = "table",
    asset = "com.piperbot.table",
    instance_name = "table",
)

# Plans for the move_robot skill.
intrinsic_asset_instance(
    name = "motion_planner_service",
    asset = "ai.intrinsic.motion_planner_service",
    instance_name = "motion_planner_service",
)

intrinsic_asset_instance(
    name = "icon",
    asset = "ai.intrinsic.generic_realtime_control_service",
    instance_name = "icon",
    service_config = "//configs:icon_sim.textproto",
)

intrinsic_asset_instance(
    name = "gazebo_simulator",
    asset = "ai.intrinsic.gazebo_simulator",
)

imported_asset_bundle(
    name = "flowstate_ros_bridge_asset",
    bundle = "@flowstate_ros_bridge_bundle//:flowstate_ros_bridge.bundle.tar",
    manifest = "//configs:flowstate_ros_bridge_manifest.textproto",
)

intrinsic_asset_instance(
    name = "flowstate_ros_bridge",
    asset = "ai.intrinsic.flowstate_ros_bridge",
    instance_name = "flowstate_ros_bridge",
    service_config = "//configs:flowstate_ros_bridge.textproto",
)
