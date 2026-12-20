load("@intrinsic-core//intrinsic/assets/build_defs:solution.bzl", "intrinsic_solution")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/build_defs:asset.bzl", "intrinsic_asset_instance")
load("//bazel:imported_asset.bzl", "imported_asset_bundle")

package(default_visibility = ["//visibility:public"])

# The arm in simulation: ICON, the motion planner, Gazebo and the ROS 2 bridge for RViz. See docs/intrinsic.md.
ASSETS = [
    "@intrinsic-core//intrinsic/simulation/gazebo/asset:gazebo_simulator_type",
    "@intrinsic-core//intrinsic_control/intrinsic/icon/machines/common:generic_icon_mainloop_type",
    "@intrinsic-core//incode/motion_planning/skills:move_robot_skill",
    "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/service:motion_planner_service_asset",
    "//models/piper_grinder",
    "//models/post",
    "//models/table",
    ":flowstate_ros_bridge_asset",
]

INSTANCES = [
    ":flowstate_ros_bridge",
    ":gazebo_simulator",
    ":icon",
    ":motion_planner_service",
    ":piper_arm",
    ":piper_grinder",
    ":post",
    ":table",
]

# As many as PILLARS in tools/build_sdf.py and tools/move/obstacles.py.
PILLARS = ["pillar_%d" % i for i in range(40)]

intrinsic_solution(
    name = "piper_solution",
    assets = ASSETS + ["//models/piper_arm"],
    default_operation_mode = "sim",
    instances = INSTANCES,
    object_world_updates = ["//configs:scene.updates.pbtxt"],
)

D435_ASSETS = ASSETS + [
    "//models/pillar",
    "//models/piper_arm:piper_arm_d435",
]

D435_INSTANCES = INSTANCES + [":" + p for p in PILLARS]

D435_UPDATES = [
    "//configs:scene.updates.pbtxt",
    "//configs:d435.updates.pbtxt",
]

# The same with a RealSense D435 as the overhead camera, and what tools/move/obstacles.py needs.
intrinsic_solution(
    name = "piper_d435_solution",
    assets = D435_ASSETS + ["//models/overhead_d435"],
    default_operation_mode = "sim",
    instances = D435_INSTANCES + [":overhead_d435"],
    object_world_updates = D435_UPDATES,
)

# The arm simulated, the D435 real: tools/build_camera_image.sh first.
intrinsic_solution(
    name = "piper_real_d435_solution",
    assets = D435_ASSETS + [
        "//models/overhead_d435:overhead_d435_real",
        "//models/realsense_driver",
    ],
    default_operation_mode = "sim",
    instances = D435_INSTANCES + [
        ":overhead_d435_real",
        ":realsense_driver",
    ],
    object_world_updates = D435_UPDATES,
)

# The arm and the D435 real, the arm only read: tools/build_arm_image.sh and tools/build_camera_image.sh first. In sim mode
# without a simulator, because Core's real mode wants a realtime kernel.
REAL_ASSETS = [a for a in ASSETS if "gazebo" not in a]

intrinsic_solution(
    name = "piper_real_read_only_solution",
    assets = REAL_ASSETS + [
        "//models/overhead_d435:overhead_d435_real",
        "//models/pillar",
        "//models/piper_arm:piper_arm_real",
        "//models/realsense_driver",
    ],
    default_operation_mode = "sim",
    instances = [i for i in D435_INSTANCES if i not in (":gazebo_simulator", ":icon")] + [
        ":icon_real_read_only",
        ":overhead_d435_real",
        ":realsense_driver",
    ],
    object_world_updates = D435_UPDATES,
)

# The same with torque.
intrinsic_solution(
    name = "piper_real_solution",
    assets = REAL_ASSETS + [
        "//models/overhead_d435:overhead_d435_real",
        "//models/pillar",
        "//models/piper_arm:piper_arm_real_power",
        "//models/realsense_driver",
    ],
    default_operation_mode = "sim",
    instances = [i for i in D435_INSTANCES if i not in (":gazebo_simulator", ":icon")] + [
        ":icon_real",
        ":overhead_d435_real",
        ":realsense_driver",
    ],
    object_world_updates = D435_UPDATES,
)

intrinsic_asset_instance(
    name = "overhead_d435",
    asset = "com.piperbot.overhead_d435",
    instance_name = "overhead_d435",
    service_config = "//configs:d435_camera.textproto",
)

intrinsic_asset_instance(
    name = "overhead_d435_real",
    asset = "com.piperbot.overhead_d435",
    instance_name = "overhead_d435",
    service_config = "//configs:d435_real_camera.textproto",
)

intrinsic_asset_instance(
    name = "realsense_driver",
    asset = "com.piperbot.realsense_driver",
    instance_name = "realsense_driver",
)

[
    intrinsic_asset_instance(
        name = p,
        asset = "com.piperbot.pillar",
        instance_name = p,
    )
    for p in PILLARS
]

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
    name = "icon_real_read_only",
    asset = "ai.intrinsic.generic_realtime_control_service",
    instance_name = "icon",
    service_config = "//configs:icon_real_read_only.textproto",
)

intrinsic_asset_instance(
    name = "icon_real",
    asset = "ai.intrinsic.generic_realtime_control_service",
    instance_name = "icon",
    service_config = "//configs:icon_real.textproto",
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
