load("@intrinsic-core//bazel:python.bzl", "py_binary", "py_library")

py_library(
    name = "motion",
    srcs = ["motion.py"],
    deps = [
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/skills:move_robot_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:errors",
        "@intrinsic_apis//intrinsic/math/proto:point_py_pb2",
        "@intrinsic_apis//intrinsic/math/proto:vector3_py_pb2",
        "@intrinsic_apis//intrinsic/motion_planning/proto/v1:geometric_constraints_py_pb2",
        "@intrinsic_apis//intrinsic/world/proto:object_world_refs_py_pb2",
    ],
)

py_binary(
    name = "move",
    srcs = ["move.py"],
    deps = [
        ":motion",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/flags",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/skills:move_robot_py_pb2",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:errors",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_py_pb2",
    ],
)

py_binary(
    name = "demo",
    srcs = ["demo.py"],
    deps = [
        ":motion",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/flags",
        "@com_google_absl_py//absl/logging",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/python:icon",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:errors",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/grpc:connection",
        "@intrinsic_apis//intrinsic/icon/actions:point_to_point_move_py_pb2",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_py_pb2",
    ],
)

py_library(
    name = "look",
    srcs = ["look.py"],
    data = [
        "//models/piper_arm:piper_arm_d435.sdf",
        "//models/piper_grinder:piper_grinder.sdf",
    ],
    deps = [
        ":motion",
        "@intrinsic-core//intrinsic_motion_planning/intrinsic/motion_planning/skills:move_robot_py_pb2",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/client/v1/python/camera:cameras",
        "@intrinsic-core//intrinsic_sdk/intrinsic/math/python:data_types",
        "@intrinsic-core//intrinsic_sdk/intrinsic/resources/client:resource_registry_client",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_py_pb2",
    ],
)

py_binary(
    name = "obstacles",
    srcs = ["obstacles.py"],
    deps = [
        ":look",
        ":motion",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/flags",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:errors",
    ],
)

py_binary(
    name = "pepper",
    srcs = ["pepper.py"],
    deps = [
        ":look",
        ":motion",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/flags",
        "@com_google_absl_py//absl/logging",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/python:icon",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:deployments",
        "@intrinsic-core//intrinsic_sdk/intrinsic/solutions:errors",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/grpc:connection",
        "@intrinsic_apis//intrinsic/icon/actions:point_to_point_move_py_pb2",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_py_pb2",
    ],
)
