load("@intrinsic-core//bazel:python.bzl", "py_binary")

# jog_interactive.py is copied unchanged from intrinsic-ai/intrinsic-omts 20261102.0 (Apache-2.0).
py_binary(
    name = "jog_interactive",
    srcs = ["jog_interactive.py"],
    deps = [
        "@com_github_grpc_grpc//src/python/grpcio/grpc:grpcio",
        "@com_google_absl_py//absl:app",
        "@com_google_absl_py//absl/flags",
        "@com_google_absl_py//absl/logging",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/actions:joint_jogging_py_pb2",
        "@intrinsic-core//intrinsic_control/intrinsic/icon/python:icon",
        "@intrinsic-core//intrinsic_sdk/intrinsic/util/grpc:connection",
        "@intrinsic_apis//intrinsic/icon/proto:joint_space_py_pb2",
        "@intrinsic_apis//intrinsic/kinematics/types:joint_limits_py_pb2",
    ],
)
