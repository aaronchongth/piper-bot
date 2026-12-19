load("@com_google_protobuf//bazel:proto_library.bzl", "proto_library")
load("@intrinsic-core//intrinsic/assets/services/build_defs:services.bzl", "intrinsic_service")

package(default_visibility = ["//visibility:public"])

# The driver from https://github.com/intrinsic-ai/intrinsic-ros-camera-drivers/pull/56, built by tools/build_camera_image.sh.
# The config's proto is copied from there.
proto_library(
    name = "config_proto",
    srcs = ["realsense_driver_config.proto"],
)

intrinsic_service(
    name = "realsense_driver",
    default_config = "default_config.textproto",
    images = ["//images:realsense_driver.tar"],
    manifest = "manifest.textproto",
    deps = [":config_proto"],
)
