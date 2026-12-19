load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/hardware_devices/build_defs:hardware_device.bzl", "intrinsic_hardware_device")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("@intrinsic-core//intrinsic/assets/services/build_defs:services.bzl", "intrinsic_service")

package(default_visibility = ["//visibility:public"])

# A RealSense D435 as the overhead camera, through Core's ROS camera service. In simulation that service hands out what
# Gazebo renders.
sdf_scene_object(
    name = "sdf",
    src = "overhead_d435.sdf",
)

intrinsic_scene_object(
    name = "scene_object",
    manifest = "scene_object_manifest.textproto",
    scene_object = ":sdf",
)

intrinsic_hardware_device(
    name = "overhead_d435",
    assets = [
        ":scene_object",
        "@intrinsic-core//intrinsic_perception/intrinsic/perception/cameras/services:ros_camera_service",
    ],
    manifest = "manifest.textproto",
)

# The real one, on this machine's USB, also while the arm is simulated. Needs //models/realsense_driver.
intrinsic_service(
    name = "real_camera_service",
    default_config = "//configs:d435_real_camera.textproto",
    images = ["@intrinsic-core//intrinsic_perception/intrinsic/perception/cameras/services/v1:ros_camera_service_image.tar"],
    manifest = "real_service_manifest.textproto",
    deps = [
        "@intrinsic_apis//intrinsic/assets/services/proto/v1:dynamic_reconfiguration_proto",
        "@intrinsic_apis//intrinsic/assets/services/proto/v1:service_state_proto",
        "@intrinsic_apis//intrinsic/perception/proto/v1:camera_config_proto",
        "@intrinsic_apis//intrinsic/perception/proto/v1:camera_config_service_proto",
        "@intrinsic_apis//intrinsic/perception/proto/v1:camera_service_proto",
    ],
)

intrinsic_hardware_device(
    name = "overhead_d435_real",
    assets = [
        ":real_camera_service",
        ":scene_object",
    ],
    manifest = "real_manifest.textproto",
)
