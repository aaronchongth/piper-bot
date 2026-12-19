load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_control/intrinsic/icon/hal/bzl:resources.bzl", "hardware_module_manifest")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/hardware_devices/build_defs:hardware_device.bzl", "intrinsic_hardware_device")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/services/build_defs:services.bzl", "intrinsic_service")

package(default_visibility = ["//visibility:public"])

# tools/move/obstacles.py takes the arm's shape from it.
exports_files(["piper_grinder.sdf"])

# The grinder's drive, turned by the arm's sixth motor, as a hardware device of its own. For
# simulation only, like //models/piper_arm.
_STUB = "@intrinsic-core//intrinsic_control/intrinsic/icon/hardware_modules/gazebo_hwm_stub:gazebo_hwm_stub_image.tar"

# The SDF, GLB and updates files are written by tools/build_sdf.py.
sdf_scene_object(
    name = "sdf",
    src = "piper_grinder.sdf",
    sdf_assets = glob(["*.glb"]),
    updates_pbtxts = [
        "limits.updates.pbtxt",
        "poses.updates.pbtxt",
    ],
)

intrinsic_scene_object(
    name = "scene_object",
    manifest = "scene_object_manifest.textproto",
    scene_object = ":sdf",
)

hardware_module_manifest(
    name = "service_manifest",
    image = _STUB,
    image_sim = _STUB,
    manifest = "service_manifest.textproto",
)

intrinsic_service(
    name = "service",
    default_config = "default_config.textproto",
    images = [_STUB],
    manifest = ":service_manifest",
    deps = [
        "@intrinsic_apis//intrinsic/assets/services/proto/v1:service_state_proto",
        "@intrinsic_apis//intrinsic/icon/hal/proto:hardware_module_config_proto",
        "@intrinsic_apis//intrinsic/icon/hardware_modules/sim_bus:sim_bus_hardware_module_proto",
    ],
)

intrinsic_hardware_device(
    name = "piper_grinder",
    assets = [
        ":scene_object",
        ":service",
    ],
    manifest = "manifest.textproto",
)
