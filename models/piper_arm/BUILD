load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_control/intrinsic/icon/hal/bzl:resources.bzl", "hardware_module_manifest")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/hardware_devices/build_defs:hardware_device.bzl", "intrinsic_hardware_device")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/services/build_defs:services.bzl", "intrinsic_service")

package(default_visibility = ["//visibility:public"])

# tools/move/obstacles.py takes the arm's shape from it.
exports_files(["piper_arm_d435.sdf"])

# The arm with its grinder wrist, as an ICON hardware device for simulation: Gazebo runs the
# hardware module itself, so the device ships Intrinsic's stub image for both modes. The real
# arm needs a driver here.
_STUB = "@intrinsic-core//intrinsic_control/intrinsic/icon/hardware_modules/gazebo_hwm_stub:gazebo_hwm_stub_image.tar"

# The SDF, GLB and updates files are written by tools/build_sdf.py.
sdf_scene_object(
    name = "sdf",
    src = "piper_arm.sdf",
    sdf_assets = glob(
        ["*.glb"],
        exclude = ["*_d435.glb"],
    ),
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
    name = "piper_arm",
    assets = [
        ":scene_object",
        ":service",
    ],
    manifest = "manifest.textproto",
)

# The same arm with a RealSense D435 as the overhead camera. It has the same asset IDs, so a solution takes one or the other.
sdf_scene_object(
    name = "sdf_d435",
    src = "piper_arm_d435.sdf",
    sdf_assets = glob(
        ["*.glb"],
        exclude = ["base.glb"],
    ),
    updates_pbtxts = [
        "limits.updates.pbtxt",
        "poses.updates.pbtxt",
    ],
)

intrinsic_scene_object(
    name = "scene_object_d435",
    manifest = "scene_object_manifest.textproto",
    scene_object = ":sdf_d435",
)

intrinsic_hardware_device(
    name = "piper_arm_d435",
    assets = [
        ":scene_object_d435",
        ":service",
    ],
    manifest = "manifest.textproto",
)

# The real arm, only read, with the D435 overhead. The module's image is not in git: tools/build_arm_image.sh.
intrinsic_service(
    name = "service_real",
    default_config = "real_read_only_config.textproto",
    images = ["//images:actuator_chain_hwm.tar"],
    manifest = "real_service_manifest.textproto",
    deps = [
        "@com_google_protobuf//:wrappers_proto",
        "@intrinsic_apis//intrinsic/assets/services/proto/v1:service_state_proto",
        "@intrinsic_apis//intrinsic/icon/hal/proto:hardware_module_config_proto",
    ],
)

intrinsic_hardware_device(
    name = "piper_arm_real",
    assets = [
        ":scene_object_d435",
        ":service_real",
    ],
    manifest = "manifest.textproto",
)

# The real arm with torque. Its own limits and poses: the rest pose of assets/poses.json is beyond these limits.
sdf_scene_object(
    name = "sdf_real",
    src = "piper_arm_d435.sdf",
    sdf_assets = glob(
        ["*.glb"],
        exclude = ["base.glb"],
    ),
    updates_pbtxts = [
        "real_limits.updates.pbtxt",
        "real_poses.updates.pbtxt",
    ],
)

intrinsic_scene_object(
    name = "scene_object_real",
    manifest = "scene_object_manifest.textproto",
    scene_object = ":sdf_real",
)

intrinsic_service(
    name = "service_real_power",
    default_config = "real_config.textproto",
    images = ["//images:actuator_chain_hwm.tar"],
    manifest = "real_service_manifest.textproto",
    deps = [
        "@com_google_protobuf//:wrappers_proto",
        "@intrinsic_apis//intrinsic/assets/services/proto/v1:service_state_proto",
        "@intrinsic_apis//intrinsic/icon/hal/proto:hardware_module_config_proto",
    ],
)

intrinsic_hardware_device(
    name = "piper_arm_real_power",
    assets = [
        ":scene_object_real",
        ":service_real_power",
    ],
    manifest = "manifest.textproto",
)
