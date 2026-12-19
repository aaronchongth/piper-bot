load("@intrinsic-core//intrinsic/scene/build_defs:sdf_scene_object.bzl", "sdf_scene_object")
load("@intrinsic-core//intrinsic_sdk/intrinsic/assets/scene_objects/build_defs:scene_object.bzl", "intrinsic_scene_object")

package(default_visibility = ["//visibility:public"])

# What tools/move/obstacles.py builds the things it sees from. pillar.glb is written by tools/build_sdf.py.
sdf_scene_object(
    name = "sdf",
    src = "pillar.sdf",
    sdf_assets = ["pillar.glb"],
)

intrinsic_scene_object(
    name = "pillar",
    manifest = "manifest.textproto",
    scene_object = ":sdf",
)
