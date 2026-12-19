# Container images that are built outside Bazel and not in git: tools/build_camera_image.sh writes realsense_driver.tar.
exports_files(
    glob(
        ["*.tar"],
        allow_empty = True,
    ),
    visibility = ["//visibility:public"],
)
