#!/usr/bin/env bash
# Build the real arm's ICON module into images/actuator_chain_hwm.tar.
#   tools/build_arm_image.sh [REPOSITORY]    strang_prototype_icon, by default beside this repository, with actuator_chain next to it
# Both repositories are private for now, so only people with access can build this. The simulation does not need it.
set -euo pipefail
cd "$(dirname "$0")/.."
here=$PWD
cd "${1:-../strang_prototype_icon}"
target=//hardware_modules/actuator_chain:ac_icon_hwm_image.tar
bazel build --symlink_prefix=/ "$target"
file=$(bazel cquery --symlink_prefix=/ --output=files "$target" 2>/dev/null)
cp -f "$(bazel info execution_root 2>/dev/null)/$file" "$here/images/actuator_chain_hwm.tar"
echo "Wrote images/actuator_chain_hwm.tar"
