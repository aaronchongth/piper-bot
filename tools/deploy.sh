#!/usr/bin/env bash
#   tools/deploy.sh          the overhead camera is a shape only
#   tools/deploy.sh d435     it is a RealSense D435, simulated
#   tools/deploy.sh real-d435    the arm is simulated, the D435 is the one plugged into this machine
#   tools/deploy.sh real-arm     the arm and the D435 are real, and the arm is only read: nothing can move it
#   tools/deploy.sh real-arm-power     the same with torque: the arm can move. Asks first
# Build and deploy the simulation, load the new model into Gazebo and RViz's bridge, and wait until ICON is enabled.
set -euo pipefail
cd "$(dirname "$0")/.."
address="${ADDRESS:-localhost:17080}"
solution=piper_solution
case "${1:-}" in
  d435) solution=piper_d435_solution; shift ;;
  real-d435)
    solution=piper_real_d435_solution; shift
    [ -f images/realsense_driver.tar ] || { echo "Build the camera's driver first: tools/build_camera_image.sh" >&2; exit 1; } ;;
  real-arm|real-arm-power)
    solution=piper_real_read_only_solution
    [ "$1" = real-arm ] || solution=piper_real_solution
    shift
    for image in realsense_driver:tools/build_camera_image.sh actuator_chain_hwm:tools/build_arm_image.sh; do
      [ -f "images/${image%%:*}.tar" ] || { echo "Build images/${image%%:*}.tar first: ${image#*:}" >&2; exit 1; }
    done ;;
esac
if [ "$solution" = piper_real_solution ]; then
  echo "This turns the real arm's torque on. Hold the arm, away from its folded pose, with a hand at the power switch."
  echo "When the solution stops or is deployed again, torque goes off and the arm drops."
  read -r -p "Type yes to go on: " answer
  [ "$answer" = yes ] || { echo "Nothing was deployed."; exit 1; }
fi
bazel run //:$solution -- --address="$address" --operation_mode=sim "$@"
# A running simulator keeps the old model otherwise. Retried, because after the real arm there is none running yet.
if [[ "$solution" != piper_real_read_only_solution && "$solution" != piper_real_solution ]]; then
  for try in $(seq 30); do
    inctl world reset --address="$address" && break
    [ "$try" -lt 30 ] || { echo "Could not reset the simulator." >&2; exit 1; }
    sleep 2
  done
fi
# The bridge only announces what changed, so an RViz opened later would miss the rest. Restarted, it announces everything.
# Retried, because there is nothing to restart while a deploy with a new bridge config is still replacing it.
for try in $(seq 30); do
  inctl service state restart flowstate_ros_bridge --skip_confirmation --address="$address" && break
  [ "$try" -lt 30 ] || { echo "Could not restart the ROS bridge." >&2; exit 1; }
  sleep 2
done
# The reset restarts the simulated hardware under ICON, which then needs its fault cleared.
for _ in $(seq 60); do
  status=$(timeout 15 inctl icon status --address="$address" --instance_name=icon 2>&1 || true)
  case "$status" in
    *"Operational Status: ENABLED"*) echo "ICON is enabled."; exit 0 ;;
    *"Operational Status: FAULTED"*)
      # Clearing a fault turns torque back on, so with a real arm that is for a person to do.
      [ "$solution" != piper_real_solution ] || { echo "ICON is faulted:" >&2; echo "$status" >&2; exit 1; }
      timeout 40 inctl icon clear-faults --address="$address" --instance_name=icon || true ;;
  esac
  sleep 2
done
echo "ICON did not come up:" >&2
echo "$status" >&2
exit 1
