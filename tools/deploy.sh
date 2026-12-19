#!/usr/bin/env bash
# Build and deploy the simulation, load the new model into Gazebo and RViz's bridge, and wait until ICON is enabled.
set -euo pipefail
cd "$(dirname "$0")/.."
address="${ADDRESS:-localhost:17080}"
bazel run //:piper_solution -- --address="$address" --operation_mode=sim "$@"
inctl world reset --address="$address"    # a running simulator keeps the old model otherwise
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
    *"Operational Status: FAULTED"*) timeout 40 inctl icon clear-faults --address="$address" --instance_name=icon || true ;;
  esac
  sleep 2
done
echo "ICON did not come up:" >&2
echo "$status" >&2
exit 1
