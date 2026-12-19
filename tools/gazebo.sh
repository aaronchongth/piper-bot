#!/usr/bin/env bash
# Gazebo's window on the running simulation. Needs the `gz` command (Gazebo) on this machine.
set -euo pipefail
meshes=/tmp/service_volumes/intrinsic/gzserver-meshes    # where the simulator's pod writes them
if [[ ! -e /mnt/gzserver-meshes ]]; then
  echo "Gazebo looks for the meshes in /mnt. Run this once, then try again:" >&2
  echo "  sudo ln -s $meshes /mnt/gzserver-meshes" >&2
  exit 1
fi
export KUBECONFIG="${KUBECONFIG:-$HOME/.kube/config}"
GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 -o jsonpath='{.status.podIP}')
export GZ_RELAY GZ_PARTITION=intrinsic_sim GZ_IP="${GZ_IP:-10.42.0.1}"    # 10.42.0.1: this host, on k3s's pod network
exec gz sim -g "$@"
