#!/usr/bin/env bash
# Put a plate, a cup and a box on the simulated table, in Gazebo only: the planner is not told, so it has to see them.
#
#   tools/things.sh put
#   tools/things.sh remove
set -euo pipefail
export KUBECONFIG="${KUBECONFIG:-$HOME/.kube/config}"
GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 -o jsonpath='{.status.podIP}')
export GZ_RELAY GZ_PARTITION=intrinsic_sim GZ_IP="${GZ_IP:-10.42.0.1}"    # as in tools/gazebo.sh

call() {    # service, request type, request
  local answer
  answer=$(gz service -s "/world/default/$1" --reqtype "gz.msgs.$2" --reptype gz.msgs.Boolean --timeout 5000 --req "$3" 2>&1)
  [[ "$answer" == *"data: true"* ]]
}

there() {   # name
  timeout 5 gz topic -e -n 1 -t /world/default/pose/info | grep -q "name: \"$1\""
}

put() {     # name, x, y, height (m), shape, colour; the table's top is at z -0.010
  local z sdf
  z=$(awk "BEGIN {print -0.010 + $4 / 2}")
  sdf="<sdf version='1.9'><model name='$1'><static>true</static><pose>$2 $3 $z 0 0 0</pose><link name='link'>"
  sdf+="<collision name='c'><geometry>$5</geometry></collision><visual name='v'><geometry>$5</geometry>"
  sdf+="<material><ambient>$6 1</ambient><diffuse>$6 1</diffuse></material></visual></link></model></sdf>"
  # Gazebo's answer sometimes gets lost although it did as told, so look before giving up.
  call create/blocking EntityFactory "sdf: \"$sdf\"" || there "$1" || { echo "Gazebo did not take $1." >&2; exit 1; }
}

remove() {
  for name in plate cup box; do call remove/blocking Entity "name: \"$name\" type: MODEL" || true; done
}

case "${1:-}" in
  put)
    remove
    put plate 0.32 -0.20 0.020 "<cylinder><radius>0.09</radius><length>0.020</length></cylinder>" "0.9 0.9 0.85"
    put cup 0.24 0.00 0.110 "<cylinder><radius>0.035</radius><length>0.110</length></cylinder>" "0.8 0.2 0.2"
    put box 0.40 0.18 0.150 "<box><size>0.08 0.06 0.150</size></box>" "0.7 0.5 0.3"
    ;;
  remove) remove ;;
  *) echo "usage: tools/things.sh put|remove" >&2; exit 2 ;;
esac
