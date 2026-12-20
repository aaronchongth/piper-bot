#!/usr/bin/env bash
# Put things on the simulated table, in Gazebo only: the planner is not told, so it has to see them.
#
#   tools/things.sh put                  a plate, a cup and a box
#   tools/things.sh put hand cup         only these, of: plate cup box hand card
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

box() {     # x, y, z from the thing's middle, size
  shape "$1 $2 $3 0 0 ${5:-0}" "<box><size>$4</size></box>"
}

cylinder() {    # radius, length
  shape "0 0 0 0 0 0" "<cylinder><radius>$1</radius><length>$2</length></cylinder>"
}

shape() {   # pose, geometry
  n=$((n + 1))
  parts+="<collision name='c$n'><pose>$1</pose><geometry>$2</geometry></collision><visual name='v$n'><pose>$1</pose>"
  parts+="<geometry>$2</geometry><material><ambient>$colour 1</ambient><diffuse>$colour 1</diffuse></material></visual>"
}

put() {     # name, x, y, height (m), turn (rad); its shapes are in $parts. The table's top is at z -0.010.
  local z sdf
  z=$(awk "BEGIN {print -0.010 + $4 / 2}")
  sdf="<sdf version='1.9'><model name='$1'><static>true</static><pose>$2 $3 $z 0 0 $5</pose><link name='link'>$parts</link></model></sdf>"
  # Gazebo's answer sometimes gets lost although it did as told, so look before giving up.
  call create/blocking EntityFactory "sdf: \"$sdf\"" || there "$1" || { echo "Gazebo did not take $1." >&2; exit 1; }
}

make() {    # name
  parts="" n=0
  case "$1" in
    plate) colour="0.9 0.9 0.85"; cylinder 0.09 0.020; put plate 0.32 -0.20 0.020 0 ;;
    cup) colour="0.8 0.2 0.2"; cylinder 0.035 0.110; put cup 0.24 0.00 0.110 0 ;;
    box) colour="0.7 0.5 0.3"; box 0 0 0 "0.08 0.06 0.150"; put box 0.40 0.18 0.150 0 ;;
    card) colour="0.2 0.3 0.8"; box 0 0 0 "0.09 0.06 0.001"; put card 0.22 0.17 0.001 0 ;;     # too flat for the depth
    hand)   # flat on the table, palm up, reaching in from the front
      colour="0.85 0.62 0.5"
      box 0 0 0 "0.09 0.085 0.025"
      for y in -0.033 -0.011 0.011 0.033; do box -0.080 $y -0.004 "0.07 0.017 0.016"; done
      box -0.010 0.062 -0.004 "0.06 0.018 0.016" 0.6
      box 0.095 0 0 "0.10 0.06 0.025"
      put hand 0.30 0.02 0.025 0 ;;
    *) echo "No such thing: $1" >&2; exit 2 ;;
  esac
}

remove() {
  for name in plate cup box hand card; do call remove/blocking Entity "name: \"$name\" type: MODEL" || true; done
}

case "${1:-}" in
  put)
    shift
    [ $# -gt 0 ] || set -- plate cup box
    remove
    for name in "$@"; do make "$name"; done
    ;;
  remove) remove ;;
  *) echo "usage: tools/things.sh put [plate|cup|box|hand|card ...] | remove" >&2; exit 2 ;;
esac
