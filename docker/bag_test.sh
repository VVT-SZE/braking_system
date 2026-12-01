#!/usr/bin/env bash
# A KONTÉNERBEN fut (lásd compose.bag.yaml): Foxglove bridge + AEB + bag.
# Nincs "set -u": a ROS setup.bash nem definiált változókat is olvas.
set -eo pipefail

source /opt/ros/humble/setup.bash
source /workspace/ros2_ws/install/setup.bash

# Régebbi image-ben ezek a csomagok még nincsenek benne.
if ! ros2 pkg prefix foxglove_bridge >/dev/null 2>&1 \
    || ! ros2 pkg prefix rosbag2_storage_mcap >/dev/null 2>&1; then
    echo "[bag teszt] hiányzó kiegészítők telepítése (régebbi image)..."
    # az alap Ubuntu szerverek időnként nem érhetők el, lásd a Dockerfile-t
    sudo sed -i -E 's#http://(archive|security)\.ubuntu\.com/ubuntu/?#http://azure.archive.ubuntu.com/ubuntu/#g' \
        /etc/apt/sources.list
    sudo apt-get update -qq
    sudo apt-get install -y -qq --no-install-recommends \
        ros-humble-foxglove-bridge ros-humble-rosbag2-storage-mcap >/dev/null
fi

# min/max_qos_depth: alapból a bridge 1-es mélységgel iratkozik fel, így a
# /tf_static több üzenetéből csak az utolsó jut el a Foxglove-hoz, és ott
# "Missing transform" hiba lesz.
ros2 run foxglove_bridge foxglove_bridge --ros-args \
    -p min_qos_depth:=100 -p max_qos_depth:=100 >/tmp/foxglove.log 2>&1 &
/workspace/ros2_ws/src/braking_system/start.sh \
    "safety_distance:=${SAFETY_DISTANCE:-10.0}" &

storage=()
if [[ "$BAG_NAME" == *.mcap ]]; then storage=(-s mcap); fi

echo "[bag teszt] Foxglove: ws://localhost:${FOXGLOVE_PORT:-8765}   (leállítás: Ctrl+C)"

# Csak a bemeneteket játssza le: a felvételben lévő régi kimenetek (pl.
# /plan/strategy) különben ütköznének a most futó node-okéval.
exec ros2 bag play "${storage[@]}" "/bags/$BAG_NAME" \
    --qos-profile-overrides-path /aeb_docker/tf_static_qos.yaml \
    --topics /luminar_pcl /tf_static /novatel/oem7/odom \
    --rate "${BAG_RATE:-0.3}" --loop
