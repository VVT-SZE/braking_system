#!/usr/bin/env bash
# nincs "set -u": a ROS setup.bash nem definiált változókat is olvas
set -eo pipefail

source /opt/ros/humble/setup.bash

cd /workspace/ros2_ws
# A 3 külső message-repo (crp_msgs, autoware_msgs, tier4_autoware_msgs)
# már lefordítva van image-buildkor (lásd Dockerfile) - ez itt csak a
# braking_system-et (bind-mountolva, élőben szerkeszthető a host-on)
# fordítja hozzá, colcon incrementálisan.
# az apt-listák törölve vannak az image-ben, a rosdep adatbázis pedig
# userenként külön van - mindkettőt frissíteni kell
sudo apt-get update
rosdep update
rosdep install --from-paths src --ignore-src -y --rosdistro humble
colcon build --symlink-install
echo "Build kész. Futtatás: source install/setup.bash && ./src/braking_system/start.sh"
