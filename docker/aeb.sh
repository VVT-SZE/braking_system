#!/usr/bin/env bash
# braking_system konténer indítása és kezelése.
#   ./docker/aeb.sh [parancs]      (parancs nélkül: start)
#
#   start | restart | stop | logs | status | shell | update
#   check     eljut-e a LiDAR és a TF a konténerhez
#
#   Foxglove bridge NINCS a konténerben. A dobozok (/perception/markers)
#   ROS topicként publikálódnak, a megjelenítéshez az autó saját bridge-ét
#   használjátok.
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# A konténer a scriptet futtató userrel indul (lásd compose.yaml).
AEB_UID="$(id -u)"
AEB_GID="$(id -g)"
export AEB_UID AEB_GID

dc() { docker compose -f "$DIR/compose.yaml" "$@"; }

# A Ctrl+C csak a log nézéséből lép ki, a konténer fut tovább.
logs() { dc logs --follow --tail=200; }

# --remove-orphans: a korábbi, már nem létező service-ek konténereit is törli
case "${1:-start}" in
    start)   dc up --detach --remove-orphans; logs ;;
    restart) dc up --detach --force-recreate --remove-orphans; logs ;;
    stop)    dc down --remove-orphans ;;
    logs)    logs ;;
    status)  dc ps --all ;;
    shell)   dc exec aeb /ros_entrypoint.sh bash -c \
                 'source /workspace/ros2_ws/install/setup.bash && exec bash' ;;
    update)  dc pull; dc up --detach --remove-orphans; logs ;;
    check)   dc exec -T aeb /ros_entrypoint.sh bash -c '
                 source /workspace/ros2_ws/install/setup.bash
                 echo "== node-ok"
                 ros2 node list --no-daemon --spin-time 5
                 echo "== /luminar_pcl"
                 ros2 topic info /luminar_pcl
                 echo "== /luminar_pcl frekvencia (8 mp)"
                 timeout -s INT 8 ros2 topic hz /luminar_pcl
                 echo "== /tf_static keretek (5 mp)"
                 timeout 5 ros2 topic echo --qos-durability transient_local \
                     --qos-reliability reliable /tf_static | grep frame_id | sort -u
                 true' ;;
    *)
        echo "Használat: $0 {start|restart|stop|logs|status|shell|update|check}" >&2
        exit 1
        ;;
esac
