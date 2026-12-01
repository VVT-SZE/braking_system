#!/usr/bin/env bash
# braking_system konténer indítása és kezelése.
#   ./docker/aeb.sh [parancs]      (parancs nélkül: start)
#
#   Élő rendszer (autó):  start | restart | stop | logs | status | shell | update
#   check                 eljut-e a LiDAR és a TF az élő rendszerhez
#   bag <felvétel>        teszt felvételen (.mcap fájl vagy bag mappa)
#
#   Foxglove mindkét módban: ws://<a gép címe>:8765
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAG_CONTAINER=braking_system_bag

# A konténer a scriptet futtató userrel indul (lásd compose.yaml).
AEB_UID="$(id -u)"
AEB_GID="$(id -g)"
export AEB_UID AEB_GID

dc() { docker compose -f "$DIR/compose.yaml" "$@"; }

# A Ctrl+C csak a log nézéséből lép ki, a konténer fut tovább.
logs() { dc logs --follow --tail=200; }

stop_bag() { docker rm --force "$BAG_CONTAINER" >/dev/null 2>&1 || true; }

case "${1:-start}" in
    start)   stop_bag; dc up --detach; logs ;;
    restart) stop_bag; dc up --detach --force-recreate; logs ;;
    stop)    stop_bag; dc down ;;
    logs)    logs ;;
    status)  dc ps --all ;;
    shell)   dc exec aeb /ros_entrypoint.sh bash -c \
                 'source /workspace/ros2_ws/install/setup.bash && exec bash' ;;
    update)  stop_bag; dc pull; dc up --detach; logs ;;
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
    bag)
        if [ -z "${2:-}" ] || [ ! -e "$2" ]; then
            echo "Használat: $0 bag <felvétel.mcap vagy bag mappa>" >&2
            exit 1
        fi
        bag_path="$(realpath "$2")"
        stop_bag
        # az élő rendszer ne fusson mellette (port, GPU)
        [ -z "$(dc ps --all --quiet)" ] || dc down
        tty_options=()
        [ -t 0 ] || tty_options=(-T)
        BAG_DIR="$(dirname "$bag_path")" BAG_NAME="$(basename "$bag_path")" \
            docker compose -f "$DIR/compose.bag.yaml" run --rm --service-ports \
            --name "$BAG_CONTAINER" "${tty_options[@]}" aeb
        ;;
    *)
        echo "Használat: $0 {start|restart|stop|logs|status|shell|update|check|bag <felvétel>}" >&2
        exit 1
        ;;
esac
