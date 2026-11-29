#!/usr/bin/env bash
# braking_system konténer indítása és kezelése.
#   ./docker/aeb.sh [parancs]      (parancs nélkül: start)
set -euo pipefail

COMPOSE_FILE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/compose.yaml"

# A konténer a scriptet futtató userrel indul (lásd compose.yaml).
AEB_UID="$(id -u)"
AEB_GID="$(id -g)"
export AEB_UID AEB_GID

dc() { docker compose -f "$COMPOSE_FILE" "$@"; }

# A Ctrl+C csak a log nézéséből lép ki, a konténer fut tovább.
logs() { dc logs --follow --tail=200; }

case "${1:-start}" in
    start)   dc up --detach; logs ;;
    restart) dc up --detach --force-recreate; logs ;;
    stop)    dc down ;;
    logs)    logs ;;
    status)  dc ps --all ;;
    shell)   dc exec aeb /ros_entrypoint.sh bash -c \
                 'source /workspace/ros2_ws/install/setup.bash && exec bash' ;;
    update)  dc pull; dc up --detach; logs ;;
    *)
        echo "Használat: $0 {start|restart|stop|logs|status|shell|update}" >&2
        exit 1
        ;;
esac
