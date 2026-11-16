#!/usr/bin/env bash
#
# Opens one gnome-terminal window with a tab per process (bash, Sim, Teleop
# and, optionally, a workshop node), all inside the Docker container.
#
# Usage: iniciar.sh [-w WORLD] [-s semana04] [-b]
#    -w WORLD     Gazebo world (default: laberinto_simple_victimas)
#    -s semana04  also open a tab that builds and runs the week 04 detector
#    -b           build the whole workspace before opening the tabs
#
# Run it from the desktop session (or an RDP one), not from plain SSH.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER_SH="$(cd "${SCRIPT_DIR}/../../.." && pwd)/dockerfiles/container.sh"

WORLD="laberinto_simple_victimas"
SEMANA=""
BUILD=0
while getopts "w:s:b" opt; do
    case "$opt" in
        w) WORLD="$OPTARG" ;;
        s) SEMANA="$OPTARG" ;;
        b) BUILD=1 ;;
        *) sed -n '2,13p' "${BASH_SOURCE[0]}"; exit 1 ;;
    esac
done

# Gazebo and RViz need a display; without DISPLAY jar_bringup silently starts
# only the headless server. On GNOME/Wayland the X server is Xwayland, which
# needs its own auth cookie.
if [ -z "${DISPLAY:-}" ]; then
    export DISPLAY=:0
    auth="$(ls /run/user/"$(id -u)"/.mutter-Xwaylandauth.* 2>/dev/null | head -1 || true)"
    [ -z "$auth" ] || export XAUTHORITY="$auth"
fi
command -v gnome-terminal >/dev/null || { echo "Error: gnome-terminal is not installed." >&2; exit 1; }

"$CONTAINER_SH" start
if [ "$BUILD" = 1 ]; then
    "$CONTAINER_SH" build
fi

# Each tab sources container.sh only for its exec_in_container helper (it
# forwards DISPLAY/XAUTHORITY into the container), then keeps a shell open so
# the tab survives Ctrl+C. The commands below must not contain double quotes.
tab_script() {
    echo "export DISPLAY='${DISPLAY}' XAUTHORITY='${XAUTHORITY:-}'; source '${CONTAINER_SH}' >/dev/null; exec_in_container bash -c \"source /opt/ros/humble/setup.bash; [ -f install/setup.bash ] && source install/setup.bash; $1; exec bash\""
}

tabs=(--tab --title=bash -- bash -c "$(tab_script 'true')")
tabs+=(--tab --title=Sim -- bash -c "$(tab_script "ros2 launch jar_bringup sim.launch.py world:=${WORLD} motion_profile:=ideal")")
tabs+=(--tab --title=Teleop -- bash -c "$(tab_script 'sleep 15; ros2 launch jar_bringup teleop.launch.py')")

if [ "$SEMANA" = "semana04" ]; then
    tabs+=(--tab --title=Semana04 -- bash -c "$(tab_script 'colcon build --symlink-install --packages-select deteccion_color && source install/setup.bash && sleep 15 && ros2 run deteccion_color detector')")
elif [ -n "$SEMANA" ]; then
    echo "Error: unknown option -s '$SEMANA' (only semana04 for now)." >&2
    exit 1
fi

gnome-terminal --window "${tabs[@]}"
