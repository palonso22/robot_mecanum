#!/usr/bin/env bash
#
# robot_mecanum simulation container helper (Docker)
#
# Usage:
#    dockerfiles/container.sh start         create + start the container
#    dockerfiles/container.sh enter         open a new shell inside the container
#    dockerfiles/container.sh deps          install repository dependencies with rosdep
#    dockerfiles/container.sh build         install dependencies and compile the workspace
#    dockerfiles/container.sh sim           launch Gazebo + RViz simulation
#    dockerfiles/container.sh sim-headless  launch headless simulation
#    dockerfiles/container.sh teleop        launch keyboard teleoperation
#    dockerfiles/container.sh stop          stop the container
#    dockerfiles/container.sh clean         stop and remove the container
#    dockerfiles/container.sh doctor        diagnose display / GPU setup
#
# Adapted from challenge_jar_2026/yahboom_rosmaster/dockerfiles/container.sh:
#  - This repo is the colcon workspace and is mounted at /home/alumno/robot_mecanum, so
#    the container always sees the checked-out branch (no copying, one build).
#  - The container is robot_mecanum_sim, separate from the old yahboom_rosmaster_sim.
#  - The image defaults to yahboom_rosmaster:<user>-deps when it exists (dependencies
#    already installed), else yahboom_rosmaster:<user>, built from the Dockerfile.
#  - X11: the host cookie is written into the container on every command instead of a
#    bind-mounted directory, which Docker recreated as root after a reboot (needing sudo).
#
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HOST_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"

ENGINE="docker"
if [ -z "${IMAGE:-}" ]; then
    if docker image inspect "yahboom_rosmaster:$(id -un)-deps" >/dev/null 2>&1; then
        IMAGE="yahboom_rosmaster:$(id -un)-deps"
    else
        IMAGE="yahboom_rosmaster:$(id -un)"
    fi
fi
CONTAINER_NAME="${CONTAINER_NAME:-robot_mecanum_sim}"
OLD_CONTAINER="yahboom_rosmaster_sim"
CONTAINER_USER="alumno"
CONT_WS="/home/${CONTAINER_USER}/robot_mecanum"
CONT_XAUTH="/tmp/.xauth_host"

die() {
    echo "Error: $*" >&2
    exit 1
}

info() {
    echo ">> $*"
}

container_state() {
    local state
    # inspect prints an empty line for a missing container before failing.
    state="$($ENGINE inspect -f '{{.State.Status}}' "${1:-$CONTAINER_NAME}" 2>/dev/null)" || state=""
    echo "${state:-missing}"
}

require_running() {
    [ "$(container_state)" = "running" ] || die "Container is not running. Run: $0 start"
}

build_image() {
    info "Building image '$IMAGE'..."
    info "Container user '${CONTAINER_USER}' will match host UID $(id -u), GID $(id -g)."
    $ENGINE build \
        --build-arg USER_UID="$(id -u)" \
        --build-arg USER_GID="$(id -g)" \
        -t "$IMAGE" \
        -f "${SCRIPT_DIR}/Dockerfile" \
        "${SCRIPT_DIR}"
    info "Image built successfully."
}

ensure_image() {
    $ENGINE image inspect "$IMAGE" >/dev/null 2>&1 && return 0
    info "Image '$IMAGE' not found locally."
    build_image
}

has_nvidia_gpu() {
    command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L >/dev/null 2>&1
}

nvidia_runtime_available() {
    $ENGINE info --format '{{json .Runtimes}}' 2>/dev/null | grep -q '"nvidia"'
}

# Copy the host's X11 cookie into the container. The family is rewritten to "any host"
# (ffff) because the container shares the host network but has another hostname.
refresh_xauth() {
    [ -n "${DISPLAY:-}" ] || return 1
    command -v xauth >/dev/null 2>&1 || return 1
    [ "$(container_state)" = "running" ] || return 1
    xauth nlist "$DISPLAY" 2>/dev/null |
        sed -e 's/^..../ffff/' |
        $ENGINE exec -i -u "$CONTAINER_USER" "$CONTAINER_NAME" sh -c \
            "rm -f ${CONT_XAUTH}.tmp && xauth -q -f ${CONT_XAUTH}.tmp nmerge - 2>/dev/null; \
             test -s ${CONT_XAUTH}.tmp && mv -f ${CONT_XAUTH}.tmp ${CONT_XAUTH}"
}

get_display_args() {
    local -n out_args="$1"
    out_args=()
    if [ -n "${DISPLAY:-}" ]; then
        out_args+=(-e "DISPLAY=$DISPLAY")
        if refresh_xauth; then
            out_args+=(-e "XAUTHORITY=${CONT_XAUTH}")
        fi
    fi
}

install_dependencies() {
    require_running
    info "Installing workspace dependencies with rosdep..."
    exec_in_container bash -c \
        "source /opt/ros/humble/setup.bash && \
         if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then \
           sudo rosdep init; \
         fi && \
         sudo apt-get update && \
         rosdep update && \
         rosdep install --from-paths src --ignore-src -r -y --rosdistro humble"
}

# Make interactive shells source this workspace (the image's .bashrc points at the old
# rosmaster_ws, which is not mounted here).
setup_bashrc() {
    $ENGINE exec -u "$CONTAINER_USER" "$CONTAINER_NAME" bash -c \
        "grep -q '${CONT_WS}/install/setup.bash' ~/.bashrc || \
         echo 'if [ -f ${CONT_WS}/install/setup.bash ]; then source ${CONT_WS}/install/setup.bash; fi' \
         >> ~/.bashrc"
}

start_container() {
    ensure_image
    local state
    state="$(container_state)"

    if [ "$state" = "running" ]; then
        info "Container '$CONTAINER_NAME' is already running."
        return 0
    fi
    # Both containers use the host network and the same ROS domain: two simulators or two
    # judges at once step on each other.
    if [ "$CONTAINER_NAME" != "$OLD_CONTAINER" ] &&
        [ "$(container_state "$OLD_CONTAINER")" = "running" ]; then
        die "'$OLD_CONTAINER' (old challenge_jar_2026 container) is running on the host" \
            "network. Stop it first: docker stop $OLD_CONTAINER"
    fi
    if [ "$state" = "exited" ] || [ "$state" = "created" ]; then
        info "Restarting existing container '$CONTAINER_NAME'..."
        $ENGINE start "$CONTAINER_NAME" >/dev/null
        return 0
    fi

    info "Starting new container '$CONTAINER_NAME' from image '$IMAGE'..."
    local run_args=(
        -d
        --name "$CONTAINER_NAME"
        --net=host
        --ipc=host
        -w "$CONT_WS"
        -v "${HOST_WS}:${CONT_WS}:rw"
    )

    if [ -d /tmp/.X11-unix ]; then
        run_args+=(-v "/tmp/.X11-unix:/tmp/.X11-unix:rw")
    fi

    if [ -d /dev/dri ]; then
        run_args+=(--device=/dev/dri)
        while IFS= read -r device_gid; do
            run_args+=(--group-add "$device_gid")
        done < <(find /dev/dri -maxdepth 1 -type c -printf '%G\n' | sort -u)
    fi

    if has_nvidia_gpu && nvidia_runtime_available; then
        run_args+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display)
    elif [ ! -d /dev/dri ]; then
        run_args+=(-e LIBGL_ALWAYS_SOFTWARE=1)
    fi

    if [ -n "${DISPLAY:-}" ]; then
        run_args+=(-e "DISPLAY=$DISPLAY" -e "XAUTHORITY=${CONT_XAUTH}")
    fi

    $ENGINE run "${run_args[@]}" "$IMAGE" sleep infinity >/dev/null
    setup_bashrc
    info "Container started. Workspace mounted at: $CONT_WS"
}

exec_in_container() {
    require_running
    local tty_args=(-i)
    if [ -t 0 ] && [ -t 1 ]; then
        tty_args+=(-t)
    fi
    local disp_args=()
    get_display_args disp_args
    $ENGINE exec "${tty_args[@]}" -u "$CONTAINER_USER" -w "$CONT_WS" \
        "${disp_args[@]}" "$CONTAINER_NAME" "$@"
}

cmd="${1:-}"
if ! command -v "$ENGINE" >/dev/null 2>&1; then
    case "$cmd" in
        ""|-h|--help|help|doctor) ;;
        *) die "$ENGINE is not installed." ;;
    esac
fi

case "$cmd" in
    start)
        start_container
        ;;
    enter|shell)
        require_running
        exec_in_container bash
        ;;
    deps)
        install_dependencies
        ;;
    build)
        install_dependencies
        info "Building workspace in container..."
        exec_in_container bash -c "source /opt/ros/humble/setup.bash && colcon build --symlink-install"
        ;;
    sim)
        require_running
        info "Launching simulation..."
        exec_in_container bash -c "source /opt/ros/humble/setup.bash && [ -f install/setup.bash ] && source install/setup.bash; ros2 launch yahboom_rosmaster_bringup rosmaster_x3_sim.launch.py"
        ;;
    sim-headless)
        require_running
        info "Launching headless simulation..."
        exec_in_container bash -c "source /opt/ros/humble/setup.bash && [ -f install/setup.bash ] && source install/setup.bash; ros2 launch yahboom_rosmaster_bringup rosmaster_x3_sim.launch.py gui:=false headless:=true rviz:=false"
        ;;
    teleop)
        require_running
        exec_in_container bash -c "source /opt/ros/humble/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard"
        ;;
    stop)
        info "Stopping container '$CONTAINER_NAME'..."
        $ENGINE stop "$CONTAINER_NAME" 2>/dev/null || true
        info "Stopped."
        ;;
    clean)
        info "Cleaning container '$CONTAINER_NAME'..."
        $ENGINE rm -f "$CONTAINER_NAME" 2>/dev/null || true
        info "Cleaned."
        ;;
    doctor)
        info "=== Simulator Container Doctor ==="
        echo "Docker: $(command -v docker || echo 'not installed')"
        echo "Image: $IMAGE"
        echo "Container: $CONTAINER_NAME ($(container_state))"
        echo "Old container $OLD_CONTAINER: $(container_state "$OLD_CONTAINER")"
        echo "Workspace: $HOST_WS -> $CONT_WS"
        echo "DISPLAY: ${DISPLAY:-unset}"
        echo "Host xauth: $(command -v xauth >/dev/null 2>&1 && echo 'available' || echo 'missing (install xauth for GUI forwarding)')"
        echo "NVIDIA GPU: $(has_nvidia_gpu && echo 'detected' || echo 'none')"
        echo "NVIDIA Docker Runtime: $(nvidia_runtime_available && echo 'available' || echo 'unavailable')"
        if [ "$(container_state)" = "running" ] && [ -n "${DISPLAY:-}" ]; then
            disp_args=()
            get_display_args disp_args
            if $ENGINE exec -u "$CONTAINER_USER" "${disp_args[@]}" "$CONTAINER_NAME" \
                xdpyinfo >/dev/null 2>&1; then
                echo "Container X11: reachable"
            else
                echo "Container X11: unavailable"
            fi
        fi
        ;;
    ""|-h|--help|help)
        echo "Usage: $0 {start|enter|deps|build|sim|sim-headless|teleop|stop|clean|doctor}"
        ;;
    *)
        die "Unknown command: $cmd"
        ;;
esac
