#!/bin/bash
# Gazebo Harmonic counterpart of runSimNoeticMulti.sh: starts the multi-drone PX4
# simulation in the px4-harmonic-sim Docker image. Same flags, same ports, same
# positions file. Normally reached through `runSimNoeticMulti.sh --sim=harmonic`.
#
# Harmonic is the experimental backend; Classic stays the default until it is proven.
# Worlds: empty, cylinders, static_cars, urban, aqaba, aqaba_small. Not ported: citysim and real-area maps
# (see docs/superpowers/plans/2026-11-12-gazebo-harmonic-backend.md).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=docker_sudo.sh
source "${SCRIPT_DIR}/docker_sudo.sh"

CONTAINER_NAME="px4-harmonic-sim"
CLASSIC_CONTAINER_NAME="px4-noetic-sim-ros"
YOLO_PID=""
IMAGE="${CATSWARM_HARMONIC_IMAGE:-px4-harmonic-sim:latest}"

cleanup_on_exit() {
    echo ""
    echo "Cleaning up..."
    echo "Removing container..."
    catswarm_docker rm -f "${CONTAINER_NAME}" 2>/dev/null || true
    # Both backends bind the same MAVLink ports, so never leave the other one running.
    catswarm_docker rm -f "${CLASSIC_CONTAINER_NAME}" 2>/dev/null || true
    xhost -local:docker 2>/dev/null || true
    # PX4 and Gazebo belong to the container; only YOLO runs on the host.
    if [ -n "$YOLO_PID" ]; then
        kill "$YOLO_PID" 2>/dev/null || true
        wait "$YOLO_PID" 2>/dev/null || true
        YOLO_PID=""
    fi
}

NUM_DRONES=1
POSITIONS_FILE="${SCRIPT_DIR}/multidrone/positions.txt"
WORLD=empty
CYLINDER_RADIUS=10
VIO_CAM=1
VIO_PITCH=-90

while [[ $# -gt 0 ]]; do
    case "$1" in
        --help|-h)
            echo "Usage: $0 [OPTIONS]"
            echo ""
            echo "Start the PX4 multi-drone simulation on Gazebo Harmonic (Docker)."
            echo ""
            echo "Options:"
            echo "  --help, -h               Show this help message and exit"
            echo "  --kill                   Remove the simulation containers"
            echo "  --num=N, --num N         Number of drones to spawn (default: 1)"
            echo "  --file=PATH, --file PATH Path to positions file (default: multidrone/positions.txt)"
            echo "  --world=NAME, --world NAME  empty | cylinders | static_cars | urban | aqaba | aqaba_small (default: empty)"
            echo "  --cylinder-radius=R, --cylinder-radius R  Cylinders disk radius meters (default: 10)"
            echo "  --vio-cam=0|1, --vio-cam 0|1  VIO camera + vio_cam_tcp_gz (default: 1)"
            echo "  --vio-pitch=DEG, --vio-pitch DEG  FRD camera pitch degrees [-90, 0] baked into the model (default: -90)"
            echo "  Env CATSWARM_YOLO_DET=0|1     Open the Drone 1 camera window with YOLO boxes; only drone 1 gets a camera (default: 1)"
            echo "  Env CATSWARM_YOLO_WEIGHTS     Default: multidrone/weights/aqaba_yolo11s.pt if built (yolo_train/), else visdrone_yolo11s.pt"
            echo "  Env CATSWARM_YOLO_DEVICE=auto|cpu|cuda:0; CATSWARM_YOLO_HZ=10 (detection cap)"
            echo "  GPU runtime: bash multidrone/setup_yolo_gpu.sh (does not change flight/RL Python)"
            echo "  Env CATSWARM_GZ_SHADOWS=0|1   Gazebo shadows (default: 1; 0 keeps real time on a laptop GPU)"
            echo "  Env CATSWARM_GZ_SENSOR_HZ=N   Lidar/optical-flow render rate; lower on a weak GPU (default: 20)"
            echo "  Env CATSWARM_SIM_GPU=auto|on|off  NVIDIA GPU for Gazebo in Docker (default: auto)"
            echo "  Env CATSWARM_HARMONIC_IMAGE   Image to run (default: px4-harmonic-sim:latest)"
            echo "  Env HEADLESS=1                Run gz sim without the GUI"
            echo ""
            exit 0
            ;;
        --kill) echo "Kill command received."; cleanup_on_exit; exit 0 ;;
        --num=*) NUM_DRONES="${1#*=}"; shift ;;
        --num) NUM_DRONES="$2"; shift 2 ;;
        --file=*) POSITIONS_FILE="${1#*=}"; shift ;;
        --file) POSITIONS_FILE="$2"; shift 2 ;;
        --world=*) WORLD="${1#*=}"; shift ;;
        --world) WORLD="$2"; shift 2 ;;
        --cylinder-radius=*) CYLINDER_RADIUS="${1#*=}"; shift ;;
        --cylinder-radius) CYLINDER_RADIUS="$2"; shift 2 ;;
        --vio-cam=*) VIO_CAM="${1#*=}"; shift ;;
        --vio-cam) VIO_CAM="$2"; shift 2 ;;
        --vio-pitch=*) VIO_PITCH="${1#*=}"; shift ;;
        --vio-pitch) VIO_PITCH="$2"; shift 2 ;;
        [0-9]*) NUM_DRONES="$1"; shift ;;
        *) echo "Unknown option: $1"; echo "Use --help for usage information."; exit 1 ;;
    esac
done

case "$WORLD" in
    empty|cylinders|static_cars|urban|aqaba|aqaba_small) ;;
    *)
        echo "[catswarm-sim] ERROR: world '${WORLD}' is not ported to Gazebo Harmonic yet (empty, cylinders, static_cars, urban, aqaba, aqaba_small). Use --sim=classic." >&2
        exit 1
        ;;
esac

WORLD_ENV=()
if [ "$WORLD" = "aqaba" ] || [ "$WORLD" = "aqaba_small" ]; then
    AQABA_HOME=$(python3 "${SCRIPT_DIR}/multidrone/harmonic/aqaba_layout.py" \
        --scene "${SCRIPT_DIR}/multidrone/harmonic/worlds/${WORLD}_scene.json" \
        --positions "$POSITIONS_FILE" --num "$NUM_DRONES" --home) || exit 2
    read -r AQABA_LAT AQABA_LON AQABA_ALT <<< "$AQABA_HOME"
    WORLD_ENV=(--env="PX4_HOME_LAT=$AQABA_LAT" --env="PX4_HOME_LON=$AQABA_LON" --env="PX4_HOME_ALT=$AQABA_ALT")
fi

catswarm_docker_init
if ! catswarm_docker info >/dev/null 2>&1; then
    echo "[catswarm-sim] ERROR: Docker is not accessible. Check the Docker service and your docker group membership." >&2
    exit 1
fi
if ! catswarm_docker image inspect "${IMAGE}" >/dev/null 2>&1; then
    echo "[catswarm-sim] ERROR: Harmonic simulator image ${IMAGE} is not installed. Build it once with: ${SCRIPT_DIR}/multidrone/harmonic/build_image.sh" >&2
    exit 1
fi

trap cleanup_on_exit EXIT INT TERM
cleanup_on_exit

xhost +local:docker 2>/dev/null || true
if [ -z "$DISPLAY" ]; then
    echo "Warning: DISPLAY environment variable is not set"
    export DISPLAY=:0
fi
if [ -z "$XAUTHORITY" ] && [ -f "$HOME/.Xauthority" ]; then
    export XAUTHORITY="$HOME/.Xauthority"
fi
XAUTH_FILE="${XAUTHORITY:-$HOME/.Xauthority}"

PX4_DIR=/home/valentin/PX4-Autopilot
CONTAINER_POSITIONS_PATH="/tmp/positions.txt"
DOCKER_VOLUMES=(
    --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw"
    --volume="${POSITIONS_FILE}:${CONTAINER_POSITIONS_PATH}:ro"
    --volume="${SCRIPT_DIR}/multidrone:/catswarm/multidrone:ro"
)
# Airframe .post files (CatSwarm params), one per supported model.
for post in "${SCRIPT_DIR}"/multidrone/harmonic/airframes/*.post; do
    [ -f "$post" ] || continue
    DOCKER_VOLUMES+=(--volume="${post}:${PX4_DIR}/build/px4_sitl_default/etc/init.d-posix/airframes/$(basename "$post"):ro")
done
[ -f "$XAUTH_FILE" ] && DOCKER_VOLUMES+=(--volume="${XAUTH_FILE}:${XAUTH_FILE}:ro")

# shellcheck source=multidrone/docker_sim_gpu_args.sh
source "${SCRIPT_DIR}/multidrone/docker_sim_gpu_args.sh"
catswarm_append_docker_gpu

if [ "${CATSWARM_YOLO_DET:-1}" = "1" ]; then
    _default_yolo_weights="$(
        python3 -c "import sys; sys.path.insert(0, '${SCRIPT_DIR}/multidrone'); from yolo_config import DEFAULT_YOLO_WEIGHTS; print(DEFAULT_YOLO_WEIGHTS)"
    )"
    export CATSWARM_YOLO_WEIGHTS="${CATSWARM_YOLO_WEIGHTS:-${_default_yolo_weights}}"
    echo "Starting drone 1 camera + YOLO. Weights: ${CATSWARM_YOLO_WEIGHTS}"
    echo "  Log: /tmp/yolo_det_bridge.log"
    # System python3 has no cv2/ultralytics; use the project venv like the Classic launcher.
    bash "${SCRIPT_DIR}/multidrone/run_yolo.sh" \
        > /tmp/yolo_det_bridge.log 2>&1 &
    YOLO_PID=$!
fi

# gz-transport pinned to loopback for the same reason as GAZEBO_IP in Classic:
# multicast on a host without a route stalls the simulator link.
catswarm_docker run -it --net=host \
           --cap-drop=all \
           --privileged \
           "${CATSWARM_DOCKER_GPU_RUN_ARGS[@]}" \
           "${CATSWARM_DOCKER_GPU_ENV[@]}" \
           --env="DISPLAY=$DISPLAY" \
           --env="QT_X11_NO_MITSHM=1" \
           --env="XDG_RUNTIME_DIR=/tmp/runtime-root" \
           --env="GZ_IP=127.0.0.1" \
           --env="HEADLESS=${HEADLESS:-}" \
           --env="CATSWARM_WORLD=${WORLD}" \
           --env="CATSWARM_VIO_CAM=${VIO_CAM}" \
           --env="CATSWARM_YOLO_DET=${CATSWARM_YOLO_DET:-1}" \
           --env="CATSWARM_GZ_SHADOWS=${CATSWARM_GZ_SHADOWS:-1}" \
           --env="CATSWARM_GZ_SENSOR_HZ=${CATSWARM_GZ_SENSOR_HZ:-20}" \
           --env="CATSWARM_COLLISION_FEEDBACK=${CATSWARM_COLLISION_FEEDBACK:-0}" \
           --env="CATSWARM_VIO_PITCH=${VIO_PITCH}" \
           --env="CATSWARM_CYLINDER_RADIUS=${CYLINDER_RADIUS}" \
           --env="XAUTHORITY=${XAUTH_FILE}" \
           "${WORLD_ENV[@]}" \
           "${DOCKER_VOLUMES[@]}" \
           --name="${CONTAINER_NAME}" \
           "${IMAGE}" \
           /bin/bash -c "mkdir -p /tmp/runtime-root && chmod 700 /tmp/runtime-root && /catswarm/multidrone/harmonic/sitl_multiple_run_gz.sh -p ${CONTAINER_POSITIONS_PATH} -n ${NUM_DRONES} -w ${WORLD}"
