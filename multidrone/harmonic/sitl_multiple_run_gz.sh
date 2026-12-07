#!/bin/bash
# Gazebo Harmonic counterpart of sitl_multiple_run.sh (Classic). Same CLI, same
# per-drone PX4 instances (px4 -i N), so ports and the flight stack are unchanged.
#
#   sitl_multiple_run_gz.sh -p positions.txt -n 4 -w empty
#
# Runs inside the px4-harmonic-sim image. CATSWARM_GZ_DRY_RUN=1 only prints the
# per-drone plan (used by the host tests; no PX4 or gz needed).

PX4_DIR="${PX4_DIR:-/home/valentin/PX4-Autopilot}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
build_path="${PX4_DIR}/build/px4_sitl_default"

cleanup() {
	local pid
	for pid in $(jobs -pr); do
		kill "$pid" 2>/dev/null || true
	done
}

if [ "$1" == "-h" ] || [ "$1" == "--help" ]; then
	echo "Usage: $0 [-n <num_vehicles>] [-m <vehicle_model>] [-w <world>] [-p <positions_file>]"
	echo "positions file: 'X Y [Z]' per drone (Z defaults to 0.83). Same file as the Classic launcher."
	exit 1
fi

NUM_VEHICLES_SET=false
while getopts n:m:w:p: option; do
	case "${option}" in
		n) NUM_VEHICLES=${OPTARG}; NUM_VEHICLES_SET=true ;;
		m) VEHICLE_MODEL=${OPTARG} ;;
		w) WORLD=${OPTARG} ;;
		p) POSITIONS_FILE=${OPTARG} ;;
	esac
done

num_vehicles=${NUM_VEHICLES:=3}
world=${WORLD:=empty}
vehicle_model=${VEHICLE_MODEL:=x250_flow}

# Harmonic worlds are PX4 SDF files unless CatSwarm ships a custom world under harmonic/worlds/.
gz_world="default"
case "$world" in
	empty|cylinders|static_cars) ;;
	urban) gz_world="urban_conflict" ;;
	*) gz_world="$world" ;;
esac
CATSWARM_GZ_WORLDS="${HERE}/worlds"

# x250_flow is the half-scale default; x500_flow remains available as a fallback.
# Both run on PX4's plain x500 airframe (4001, GPS on): the stock flow airframe 4021 starts the
# estimator with GPS disabled and a later .post cannot switch GNSS fusion on.
case "$vehicle_model" in
	x250_flow) autostart=4001; model_prefix=x250; default_spawn_z=0.13 ;;
	x500_flow) autostart=4001; model_prefix=x500; default_spawn_z=0.83 ;;
	*) echo "ERROR: unsupported Harmonic model '$vehicle_model' (x250_flow, x500_flow)"; exit 1 ;;
esac

declare -a positions_x positions_y positions_z
if [ -n "${POSITIONS_FILE}" ]; then
	if [ ! -f "${POSITIONS_FILE}" ]; then
		echo "ERROR: Positions file '${POSITIONS_FILE}' not found!"
		exit 1
	fi
	echo "Reading positions from ${POSITIONS_FILE}"
	line_num=0
	while IFS=$' \t' read -r x y z || [ -n "$x" ]; do
		# Match Python's line-ending normalization before counting Windows-format rows.
		x=${x%$'\r'} y=${y%$'\r'} z=${z%$'\r'}
		[[ -z "$x" || "$x" =~ ^# ]] && continue
		positions_x[$line_num]=$x
		positions_y[$line_num]=$y
		positions_z[$line_num]=${z:-$default_spawn_z}
		line_num=$((line_num + 1))
	done < "${POSITIONS_FILE}"
	# CitySim streets sit about 5 m above the origin; the pad file has no altitude.
	if [ "${CATSWARM_WORLD:-$world}" = "citysim" ]; then
		for i in "${!positions_z[@]}"; do positions_z[$i]=8; done
	fi
	echo "Loaded ${#positions_x[@]} positions from file"
	if [ "$NUM_VEHICLES_SET" = "false" ]; then
		num_vehicles=${#positions_x[@]}
		echo "Automatically setting number of vehicles to ${num_vehicles} based on positions file"
	fi
fi

if [ "$num_vehicles" -gt 255 ]; then
	echo "Tried spawning $num_vehicles vehicles. The maximum number of supported vehicles is 255"
	exit 1
fi

# Shadows are on unless CATSWARM_GZ_SHADOWS=0. Each render sensor redraws them, so a
# laptop GPU can drop below real time (aqaba_small GUI alone was about RTF 0.8).
shadows=on
[ "${CATSWARM_GZ_SHADOWS:-1}" = "0" ] && shadows=off

spawn_yaws=()
pose_for() { # instance index (0-based) -> "x,y,z,0,0,yaw"
	local i=$1
	if [ -n "${positions_x[$i]}" ]; then
		echo "${positions_x[$i]},${positions_y[$i]},${positions_z[$i]},0,0,${spawn_yaws[$i]:-0}"
	else
		echo "0,$((3 * (i + 1))),${default_spawn_z},0,0,${spawn_yaws[$i]:-0}"
	fi
}

scan_cars=1
case "$world" in aqaba|aqaba_small) scan_cars=0 ;; esac
if [ "$scan_cars" = 0 ]; then
	# Second line: per-drone yaw facing the world's air defenses (aqaba_small), else 0.
	home_values=$(python3 "${HERE}/aqaba_layout.py" --scene "${HERE}/worlds/${world}_scene.json" \
		--positions "${POSITIONS_FILE:-}" --num "$num_vehicles" --home --yaws) || exit 2
	{ read -r PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT; read -r -a spawn_yaws; } <<< "$home_values"
fi

if [ -n "${CATSWARM_GZ_DRY_RUN:-}" ]; then
	echo "world=${gz_world} model=${vehicle_model} autostart=${autostart} shadows=${shadows}"
	[ "$scan_cars" = 0 ] && echo "home=${PX4_HOME_LAT},${PX4_HOME_LON},${PX4_HOME_ALT} scan_cars=${scan_cars}"
	for ((n = 0; n < num_vehicles; n++)); do
		echo "px4 -i $((n + 1)) pose=$(pose_for "$n")"
	done
	exit 0
fi

trap cleanup SIGINT SIGTERM EXIT

# PX4's generated env: PX4_GZ_MODELS/WORLDS, plugin and resource paths.
# shellcheck disable=SC1091
. "${build_path}/rootfs/gz_env.sh"
# Host-supplied extra models (cars, real-area worlds); same mounts as Classic.
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH}:/catswarm/multidrone/gazebo_models:/catswarm/multidrone/vendor/gazebo_models:/catswarm/multidrone/harmonic/worlds/models:/catswarm/host_models"

# Same default home as the Classic empty world unless a host world supplied one.
export PX4_HOME_LAT="${PX4_HOME_LAT:-47.397742}"
export PX4_HOME_LON="${PX4_HOME_LON:-8.545594}"
export PX4_HOME_ALT="${PX4_HOME_ALT:-488.0}"

echo "Starting gazebo"
if [ -f "${CATSWARM_GZ_WORLDS}/${gz_world}.sdf" ]; then
	world_file="${CATSWARM_GZ_WORLDS}/${gz_world}.sdf"
else
	world_file="${PX4_GZ_WORLDS}/${gz_world}.sdf"
fi
if [ "$shadows" = "off" ]; then
	sed 's#<shadows>true#<shadows>false#; s#<cast_shadows>true#<cast_shadows>false#' "$world_file" >"/tmp/${gz_world}.noshadows.sdf"
	world_file="/tmp/${gz_world}.noshadows.sdf"
fi
python3 "${HERE}/collision_feedback.py" --prepare-world "$world_file" "/tmp/${gz_world}.collision.sdf" || exit 1
world_file="/tmp/${gz_world}.collision.sdf"
if [[ "${CATSWARM_COLLISION_FEEDBACK:-0}" == "1" ]]; then
	touch /tmp/catswarm_collision_feedback.enabled
else
	rm -f /tmp/catswarm_collision_feedback.enabled
fi
gz sim --verbose=1 -r -s "${world_file}" &

# gz_bridge needs the world to be up before the first px4 boots.
for _ in $(seq 1 120); do
	gz service -i --service "/world/${gz_world}/scene/info" 2>&1 | grep -q "Service providers" && break
	sleep 1
done
echo "Gazebo world ready"
python3 "${HERE}/collision_feedback.py" --world "${gz_world}" --num "${num_vehicles}" --model-prefix "${model_prefix}" \
	>/tmp/collision_feedback.log 2>&1 &

for ((n = 0; n < num_vehicles; n++)); do
	N=$((n + 1))
	pose="$(pose_for "$n")"
	IFS=, read -r px py pz _ _ pyaw <<<"$pose"
	read -r qz qw < <(awk -v y="$pyaw" 'BEGIN { printf "%.6f %.6f\n", sin(y / 2), cos(y / 2) }')
	sdf="/tmp/${model_prefix}_${N}.sdf"
	python3 "${HERE}/gen_model.py" "$N" "$sdf" "${model_prefix}" || exit 1
	echo "Spawning ${model_prefix}_${N} at ${px} ${py} ${pz} yaw ${pyaw}"
	# Spawn before PX4 boots so the sensors are already advertised (same reason as Classic).
	gz service -s "/world/${gz_world}/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean \
		--timeout 10000 --req "sdf_filename: \"${sdf}\", name: \"${model_prefix}_${N}\", pose: {position: {x: ${px}, y: ${py}, z: ${pz}}, orientation: {z: ${qz}, w: ${qw}}}" \
		| grep -q "data: true" || { echo "ERROR: could not spawn ${model_prefix}_${N}"; exit 1; }
	sleep 2
	wd="${build_path}/rootfs/${N}"
	mkdir -p "$wd"
	pushd "$wd" &>/dev/null || exit 1
	echo "starting instance $N in $(pwd)"
	PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="${gz_world}" PX4_GZ_MODEL_NAME="${model_prefix}_${N}" \
		PX4_SYS_AUTOSTART="${autostart}" PX4_SIM_MODEL="gz_x500" \
		"${build_path}/bin/px4" -i "$N" -d "${build_path}/etc" >out.log 2>err.log &
	popd &>/dev/null || exit 1
	sleep 2
done

# World content: same env gates and names as the Classic launcher.
SPAWN_GZ="${HERE}/spawn_gz.py"
if [ "${CATSWARM_SPAWN_SCAN_POLYGON:-0}" = "1" ]; then
	python3 "$SPAWN_GZ" polygon --world "${gz_world}" || echo "WARNING: training scan polygon was not spawned"
fi
if [ "${CATSWARM_WORLD:-$world}" = "cylinders" ]; then
	python3 "$SPAWN_GZ" cylinders --world "${gz_world}" --positions "${POSITIONS_FILE}" \
		--radius "${CATSWARM_CYLINDER_RADIUS:-10}" || echo "WARNING: Cylinders world has no markers"
fi
if [ "${CATSWARM_WORLD:-$world}" = "urban" ]; then
	python3 "$SPAWN_GZ" urban --world "${gz_world}" || echo "WARNING: Urban props were not spawned"
	python3 "${HERE}/spawn_urban_patrol.py" --world "${gz_world}" >/tmp/urban_patrol.log 2>&1 &
fi
if [ "$scan_cars" = "1" ] && [ "${CATSWARM_YOLO_DET:-1}" = "1" ]; then
	python3 "$SPAWN_GZ" cars --world "${gz_world}" --catswarm-world "${CATSWARM_WORLD:-$world}" \
		|| echo "WARNING: area-scan cars were not spawned"
	if [ "${CATSWARM_WORLD:-$world}" != "citysim" ] && [ "${CATSWARM_WORLD:-$world}" != "static_cars" ]; then
		python3 "$SPAWN_GZ" drive-circle --world "${gz_world}" --catswarm-world "${CATSWARM_WORLD:-$world}" \
			>/tmp/scan_car_circle.log 2>&1 &
	fi
fi

if [ "${CATSWARM_VIO_CAM:-1}" != "0" ]; then
	echo "Starting vio_cam_tcp_gz for ${num_vehicles} drones"
	python3 "${HERE}/vio_cam_tcp_gz.py" --num "${num_vehicles}" &
else
	echo "CATSWARM_VIO_CAM=0 — skipping vio_cam_tcp_gz"
fi

if [ -z "${HEADLESS:-}" ]; then
	# The GUI client is optional; this line is the marker the CatSwarm GUI waits for.
	echo "Starting gazebo client"
	# gz sim -g sometimes segfaults in gz-transport (getenv race) when it starts while the
	# PX4 instances are still booting. Wait a little and retry instead of dropping the sim.
	sleep 5
	for attempt in 1 2 3; do
		gz sim -g
		[ "$?" -ne 139 ] && break
		echo "gz GUI crashed (segfault), retrying (${attempt}/3)"
		sleep 2
	done
else
	echo "Starting gazebo client"
	wait
fi
