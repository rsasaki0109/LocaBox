#!/usr/bin/env bash
# Replay a bag into FAST-LIO (ROS 2) and record its /Odometry output.
#
# Usage:
#   scripts/run_lio_on_bag.sh --bag data/rtk-slam/construction_seq2 \
#     --ws ~/lio_ws --config configs/fast_lio/mid360_rtkslam.yaml \
#     --out benchmarks/runs/rtk-slam-construction_seq2-fast-lio [--rate 1.0] \
#     [--record-topic /cloud_registered_body ...]
#
# The workspace must contain FAST_LIO built against the message package in
# ros2/livox_ros_driver (see docs/lio-baseline.md). Writes <out>/odom_bag
# (sqlite3) and <out>/trajectory.tum (IMU frame, FAST-LIO world frame).
set -euo pipefail

rate=1.0
lidar_topic=/livox/lidar
imu_topic=/livox/imu
record_topics=(/Odometry)
while [[ $# -gt 0 ]]; do
  case "$1" in
    --bag) bag="$2"; shift 2 ;;
    --ws) ws="$2"; shift 2 ;;
    --config) config="$2"; shift 2 ;;
    --out) out="$2"; shift 2 ;;
    --rate) rate="$2"; shift 2 ;;
    --lidar-topic) lidar_topic="$2"; shift 2 ;;
    --imu-topic) imu_topic="$2"; shift 2 ;;
    --record-topic) record_topics+=("$2"); shift 2 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
: "${bag:?--bag is required}" "${ws:?--ws is required}" "${config:?--config is required}" "${out:?--out is required}"

repo="$(cd "$(dirname "$0")/.." && pwd)"
config="$(realpath "$config")"
bag="$(realpath "$bag")"
mkdir -p "$out"
out="$(realpath "$out")"

set +u
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
source "$ws/install/setup.bash"
set -u

# The ros2 CLI must run on the Python that ROS was built for, which may not be
# the default python3.
ros_python="${ROS_PYTHON:-python3}"
ros2_cli=("$ros_python" "$(command -v ros2)")

rm -rf "$out/odom_bag"
"$ws/install/fast_lio/lib/fast_lio/fastlio_mapping" --ros-args --params-file "$config" > "$out/fastlio.log" 2>&1 &
lio_pid=$!
"${ros2_cli[@]}" bag record -s sqlite3 -o "$out/odom_bag" "${record_topics[@]}" > "$out/record.log" 2>&1 &
rec_pid=$!
trap 'kill -INT $rec_pid $lio_pid 2>/dev/null || true' EXIT
sleep 5

start=$(date +%s)
"${ros2_cli[@]}" bag play "$bag" --topics "$lidar_topic" "$imu_topic" --rate "$rate" > "$out/play.log" 2>&1
echo "playback took $(( $(date +%s) - start )) s"
sleep 5

stop() {  # SIGINT, then SIGTERM if the process does not exit in 15 s
  kill -INT "$1" 2>/dev/null || return 0
  for _ in $(seq 15); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM "$1" 2>/dev/null || true
}
stop $rec_pid; wait $rec_pid || true
stop $lio_pid; wait $lio_pid || true
trap - EXIT

python3 "$repo/scripts/bag_to_tum.py" "$out/odom_bag" --topic /Odometry --out "$out/trajectory.tum"
