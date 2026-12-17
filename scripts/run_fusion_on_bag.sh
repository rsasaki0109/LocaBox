#!/usr/bin/env bash
# Replay a bag through the ROS 2 fusion node and record its output.
#
# Usage:
#   scripts/run_fusion_on_bag.sh --bag <bag with /Odometry + /gnss/fix> --ws ~/lio_ws \
#     --params ros2/locabox_fusion/config/rtk_slam.yaml --out <dir> [--rate 4.0]
#
# The workspace must contain ros2/locabox_fusion built with colcon. Writes
# <out>/out_bag (pose, diagnostics, tf) and <out>/fused.tum (/locabox/pose).
set -euo pipefail

rate=1.0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --bag) bag="$2"; shift 2 ;;
    --ws) ws="$2"; shift 2 ;;
    --params) params="$2"; shift 2 ;;
    --out) out="$2"; shift 2 ;;
    --rate) rate="$2"; shift 2 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
: "${bag:?--bag is required}" "${ws:?--ws is required}" "${params:?--params is required}" "${out:?--out is required}"

here="$(cd "$(dirname "$0")" && pwd)"
params="$(realpath "$params")"
bag="$(realpath "$bag")"
mkdir -p "$out"
out="$(realpath "$out")"

set +u
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
source "$ws/install/setup.bash"
set -u
# The ros2 CLI must run on the Python that ROS was built for (see run_lio_on_bag.sh).
ros2_cli=("${ROS_PYTHON:-python3}" "$(command -v ros2)")

rm -rf "$out/out_bag"
"$ws/install/locabox_fusion/lib/locabox_fusion/gnss_odom_fusion" --ros-args --params-file "$params" \
  > "$out/node.log" 2>&1 &
node_pid=$!
"${ros2_cli[@]}" bag record -s sqlite3 -o "$out/out_bag" /locabox/pose /locabox/diagnostics /tf \
  > "$out/record.log" 2>&1 &
rec_pid=$!
trap 'kill -INT $rec_pid $node_pid 2>/dev/null || true' EXIT
sleep 4

"${ros2_cli[@]}" bag play "$bag" --rate "$rate" > "$out/play.log" 2>&1
sleep 2

stop() {  # SIGINT, then SIGTERM if the process does not exit in 15 s
  kill -INT "$1" 2>/dev/null || return 0
  for _ in $(seq 15); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM "$1" 2>/dev/null || true
}
stop $rec_pid; wait $rec_pid || true
stop $node_pid; wait $node_pid || true
trap - EXIT

python3 "$here/bag_to_tum.py" "$out/out_bag" --topic /locabox/pose --out "$out/fused.tum"
