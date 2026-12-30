#!/usr/bin/env bash
# Usage: ./run.sh [path/to/supervisor.bag] [log_path]
# Without a bag, starts the node only; play your bag with: rosbag play --clock X.bag
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
BAG="${1:-}"
LOG="${2:-/tmp/supervisor_log.jsonl}"
source "$ROOT/catkin_ws/devel/setup.bash"
if [ -z "$BAG" ]; then
  exec roslaunch uav_supervisor supervisor.launch log_path:="$LOG"
fi
[ -f "$BAG" ] || { echo "Bag not found: $BAG" >&2; exit 1; }
roslaunch uav_supervisor supervisor.launch log_path:="$LOG" &
LAUNCH=$!
trap 'kill -INT $LAUNCH 2>/dev/null || true; wait $LAUNCH 2>/dev/null || true' EXIT
until rosnode list 2>/dev/null | grep -qx /supervisor; do sleep 0.5; done
rosbag play --clock -d 3 "$BAG"
echo "Log written to $LOG"
