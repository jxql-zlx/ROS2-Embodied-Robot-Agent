#!/usr/bin/env bash
# Headless vision integration test:
#   Gazebo camera (/camera/image_raw) -> ros2_vision_node (YOLO) -> /vision/detections
# Verifies the full perception pipeline publishes a valid Scene JSON.
#
# Usage (from repo root or anywhere):
#   scripts/wsl_vision_smoke.sh
source /opt/ros/humble/setup.bash

SCRIPTS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPTS_DIR/.." && pwd)"
ROS2_DIR="$REPO_ROOT/ros2"
MODEL="$REPO_ROOT/models/yolov8n.pt"
LOG=/tmp/vision_smoke.log

cd "$ROS2_DIR"
source install/setup.bash
set -uo pipefail

LAUNCH_PID=""
VISION_PID=""
CLEANUP_DONE=0
declare -A OWNED_GROUPS=()

group_state() {
  local group=$1 snapshot
  [ "${OWNED_GROUPS[$group]:-}" = 1 ] || return 2
  snapshot=$(ps -eo pgid=,sid=,stat=) || return 2
  awk -v group="$group" '
    $1 == group && $3 !~ /^Z/ {
      if ($2 != group) unknown=1
      live=1
    }
    END { if (unknown) exit 2; if (!live) exit 1 }
  ' <<< "$snapshot"
}

cleanup() {
  local workload_exit=$?
  trap - EXIT
  trap '' INT TERM
  if [ "$CLEANUP_DONE" = 1 ]; then return "$workload_exit"; fi
  CLEANUP_DONE=1
  local pid signal deadline pending state cleanup_failed=0
  local -a pids=()
  for pid in "$LAUNCH_PID" "$VISION_PID"; do
    [[ "$pid" =~ ^[1-9][0-9]*$ ]] && pids+=("$pid")
  done
  for signal in INT TERM KILL; do
    for pid in "${pids[@]}"; do
      group_state "$pid"; state=$?
      if [ "$state" = 0 ]; then
        if ! kill -"$signal" -- -"$pid" 2>/dev/null; then
          group_state "$pid"; state=$?
          [ "$state" = 1 ] || cleanup_failed=1
        fi
      elif [ "$state" != 1 ]; then
        echo "CLEANUP: process group ownership unknown for pid $pid; not signaling" >&2
        cleanup_failed=1
      fi
    done
    deadline=$((SECONDS + 2))
    while :; do
      pending=0
      for pid in "${pids[@]}"; do
        group_state "$pid"; state=$?
        [ "$state" != 0 ] || pending=1
        [ "$state" != 2 ] || cleanup_failed=1
      done
      [ "$pending" = 1 ] && [ "$SECONDS" -lt "$deadline" ] || break
      sleep 0.1
    done
    [ "$pending" = 1 ] || break
  done
  for pid in "${pids[@]}"; do
    group_state "$pid"; state=$?
    if [ "$state" != 1 ]; then
      echo "CLEANUP: process group $pid not confirmed stopped" >&2
      cleanup_failed=1
    else
      wait "$pid" 2>/dev/null || true
    fi
  done
  if [ "$cleanup_failed" != 0 ]; then
    [ "$workload_exit" -ne 0 ] || workload_exit=1
    echo "FAIL: scoped cleanup incomplete" >&2
    exit "$workload_exit"
  fi
  return "$workload_exit"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

launch_scoped() {
  local pid=$1 identity attempt
  for attempt in 1 2 3 4 5; do
    identity=$(ps -o pgid=,sid= -p "$pid" 2>/dev/null)
    if [[ "$identity" =~ ^[[:space:]]*$pid[[:space:]]+$pid[[:space:]]*$ ]]; then
      OWNED_GROUPS[$pid]=1
      return 0
    fi
    sleep 0.02
  done
  echo "FAIL: could not verify isolated process group for pid $pid" >&2
  return 1
}

echo ">> launching sim (headless) ..."
setsid ros2 launch robot_bringup sim.launch.py gui:=false rviz:=false > "$LOG" 2>&1 &
LAUNCH_PID=$!
launch_scoped "$LAUNCH_PID" || exit 1

echo ">> waiting for /camera/image_raw ..."
python3 "$SCRIPTS_DIR/wait_topic.py" /camera/image_raw sensor_msgs/msg/Image --timeout 90 \
  || { echo "FAIL: camera never appeared"; tail -80 "$LOG"; exit 1; }

echo ">> launching vision node (YOLO, local weights) ..."
setsid python3 "$REPO_ROOT/vision/ros2_vision_node.py" \
  --ros-args -p use_sim_time:=true -p model_path:="$MODEL" -p camera_topic:=/camera/image_raw -p conf:=0.25 \
  > /tmp/vision_node.log 2>&1 &
VISION_PID=$!
launch_scoped "$VISION_PID" || exit 1

echo ">> waiting for /vision/detections ..."
python3 "$SCRIPTS_DIR/wait_topic.py" /vision/detections std_msgs/msg/String --timeout 60 \
  || { echo "FAIL: /vision/detections never appeared"; echo '--- vision node log ---'; tail -60 /tmp/vision_node.log; tail -40 "$LOG"; exit 1; }
python3 "$SCRIPTS_DIR/wait_fresh_vision.py" \
  || { echo 'FAIL: no verified fresh camera timestamp'; tail -60 /tmp/vision_node.log; exit 1; }

echo ">> grabbing one detection message ..."
python3 - <<'PY' || { status=$?; echo 'FAIL: detection message verification failed'; exit "$status"; }
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

rclpy.init()
node = Node("detections_check")
got = []
node.create_subscription(String, "/vision/detections", lambda m: got.append(m), 10)
deadline = node.get_clock().now() + rclpy.duration.Duration(seconds=20)
while node.get_clock().now() < deadline and not got:
    rclpy.spin_once(node, timeout_sec=0.2)

if not got:
    print("FAIL: no detection message")
    rclpy.shutdown()
    raise SystemExit(1)

raw = got[0].data
try:
    scene = json.loads(raw)
except Exception as exc:
    print("FAIL: invalid JSON:", exc)
    print("raw:", raw[:500])
    rclpy.shutdown()
    raise SystemExit(1)

print("OK scene keys:", sorted(scene.keys()))
print("image:", scene.get("image_width"), "x", scene.get("image_height"), "source:", scene.get("source"))
print("objects:", len(scene.get("objects", [])))
for o in scene.get("objects", []):
    print(" -", o.get("name"), o.get("confidence"), o.get("bbox"), o.get("center"))
rclpy.shutdown()
PY

cleanup || exit $?
echo "PASS: /vision/detections verified"
