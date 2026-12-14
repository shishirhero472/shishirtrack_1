#!/usr/bin/env bash
set -e

PROJ_DIR="/home/user/.gemini/antigravity/scratch/f1tenth_track1_project"
CSV_PATH="${1:-$PROJ_DIR/waypoints/smoothed_path.csv}"
MAX_LAPS="${2:-10}"
CAR2_YAML="${3:-$PROJ_DIR/config/track1_pid_car2.yaml}"

export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/user/autodrive_ws/venv/bin/activate
source /home/user/autodrive_ws/install/setup.bash

mkdir -p "$PROJ_DIR/rosbags" "$PROJ_DIR/docs"
BAG_NAME="$PROJ_DIR/rosbags/track1_2cars_${MAX_LAPS}laps_$(date +%Y%m%d_%H%M%S)"
echo "Running 2-Car ${MAX_LAPS}-Lap Race on Track 1 (Bag: $BAG_NAME)"

ros2 bag record -o "$BAG_NAME" \
  /autodrive/f1tenth_1/lidar /autodrive/f1tenth_1/ips /autodrive/f1tenth_1/imu /autodrive/f1tenth_1/throttle_command /autodrive/f1tenth_1/steering_command \
  /autodrive/f1tenth_2/ips /autodrive/f1tenth_2/imu /autodrive/f1tenth_2/throttle_command /autodrive/f1tenth_2/steering_command \
  /tf /tf_static > "$PROJ_DIR/docs/test_2cars_bag.log" 2>&1 &
BAG_PID=$!

stdbuf -oL ros2 run f1tenth_pid_controller pid_controller_node --ros-args \
  --params-file "$PROJ_DIR/config/track1_pid_test1.yaml" \
  -p path_source:=csv \
  -p path_csv:="$CSV_PATH" \
  -p max_laps:="$MAX_LAPS" \
  -p debug_logging:=false 2>&1 | sed -u 's/^/[CAR 1] /' &
PID_C1=$!

stdbuf -oL ros2 run f1tenth_pid_controller pid_controller_node --ros-args \
  -r __node:=pid_controller_car2 \
  -r /pid_controller/closed_path:=/pid_controller_car2/closed_path \
  --params-file "$CAR2_YAML" \
  -p path_source:=csv \
  -p path_csv:="$CSV_PATH" \
  -p max_laps:="$MAX_LAPS" \
  -p debug_logging:=false 2>&1 | sed -u 's/^/[CAR 2] /' &
PID_C2=$!

cleanup() {
  kill -INT "$PID_C1" "$PID_C2" "$BAG_PID" 2>/dev/null || true
  wait "$BAG_PID" 2>/dev/null || true
  ros2 topic pub -t 3 -r 10 /autodrive/f1tenth_1/throttle_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
  ros2 topic pub -t 3 -r 10 /autodrive/f1tenth_1/steering_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
  ros2 topic pub -t 3 -r 10 /autodrive/f1tenth_2/throttle_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
  ros2 topic pub -t 3 -r 10 /autodrive/f1tenth_2/steering_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
}
trap cleanup INT TERM EXIT

wait "$PID_C1"
wait "$PID_C2"
