#!/bin/bash
set -e

export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/user/autodrive_ws/venv/bin/activate
source /home/user/autodrive_ws/install/setup.bash

PROJ="/home/user/.gemini/antigravity/scratch/f1tenth_track1_project"
MAP_YAML="$PROJ/maps/Track1_ExactMap_walled.yaml"
RAW_CSV="$PROJ/waypoints/raw_path.csv"
SMOOTH_CSV="$PROJ/waypoints/smoothed_path.csv"

rm -f "$RAW_CSV" "$SMOOTH_CSV"

ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$MAP_YAML" > "$PROJ/docs/map_server.log" 2>&1 &
MS_PID=$!

ros2 run f1tenth_global_planner global_planner_node --ros-args \
  -p start_x:=-0.20 \
  -p start_y:=-6.20 \
  -p goal_x:=-2.20 \
  -p goal_y:=-6.575 \
  -p robot_radius:=0.40 \
  -p use_rviz_goals:=false \
  -p centering_weight:=14.0 \
  -p waypoints_csv_path:="$RAW_CSV" > "$PROJ/docs/global_planner.log" 2>&1 &
GP_PID=$!

ros2 run f1tenth_global_planner path_smoother_node --ros-args \
  -p points_per_meter:=10.0 \
  -p simplify_epsilon:=0.15 \
  -p safety_radius:=0.18 \
  -p max_local_refinements:=25 \
  -p waypoints_csv_path:="$SMOOTH_CSV" > "$PROJ/docs/path_smoother.log" 2>&1 &
PS_PID=$!

sleep 4
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate

for i in $(seq 1 30); do
  if [ -s "$RAW_CSV" ] && [ -s "$SMOOTH_CSV" ]; then
    sleep 1
    break
  fi
  sleep 0.5
done

echo "Raw CSV lines: $(wc -l < "$RAW_CSV")"
echo "Smooth CSV lines: $(wc -l < "$SMOOTH_CSV")"
kill -9 $PS_PID $GP_PID $MS_PID 2>/dev/null || true
