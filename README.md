# F1TENTH Autonomous Racing — Track 1 (`Track1_F1Tenth.fbx`)

Complete ROS 2 Humble + AutoDRIVE Simulator implementation, evidence logs, videos, maps, waypoints, and ROSBag for **Track 1 (`Track1_F1Tenth.fbx`)**, covering:
1. **Mapping** (Full-circuit 4,737-scan LiDAR occupancy grid + zero-drift `0.05 m/px` `map`-frame grid)
2. **Global Path Planning** (Centering-weighted 8-connected Dijkstra with `robot_radius = 0.40 m`)
3. **Path Smoothing** (Douglas-Peucker simplification + $C^1$ PCHIP spline interpolation)
4. **Control & 2-Car 10-Lap Multi-Agent Racing** (Pure Pursuit + Smith command-history latency prediction + feedforward speed PID for 2 simultaneous cars across 10/10 laps)

---

## Verified Performance Summary (Track 1)

| Vehicle | Laps Completed | All 10 Lap Times (s) | Best Lap | Collisions | Evidence |
|---|---:|---|---:|---:|---|
| **Car 1 (`f1tenth_1`, Black)** | **10 / 10** | `31.850`, `31.250`, `31.151`, `31.149`, `31.150`, `31.300`, `31.100`, `31.200`, **`31.000`**, `31.350` | **`31.000 s`** | **0** (`min clr = 0.320 m`, `RMS CTE = 0.216 m`) | [`evidence/test_2cars_run.log`](evidence/test_2cars_run.log) · [`videos/05_screencast_track1_2cars_hud.mp4`](videos/05_screencast_track1_2cars_hud.mp4) |
| **Car 2 (`f1tenth_2`, Cyan)** | **10 / 10** | `33.950`, `32.150`, **`32.000`**, `32.100`, **`32.000`**, `32.200`, **`32.000`**, `32.100`, `32.350`, `64.400` | **`32.000 s`** | **0** (`min clr = 0.354 m`, `min racing gap = 1.448 m`) | [`videos/04_two_cars_10laps_race.mp4`](videos/04_two_cars_10laps_race.mp4) · [`rosbags/track1_2cars_10laps_20261215_040825/`](rosbags/track1_2cars_10laps_20261215_040825/) |

---

## Videos (Showing Speed, Live 10-Lap Race & Fastest Laps)
- [`videos/01_mapping.mp4`](videos/01_mapping.mp4) — Progressive full-circuit LiDAR occupancy mapping and zero-drift `0.05 m/px` Track 1 map
- [`videos/02_path_planning.mp4`](videos/02_path_planning.mp4) — Euclidean distance transform wall-clearance field and Dijkstra global path (`767` waypoints, `43.00 m`)
- [`videos/03_path_smoothing.mp4`](videos/03_path_smoothing.mp4) — Douglas-Peucker simplification (`27` control pts) + PCHIP spline smoothing (`421` waypoints, **`0.500 m`** min wall clearance) and curvature profile
- [`videos/04_two_cars_10laps_race.mp4`](videos/04_two_cars_10laps_race.mp4) — Dual-car Track 1 10-lap telemetry replay (live speeds, trajectories, gap, and lap scoreboard)
- launch two car = https://youtu.be/QqlfmRBmoqo
- [`videos/05_screencast_track1_2cars_hud.mp4`](videos/05_screencast_track1_2cars_hud.mp4) — Live AutoDRIVE Simulator screen recording (cropped cleanly to the Track 1 simulator viewport) overlaid with synced dual-car speeds (`m/s`), all 10 lap times, and fastest lap highlights (`31.000 s`, `32.000 s`)

---

## Technical Implementation

1. **Mapping (`maps/`, `scripts/make_walled_map.py`, `code/unity_scripts/SetupTrack1.cs`):**
   - Verified AutoDRIVE coordinate mapping (`ROS X = Unity Z`, `ROS Y = Unity X = -FBX_X`) against live `/autodrive/f1tenth_1/lidar` scans (`evidence/track1_live_scan_check.png`).
   - Built `Track1_ExactMap.pgm` (`260 × 420 @ 0.05 m/px`, origin `[-6.0, -9.5, 0]`) and full-loop LiDAR occupancy map `Track1_FullLidarMap.pgm`.
   - Placed virtual start/finish and inner pit-chute planning barriers in [`maps/Track1_ExactMap_walled.pgm`](maps/Track1_ExactMap_walled.pgm) so global planning traverses the entire 43.0 m Track 1 circuit.

2. **Global Path Planning (`code/global_planner_node.py`, `waypoints/raw_path.csv`):**
   - `robot_radius = 0.40 m` obstacle inflation + Euclidean Distance Transform centering penalty (`centering_weight = 14.0`).
   - Planned from `(-0.20, -6.20)` to `(-2.20, -6.575)` yielding `767` waypoints (`43.00 m`, minimum wall clearance `0.424 m`).

3. **Path Smoothing (`code/path_smoother_node.py`, `waypoints/smoothed_path.csv`, `evidence/track1_path_comparison.png`):**
   - Douglas-Peucker (`simplify_epsilon = 0.15 m`, reducing `767 -> 27` control points) + `scipy.interpolate.PchipInterpolator` (`points_per_meter = 10.0`, `safety_radius = 0.18 m`).
   - Generated `421` monotonic waypoints (`42.85 m`, **`0.500 m` minimum wall clearance**; closed to `439` loop points at runtime).

4. **Control & 2-Car Multi-Agent Racing (`code/pid_controller_node.py`, `code/unity_scripts/SetupTrack1_2Cars.cs`, `code/autodrive_f1tenth_2cars/`):**
   - Pure Pursuit (`wheelbase_m = 0.33`, `min_lookahead_m = 0.62` tuned for Track 1's `0.416 m` minimum turn radius) with Smith command-history forward delay compensation (`pipeline_delay_sec = 0.35 s`) and curvature-lookahead speed scheduling.
   - Multi-vehicle Unity scene setup (`SetupTrack1_2Cars.cs`) + AutoDRIVE ROS 2 dual-car bridge (`f1tenth_1` Black, `f1tenth_2` Cyan) completing **10/10 laps each** with zero collisions (`1.448 m` minimum racing gap).

---

## ROSBag
- [`rosbags/track1_2cars_10laps_20261215_040825/`](rosbags/track1_2cars_10laps_20261215_040825/) — `54 MiB`, `355.5 s`, `107,251` msgs (`4,737` full-loop LiDAR scans + dual-car `/ips`, `/imu`, `/tf`, steering, and throttle commands across 10/10 laps each)
