#!/usr/bin/env python3
"""Conservative Follow-the-Gap + Disparity Extender explorer for SLAM mapping Track 5."""

import json
import math
import os
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class SlamExplorer(Node):
    def __init__(self, target_laps: int = 2, max_duration_sec: float = 300.0):
        super().__init__('slam_explorer')
        self.target_laps = target_laps
        self.max_duration_sec = max_duration_sec
        self.start_time = time.time()

        self.throttle_pub = self.create_publisher(
            Float32, '/autodrive/f1tenth_1/throttle_command', 10
        )
        self.steering_pub = self.create_publisher(
            Float32, '/autodrive/f1tenth_1/steering_command', 10
        )

        self.scan_sub = self.create_subscription(
            LaserScan, '/autodrive/f1tenth_1/lidar', self.scan_cb, 10
        )
        self.ips_sub = self.create_subscription(
            Point, '/autodrive/f1tenth_1/ips', self.ips_cb, 10
        )

        self.start_xy = None
        self.start_yaw_saved = False
        self.prev_xy = None
        self.total_dist = 0.0
        self.lap_dist = 0.0
        self.laps_completed = 0
        self.armed = False
        self.done = False
        self.last_log_t = 0.0

        self.get_logger().info(
            f'SLAM Explorer started (target_laps={target_laps}, max_sec={max_duration_sec})'
        )

    def ips_cb(self, msg: Point):
        if self.done:
            return
        x, y = float(msg.x), float(msg.y)
        if self.start_xy is None:
            self.start_xy = (x, y)
            self.prev_xy = (x, y)
            self.get_logger().info(f'Start IPS recorded: ({x:.3f}, {y:.3f})')
            return

        step = math.hypot(x - self.prev_xy[0], y - self.prev_xy[1])
        if step < 3.0:
            self.total_dist += step
            self.lap_dist += step
        self.prev_xy = (x, y)

        dist_home = math.hypot(x - self.start_xy[0], y - self.start_xy[1])
        if not self.start_yaw_saved and dist_home > 1.2:
            yaw = math.atan2(y - self.start_xy[1], x - self.start_xy[0])
            pose_path = os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                'maps', 'start_pose.json'
            )
            os.makedirs(os.path.dirname(pose_path), exist_ok=True)
            with open(pose_path, 'w') as f:
                json.dump({'x': self.start_xy[0], 'y': self.start_xy[1], 'yaw': yaw}, f, indent=2)
            self.start_yaw_saved = True
            self.get_logger().info(
                f'Saved start pose to {pose_path}: x={self.start_xy[0]:.3f}, y={self.start_xy[1]:.3f}, yaw={yaw:.3f}'
            )

        if not self.armed and self.lap_dist > 15.0 and dist_home > 4.0:
            self.armed = True

        if self.armed and self.lap_dist > 25.0 and dist_home < 2.0:
            self.laps_completed += 1
            self.get_logger().info(
                f'Lap {self.laps_completed} completed! (lap_dist={self.lap_dist:.2f}m, total={self.total_dist:.2f}m)'
            )
            self.lap_dist = 0.0
            self.armed = False
            if self.laps_completed >= self.target_laps:
                self.stop_and_finish('Target laps reached')

        now = time.time()
        if now - self.last_log_t > 5.0:
            self.last_log_t = now
            self.get_logger().info(
                f'Mapping... pos=({x:.2f}, {y:.2f}) dist={self.total_dist:.1f}m laps={self.laps_completed}/{self.target_laps}'
            )

    def stop_and_finish(self, reason: str):
        self.done = True
        self.get_logger().info(f'Stopping car: {reason}')
        for _ in range(10):
            self.throttle_pub.publish(Float32(data=0.0))
            self.steering_pub.publish(Float32(data=0.0))
            time.sleep(0.03)
        raise SystemExit(0)

    def scan_cb(self, msg: LaserScan):
        if self.done:
            return
        if time.time() - self.start_time > self.max_duration_sec:
            self.stop_and_finish('Max duration reached')
            return

        ranges = np.array(msg.ranges, dtype=np.float32)
        n = len(ranges)
        if n == 0:
            return

        # Sanitize NaN/Inf without blurring away thin obstacle rays
        ranges = np.where(np.isnan(ranges), 0.0, ranges)
        ranges = np.where(np.isinf(ranges), 10.0, ranges)
        ranges = np.clip(ranges, 0.0, 10.0)

        # Conservative 3-ray min filter so thin barrier tips are preserved
        padded = np.pad(ranges, (1, 1), mode='edge')
        ranges_min = np.minimum(padded[:-2], np.minimum(padded[1:-1], padded[2:]))

        # Frontal FOV [-80 deg, +80 deg]
        fov_rad = math.radians(80.0)
        min_idx = max(0, int((-fov_rad - msg.angle_min) / msg.angle_increment))
        max_idx = min(n - 1, int((fov_rad - msg.angle_min) / msg.angle_increment))

        proc = np.zeros_like(ranges_min)
        proc[min_idx : max_idx + 1] = ranges_min[min_idx : max_idx + 1]

        # Narrow front cone [-20 deg, +20 deg] emergency check
        cone_rad = math.radians(20.0)
        c0 = max(min_idx, int((-cone_rad - msg.angle_min) / msg.angle_increment))
        c1 = min(max_idx, int((cone_rad - msg.angle_min) / msg.angle_increment))
        front_valid = ranges_min[c0 : c1 + 1]
        front_min = float(np.min(front_valid[front_valid > 0.05])) if np.any(front_valid > 0.05) else 10.0

        if front_min < 0.40:
            mid = (c0 + c1) // 2
            left_mean = float(np.mean(ranges_min[mid : max_idx + 1]))
            right_mean = float(np.mean(ranges_min[min_idx : mid]))
            # Reverse away from the closer wall
            steer = -1.0 if left_mean > right_mean else 1.0
            self.steering_pub.publish(Float32(data=steer))
            self.throttle_pub.publish(Float32(data=-0.50))
            return

        # Wide disparity extender (half-width 0.45m) for generous wall-tip clearance
        raw_fov = proc.copy()
        half_w = 0.45
        for i in range(min_idx, max_idx):
            d1, d2 = raw_fov[i], raw_fov[i + 1]
            if abs(d2 - d1) > 0.30:
                closer = max(0.15, min(d1, d2))
                ext_angle = math.atan2(half_w, closer)
                ext_bins = int(math.ceil(ext_angle / msg.angle_increment))
                if d1 < d2:
                    end = min(max_idx, i + ext_bins)
                    proc[i : end + 1] = np.minimum(proc[i : end + 1], d1)
                else:
                    start = max(min_idx, i + 1 - ext_bins)
                    proc[start : i + 2] = np.minimum(proc[start : i + 2], d2)

        # Safety bubble (0.48m radius) around closest obstacle
        valid_mask = proc[min_idx : max_idx + 1] > 0.08
        if np.any(valid_mask):
            rel_idx = int(np.argmin(np.where(valid_mask, proc[min_idx : max_idx + 1], 99.0)))
            closest_idx = min_idx + rel_idx
            d_close = max(0.15, float(proc[closest_idx]))
            b_bins = int(math.ceil(math.atan2(0.48, d_close) / msg.angle_increment))
            proc[max(min_idx, closest_idx - b_bins) : min(max_idx, closest_idx + b_bins) + 1] = 0.0

        # Largest valid free-space gap
        fov_slice = proc[min_idx : max_idx + 1]
        p90 = float(np.percentile(fov_slice, 90)) if len(fov_slice) > 0 else 1.0
        thresh = min(1.5, max(0.65, 0.50 * p90))

        best_start, best_end, best_len = min_idx, max_idx, 0
        cur_start = -1
        for i in range(min_idx, max_idx + 1):
            if proc[i] > thresh:
                if cur_start == -1:
                    cur_start = i
                if i - cur_start + 1 > best_len:
                    best_len = i - cur_start + 1
                    best_start = cur_start
                    best_end = i
            else:
                cur_start = -1

        if best_len == 0:
            target_idx = min_idx + int(np.argmax(fov_slice))
        else:
            center_idx = (best_start + best_end) // 2
            gap_slice = proc[best_start : best_end + 1]
            deepest_idx = best_start + int(np.argmax(gap_slice))
            target_idx = int(round(0.85 * center_idx + 0.15 * deepest_idx))

        angle = msg.angle_min + target_idx * msg.angle_increment

        # Side-clearance gentle wall repulsion
        right_side = ranges_min[max(0, min_idx - 40) : min_idx + 40]
        left_side = ranges_min[max_idx - 40 : min(n, max_idx + 40)]
        r_min = float(np.min(right_side[right_side > 0.05])) if np.any(right_side > 0.05) else 2.0
        l_min = float(np.min(left_side[left_side > 0.05])) if np.any(left_side > 0.05) else 2.0
        if r_min < 0.55 and l_min > r_min + 0.15:
            angle += 0.15 * (0.55 - r_min)
        elif l_min < 0.55 and r_min > l_min + 0.15:
            angle -= 0.15 * (0.55 - l_min)

        steer_norm = max(-1.0, min(1.0, angle / 0.5236))

        if abs(angle) < 0.12 and front_min > 2.2:
            throttle = 0.13
        elif abs(angle) < 0.30 and front_min > 1.2:
            throttle = 0.10
        else:
            throttle = 0.08

        self.steering_pub.publish(Float32(data=float(steer_norm)))
        self.throttle_pub.publish(Float32(data=float(throttle)))


def main():
    rclpy.init()
    node = SlamExplorer(target_laps=2, max_duration_sec=300.0)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        for _ in range(5):
            node.throttle_pub.publish(Float32(data=0.0))
            node.steering_pub.publish(Float32(data=0.0))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
