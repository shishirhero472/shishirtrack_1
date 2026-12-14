#!/usr/bin/env python3
"""Add a virtual start/finish barrier across a SLAM occupancy grid for Dijkstra loop planning."""

import argparse
import math
import os
import numpy as np
import yaml
from PIL import Image


def world_to_img(wx: float, wy: float, origin, res: float, height: int):
    """Convert world (x, y) to PGM image (row, col) where row 0 is top."""
    gx = (wx - origin[0]) / res
    gy = (wy - origin[1]) / res
    row = height - 1 - gy
    return row, gx


def img_to_world(row: float, col: float, origin, res: float, height: int):
    """Convert PGM image (row, col) to world (x, y)."""
    gy = height - 1 - row
    wx = origin[0] + col * res
    wy = origin[1] + gy * res
    return wx, wy


def draw_virtual_wall(yaml_path: str, wall_x: float, wall_y: float, yaw: float, out_prefix: str):
    with open(yaml_path, 'r') as f:
        meta = yaml.safe_load(f)

    yaml_dir = os.path.dirname(os.path.abspath(yaml_path))
    pgm_path = os.path.join(yaml_dir, meta['image'])
    img = Image.open(pgm_path).convert('L')
    arr = np.array(img)
    h, w = arr.shape
    res = float(meta['resolution'])
    origin = meta['origin']

    # Normal vector perpendicular to driving direction (in world coordinates)
    nx = -math.sin(yaw)
    ny = math.cos(yaw)
    tx = math.cos(yaw)
    ty = math.sin(yaw)

    # Walk along +normal and -normal up to 4.0m until hitting occupied (<80) or out of bounds
    endpoints = []
    for sign in (-1.0, 1.0):
        last_free = (wall_x, wall_y)
        for d in np.arange(0.0, 4.0, res * 0.5):
            px = wall_x + sign * d * nx
            py = wall_y + sign * d * ny
            r, c = world_to_img(px, py, origin, res, h)
            ri, ci = int(round(r)), int(round(c))
            if not (0 <= ri < h and 0 <= ci < w):
                break
            if arr[ri, ci] < 80:
                # Step slightly into the wall to seal completely
                px_seal = wall_x + sign * (d + res) * nx
                py_seal = wall_y + sign * (d + res) * ny
                last_free = (px_seal, py_seal)
                break
            last_free = (px, py)
        endpoints.append(last_free)

    p0, p1 = endpoints
    dist_span = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    steps = max(20, int(math.ceil(dist_span / (res * 0.25))))

    walled = arr.copy()
    for k in range(steps + 1):
        u = k / steps
        cx = p0[0] + u * (p1[0] - p0[0])
        cy = p0[1] + u * (p1[1] - p0[1])
        # 3-pixel thickness along tangent so Dijkstra cannot leak diagonally
        for dt in (-res * 0.5, 0.0, res * 0.5):
            r, c = world_to_img(cx + dt * tx, cy + dt * ty, origin, res, h)
            ri, ci = int(round(r)), int(round(c))
            if 0 <= ri < h and 0 <= ci < w:
                walled[ri, ci] = 0

    out_pgm = out_prefix + '.pgm'
    out_yaml = out_prefix + '.yaml'
    Image.fromarray(walled).save(out_pgm)

    new_meta = dict(meta)
    new_meta['image'] = os.path.basename(out_pgm)
    with open(out_yaml, 'w') as f:
        yaml.safe_dump(new_meta, f, sort_keys=False)

    start_xy = (wall_x + 0.65 * tx, wall_y + 0.65 * ty)
    goal_xy = (wall_x - 0.65 * tx, wall_y - 0.65 * ty)
    print(f'Saved walled map: {out_pgm} and {out_yaml}')
    print(f'Recommended START: x={start_xy[0]:.3f}, y={start_xy[1]:.3f}')
    print(f'Recommended GOAL:  x={goal_xy[0]:.3f}, y={goal_xy[1]:.3f}')
    return out_yaml, start_xy, goal_xy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('yaml_path')
    parser.add_argument('--x', type=float, required=True, help='Wall center X (m)')
    parser.add_argument('--y', type=float, required=True, help='Wall center Y (m)')
    parser.add_argument('--yaw', type=float, required=True, help='Forward heading yaw (rad)')
    parser.add_argument('--out-prefix', required=True, help='Output path prefix without extension')
    args = parser.parse_args()
    draw_virtual_wall(args.yaml_path, args.x, args.y, args.yaw, args.out_prefix)


if __name__ == '__main__':
    main()
