#!/usr/bin/env python3
"""Crop Unity Editor panels from Track 1 2-car 10-lap screencast and overlay live telemetry + lap HUD."""

import argparse
import math
import os
import shutil
import sqlite3
import struct
import subprocess
import tempfile
import numpy as np
from PIL import Image, ImageDraw, ImageFont

RAW_VID = "/home/user/Videos/Screencasts/Screencast from 12-15-2026 04:08:31 AM.webm"
BAG_DB = "/home/user/.gemini/antigravity/scratch/f1tenth_track1_project/rosbags/track1_2cars_10laps_20261215_040825/track1_2cars_10laps_20261215_040825_0.db3"
OUT_VID = "/home/user/.gemini/antigravity/scratch/f1tenth_track1_project/videos/05_screencast_track1_2cars_hud.mp4"

FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT_MONO = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf"
FONT_MONO_B = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"

# Exact verified lap durations from docs/test_2cars_run.log (bag t0 + 0.1s)
C1_LAPS = [31.850, 31.250, 31.151, 31.149, 31.150, 31.300, 31.100, 31.200, 31.000, 31.350]
C2_LAPS = [33.950, 32.150, 32.000, 32.100, 32.000, 32.200, 32.000, 32.100, 32.350, 64.400]
BAG_OFFSET_SEC = 8.0


def load_speeds():
    conn = sqlite3.connect(f"file:{BAG_DB}?mode=ro", uri=True)
    cur = conn.cursor()
    topics = {n: tid for tid, n in cur.execute("SELECT id, name FROM topics")}

    def get_spd(top, t_ref=None):
        rows = cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics[top],)).fetchall()
        if t_ref is None:
            t_ref = rows[0][0]
        pts = np.array([((t - t_ref) / 1e9, *struct.unpack_from("<ddd", d, 4)[:2]) for t, d in rows])
        spd = np.zeros(len(pts))
        for i in range(1, len(pts)):
            dt = max(1e-3, pts[i, 0] - pts[i - 1, 0])
            spd[i] = min(3.5, math.hypot(pts[i, 1] - pts[i - 1, 1], pts[i, 2] - pts[i - 1, 2]) / dt)
        spd = np.convolve(spd, np.ones(5) / 5.0, mode="same")
        return t_ref, pts[:, 0], spd

    t_ref, t1, s1 = get_spd("/autodrive/f1tenth_1/ips")
    _, t2, s2 = get_spd("/autodrive/f1tenth_2/ips", t_ref=t_ref)
    conn.close()
    return t1, s1, t2, s2


def draw_car_box(draw, box, title, accent, t_bag, lap_list, spd_t, spd_v, footer_txt):
    x0, y0, x1, y1 = box
    draw.rounded_rectangle(box, radius=10, fill=(20, 26, 36), outline=accent, width=2)

    f_hdr = ImageFont.truetype(FONT_BOLD, 14)
    f_spd = ImageFont.truetype(FONT_MONO_B, 22)
    f_lap = ImageFont.truetype(FONT_MONO_B, 14)
    f_row = ImageFont.truetype(FONT_MONO, 13)
    f_row_b = ImageFont.truetype(FONT_MONO_B, 13)

    idx = int(np.argmin(np.abs(spd_t - t_bag)))
    cur_spd = float(spd_v[idx]) if t_bag <= spd_t[-1] else 0.0

    cum = np.cumsum(lap_list) + 0.1
    done = int(np.sum(cum <= t_bag + 0.05))
    best_so_far = min(lap_list[:done]) if done > 0 else None

    if done < len(lap_list):
        prev_end = 0.1 if done == 0 else float(cum[done - 1])
        cur_lap_t = max(0.0, t_bag - prev_end)
        lap_str = f"LAP {done + 1}/10  {cur_lap_t:4.1f}s"
        lap_col = (255, 215, 90)
    else:
        lap_str = "DONE 10/10 LAPS"
        lap_col = (80, 255, 160)

    draw.text((x0 + 12, y0 + 8), title, font=f_hdr, fill=accent)
    draw.text((x0 + 12, y0 + 28), f"{cur_spd:4.2f} m/s", font=f_spd, fill=(255, 255, 255))
    draw.text((x0 + 148, y0 + 33), lap_str, font=f_lap, fill=lap_col)

    line1, line2 = [], []
    for i in range(10):
        if i < done:
            v = lap_list[i]
            s = f"L{i+1}:{v:4.1f}{'*' if abs(v - best_so_far) < 1e-4 else ' '}"
        elif i == done:
            s = f"L{i+1}:run  "
        else:
            s = f"L{i+1}:---  "
        if i < 5:
            line1.append(s)
        else:
            line2.append(s)

    draw.text((x0 + 12, y0 + 62), " ".join(line1), font=f_row, fill=(225, 232, 242))
    draw.text((x0 + 12, y0 + 82), " ".join(line2), font=f_row, fill=(225, 232, 242))

    best_txt = f"Best: {best_so_far:.3f} s" if best_so_far else "Best: ---"
    draw.text((x0 + 12, y0 + 108), f"{best_txt}  |  {footer_txt}", font=f_row_b, fill=(85, 255, 165))


def render_hud_strip(t_vid, t1, s1, t2, s2):
    t_bag = t_vid + BAG_OFFSET_SEC
    canvas = Image.new("RGB", (1280, 156), (13, 17, 24))
    draw = ImageDraw.Draw(canvas)
    draw.line([(0, 0), (1280, 0)], fill=(55, 210, 255), width=2)

    draw_car_box(
        draw,
        (12, 10, 634, 146),
        "CAR 1 (Black) f1tenth_1  •  TRACK 1",
        (255, 160, 75),
        t_bag,
        C1_LAPS,
        t1,
        s1,
        "0 collisions | Min clr 0.320 m",
    )
    draw_car_box(
        draw,
        (646, 10, 1268, 146),
        "CAR 2 (Cyan) f1tenth_2  •  TRACK 1",
        (65, 220, 255),
        t_bag,
        C2_LAPS,
        t2,
        s2,
        "0 collisions | Min gap 1.448 m",
    )
    return canvas


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--preview", action="store_true")
    args = ap.parse_args()

    t1, s1, t2, s2 = load_speeds()

    if args.preview:
        bg = Image.open("/home/user/.gemini/antigravity/scratch/f1tenth_track1_project/docs/sc1_t300_real.png")
        game = bg.crop((364, 159, 1464, 643)).resize((1280, 564), Image.LANCZOS)
        hud = render_hud_strip(300.0, t1, s1, t2, s2)
        out = Image.new("RGB", (1280, 720))
        out.paste(game, (0, 0))
        out.paste(hud, (0, 564))
        prev = "/home/user/.gemini/antigravity/scratch/f1tenth_track1_project/docs/hud_track1_preview.png"
        out.save(prev)
        print("Saved preview:", prev)
        return

    fps_hud = 5
    dur = 326.2
    n_hud = int(math.ceil(dur * fps_hud))
    tmp = tempfile.mkdtemp(prefix="hud1_")
    print(f"Rendering {n_hud} HUD strip frames...")
    for i in range(n_hud):
        strip = render_hud_strip(i / float(fps_hud), t1, s1, t2, s2)
        strip.save(os.path.join(tmp, f"strip_{i:04d}.png"), compress_level=1)

    cmd = [
        "ffmpeg", "-y",
        "-i", RAW_VID,
        "-framerate", str(fps_hud), "-i", os.path.join(tmp, "strip_%04d.png"),
        "-filter_complex", "[0:v]fps=15,crop=1100:484:364:159,scale=1280:564:flags=lanczos[top];[1:v]fps=15[bot];[top][bot]vstack=inputs=2:shortest=1[out]",
        "-map", "[out]",
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p",
        OUT_VID,
    ]
    subprocess.run(cmd, check=True)
    shutil.rmtree(tmp)
    print("Saved:", OUT_VID)


if __name__ == "__main__":
    main()
