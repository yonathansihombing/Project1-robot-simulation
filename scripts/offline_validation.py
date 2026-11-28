#!/usr/bin/env python3
"""Validasi OFFLINE (tanpa ROS/Gazebo): jalankan simulator kinematik 2D pada lapangan Project 1 dan gambar hasilnya.

    python3 scripts/offline_validation.py [--scale 0.30] [--out docs/offline_validation.png]
Butuh: numpy opencv-python pyyaml shapely matplotlib
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "project1_sim"))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

from project1_sim.field import load_field
from project1_sim.sim2d import run_sim


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scale", type=float, default=0.30)
    ap.add_argument("--out", default="docs/offline_validation.png")
    ap.add_argument("--wheel-err", type=float, nargs=2, default=(1.0, 1.0))
    ap.add_argument("--sep-err", type=float, default=1.0)
    a = ap.parse_args()
    f = load_field(scale=a.scale)
    r = run_sim(f, wheel_err=tuple(a.wheel_err), sep_err=a.sep_err, seed=2, max_time=250)
    print(f"selesai={r.finished} waktu={r.time:.1f}s tabrakan={r.collisions} clearance_min={r.min_clearance*100:.1f}cm "
          f"gerbang={sum(g.passed for g in r.gates.values())}/10 galat_finish={r.final_goal_error*100:.1f}cm")

    fig, ax = plt.subplots(1, 2, figsize=(15, 7.5), gridspec_kw={"width_ratios": [1.3, 1]})
    a0 = ax[0]
    h = f.size / 2
    a0.add_patch(Rectangle((-h, -h), f.size, f.size, fill=False, lw=2))
    a0.plot(*zip(*f.waypoints), ".-", color="orange", ms=4, lw=1, label="waypoint")
    for g in f.gates:
        a0.add_patch(Circle(g.left, f.ball_radius, color="g"))
        a0.add_patch(Circle(g.right, f.ball_radius, color="r"))
        a0.plot([g.left[0], g.right[0]], [g.left[1], g.right[1]], "y-", lw=1)
        a0.text(g.center[0], g.center[1] + 0.25, f"G{g.id}", ha="center", fontsize=8)
    for b in f.boxes:
        a0.add_patch(Rectangle((b.x - b.size_x / 2, b.y - b.size_y / 2), b.size_x, b.size_y, color=b.color))
    xs = [t[1] for t in r.traj]
    ys = [t[2] for t in r.traj]
    a0.plot(xs, ys, "m-", lw=1.5, label="lintasan robot (simulasi offline)")
    a0.plot(*f.start[:2], "o", color="orange", ms=10, label="START")
    a0.plot(*f.finish, "s", color="magenta", ms=10, label="FINISH")
    a0.set_aspect("equal")
    a0.set_xlim(-h - 0.2, h + 0.2)
    a0.set_ylim(-h - 0.2, h + 0.2)
    a0.legend(loc="upper right", fontsize=8)
    a0.set_title(f"Bagian kanan lapangan, scale={a.scale} m/satuan ({f.size:.1f} x {f.size:.1f} m)")
    a1 = ax[1]
    t = [x[0] for x in r.traj]
    a1.plot(t, [abs(x[4]) for x in r.traj], label="|v| [m/s]")
    led = [(x[0], 1.0 if x[1] else 0.0) for x in r.led]
    a1.fill_between([x[0] for x in led], 0, [x[1] * 0.35 for x in led], color="b", alpha=0.4, label="LED biru ON")
    a1.set_xlabel("waktu [s]")
    a1.legend()
    a1.set_title("Kecepatan dan LED (offline)")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print("gambar ditulis ke", a.out)


if __name__ == "__main__":
    main()
