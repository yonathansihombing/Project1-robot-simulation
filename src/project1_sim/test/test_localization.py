import math

import numpy as np

from project1_sim.core.localization import PoseCorrector, ScanMatcher
from project1_sim.field import load_field
from project1_sim.sim2d import World2D
from project1_sim.core.obstacles import ScanParams, scan_to_points


def make():
    f = load_field(scale=0.30)
    m = ScanMatcher(f.circles(), ScanMatcher.segments_from(f.rectangles(), f.walls()))
    return f, World2D(f), m


def scan_pts(w, pose):
    r, a0, da, rmin, rmax = w.lidar(*pose, rng=np.random.default_rng(0))
    return scan_to_points(r, a0, da, rmin, rmax, ScanParams(use_range=2.5))[0]


def test_matcher_pulls_pose_back_toward_truth():
    f, w, m = make()
    # titik di jalur dengan banyak fitur: tengah gerbang ke-5
    gx, gy = f.gates[4].center
    truth = (gx - 0.4, gy, 0.0)
    pts = scan_pts(w, truth)
    off = (truth[0] + 0.04, truth[1] - 0.05, truth[2] + 0.04)
    err0 = math.hypot(off[0] - truth[0], off[1] - truth[1])
    cur = off
    for _ in range(12):
        cur, info = m.match(cur, pts)
    err1 = math.hypot(cur[0] - truth[0], cur[1] - truth[1])
    assert err1 < 0.5 * err0 and abs(cur[2] - truth[2]) < abs(off[2] - truth[2])


def test_matcher_does_not_move_when_already_correct_or_no_data():
    f, w, m = make()
    gx, gy = f.gates[4].center
    truth = (gx - 0.4, gy, 0.0)
    new, info = m.match(truth, scan_pts(w, truth))
    assert math.hypot(new[0] - truth[0], new[1] - truth[1]) < 0.01
    same, info = m.match(truth, np.zeros((0, 2)))
    assert same == truth and not info["ok"]


def test_pose_corrector_consistent_map_to_odom():
    f, w, m = make()
    pc = PoseCorrector(m, f.start)
    raw = pc.raw_map_pose(0.0, 0.0, 0.0)
    assert abs(raw[0] - f.start[0]) < 1e-9 and abs(raw[2] - f.start[2]) < 1e-9
    assert np.allclose(pc.apply(raw), raw)
    mx, my, myaw = pc.map_to_odom()
    assert abs(mx - f.start[0]) < 1e-9 and abs(myaw - f.start[2]) < 1e-9
