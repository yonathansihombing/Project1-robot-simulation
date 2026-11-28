
import numpy as np

from project1_sim.core.navigation import AVOIDING, FAULT, FINISHED, FOLLOWING, IDLE, SAFE_STOP, NavParams, PathFollower
from project1_sim.core.obstacles import ScanParams, cluster_points, scan_to_points

STRAIGHT = [(x, 0.0) for x in np.arange(0.0, 3.01, 0.25)]
NO_OBST = np.zeros((0, 2))


def run(f, pose, obst, valid=True, enabled=True, n=1, t0=0.0):
    c = None
    for i in range(n):
        c = f.step(t0 + 0.05 * i, 0.05, pose, obst, valid, enabled)
    return c


def test_idle_when_disabled():
    c = run(PathFollower(STRAIGHT), (0, 0, 0), NO_OBST, enabled=False)
    assert c.state == IDLE and c.v == 0 and c.w == 0


def test_drives_forward_and_steers_toward_path():
    f = PathFollower(STRAIGHT)
    c = run(f, (0.0, 0.0, 0.0), NO_OBST, n=20)
    assert c.state == FOLLOWING and c.v > 0.15 and abs(c.w) < 0.1
    f = PathFollower(STRAIGHT)
    c = run(f, (0.5, -0.2, 0.0), NO_OBST, n=5)       # di sisi kanan jalur -> belok kiri (w > 0)
    assert c.w > 0
    f = PathFollower(STRAIGHT)
    c = run(f, (0.5, 0.2, 0.0), NO_OBST, n=5)
    assert c.w < 0


def test_slows_down_for_obstacle_ahead_and_stops():
    f = PathFollower(STRAIGHT)
    free = run(f, (0.0, 0.0, 0.0), NO_OBST, n=30)
    f2 = PathFollower(STRAIGHT)
    near = np.array([[0.30, 0.0], [0.30, 0.01]])     # rintangan 20 cm di depan badan robot
    c = run(f2, (0.0, 0.0, 0.0), near, n=30)
    assert c.v < 0.5 * free.v and c.state == AVOIDING
    f3 = PathFollower(STRAIGHT)
    c = run(f3, (0.0, 0.0, 0.0), np.array([[0.12, 0.0]]), n=30)   # menempel di depan -> berhenti maju
    assert c.v == 0.0


def test_obstacle_changes_steering_direction():
    f = PathFollower(STRAIGHT)
    left_obs = np.array([[0.2, 0.12], [0.21, 0.12]])      # rintangan kiri-depan -> robot menjauh ke kanan (w < 0)
    c = run(f, (0.0, 0.0, 0.0), left_obs, n=10)
    assert c.w < 0
    f = PathFollower(STRAIGHT)
    right_obs = np.array([[0.2, -0.12], [0.21, -0.12]])
    c = run(f, (0.0, 0.0, 0.0), right_obs, n=10)
    assert c.w > 0


def test_gate_centering_symmetric_obstacles_cancel():
    f = PathFollower(STRAIGHT)
    pair = np.array([[0.05, 0.16], [0.05, -0.16]])
    c = run(f, (0.0, 0.0, 0.0), pair, n=10)
    assert abs(c.w) < 0.25 and c.v > 0.0                   # tetap maju di tengah celah


def test_safe_stop_when_sensor_invalid():
    f = PathFollower(STRAIGHT)
    run(f, (0, 0, 0), NO_OBST, n=10)
    c = run(f, (0, 0, 0), NO_OBST, valid=False, n=3, t0=1.0)
    assert c.state == SAFE_STOP and c.v == 0 and c.w == 0 and "sensor" in c.fault
    c = run(f, (0, 0, 0), NO_OBST, valid=True, n=10, t0=2.0)    # pulih saat data valid
    assert c.state == FOLLOWING and c.v > 0


def test_finish_latches_and_stops():
    f = PathFollower(STRAIGHT, NavParams(finish_tolerance=0.1))
    c = run(f, (2.95, 0.0, 0.0), NO_OBST, n=3)
    assert c.state == FINISHED and c.v == 0
    c = run(f, (0.0, 0.0, 0.0), NO_OBST, n=3)
    assert c.state == FINISHED                                # terkunci sampai reset
    f.reset()
    assert run(f, (0.0, 0.0, 0.0), NO_OBST, n=5).state != FINISHED


def test_blocked_path_raises_fault():
    f = PathFollower(STRAIGHT, NavParams(blocked_timeout=2.0))
    wall = np.array([[0.11, y] for y in np.arange(-0.1, 0.11, 0.02)])
    c = run(f, (0.0, 0.0, 0.0), wall, n=60)
    assert c.state == FAULT and c.v == 0 and "terjebak" in c.fault


def test_progress_is_monotonic_on_loop_like_path():
    # jalur berbentuk U agar ujung akhir dekat awal: indeks tidak boleh melompat ke bagian lain
    pts = [(0, y) for y in np.arange(0, 2, 0.25)] + [(x, 2) for x in np.arange(0, 1.01, 0.25)] + \
          [(1, y) for y in np.arange(2, 0.0, -0.25)]
    f = PathFollower(pts)
    f.path.seg_idx = 10
    s, _ = f.path.closest(0.9, 0.2)
    assert f.path.seg_idx >= 9


def test_scan_processing():
    n = 241
    r = np.full(n, np.inf)
    r[120] = 0.4                       # tepat di depan sensor
    pts, valid, frac = scan_to_points(r, -2.0944, 4.1888 / 240, 0.05, 3.0, ScanParams())
    assert valid and frac == 1.0 and len(pts) == 1
    assert abs(pts[0][0] - (0.115 + 0.4)) < 1e-6 and abs(pts[0][1]) < 1e-6
    bad = np.full(n, np.nan)
    _, valid, _ = scan_to_points(bad, -2.0944, 4.1888 / 240, 0.05, 3.0, ScanParams())
    assert not valid
    assert len(cluster_points(np.array([[0, 0], [0.02, 0], [0.5, 0]]), 0.08)) == 2
