import math
from project1_sim.core.odometry import EncoderOdometry

R, B, TPR = 0.035, 0.13, 1024


def drive(odo, left_m, right_m, steps=100):
    """Gerakkan roda sejauh left_m/right_m (meter) dalam `steps` langkah."""
    la = ra = 0.0
    base_l, base_r = odo._prev if odo._prev else (0, 0)
    for i in range(1, steps + 1):
        la += left_m / steps / R
        ra += right_m / steps / R
        odo.update(base_l + odo.angle_to_ticks(la), base_r + odo.angle_to_ticks(ra), 0.02)


def test_straight_line():
    o = EncoderOdometry(R, B, TPR)
    o.update(0, 0, 0.0)
    drive(o, 1.0, 1.0)
    assert abs(o.state.x - 1.0) < 0.01 and abs(o.state.y) < 1e-3 and abs(o.state.yaw) < 1e-3


def test_rotate_in_place_ccw():
    o = EncoderOdometry(R, B, TPR)
    o.update(0, 0, 0.0)
    arc = math.pi / 2 * B / 2          # putar +90 deg: roda kiri mundur, kanan maju
    drive(o, -arc, arc)
    assert abs(o.state.yaw - math.pi / 2) < 0.02
    assert abs(o.state.x) < 0.01 and abs(o.state.y) < 0.01


def test_arc_and_velocity_sign():
    o = EncoderOdometry(R, B, TPR)
    o.update(0, 0, 0.0)
    drive(o, 0.4, 0.6, steps=200)       # belok kiri (roda kanan lebih jauh)
    assert o.state.yaw > 0 and o.state.x > 0 and o.state.y > 0
    assert o.state.w > 0 and o.state.v > 0
    assert o.state.right_rad_s > o.state.left_rad_s


def test_first_sample_is_baseline_no_jump():
    o = EncoderOdometry(R, B, TPR)
    s = o.update(5000, 5000, 0.0)
    assert s.x == 0 and s.y == 0


def test_resolution_and_reset():
    o = EncoderOdometry(R, B, TPR)
    assert o.angle_to_ticks(2 * math.pi) == TPR
    o.update(0, 0, 0)
    o.update(TPR, TPR, 1.0)
    assert abs(o.state.x - 2 * math.pi * R) < 1e-6
    o.reset()
    assert o.state.x == 0
