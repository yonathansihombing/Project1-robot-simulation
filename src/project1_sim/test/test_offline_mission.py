"""Tes end-to-end OFFLINE memakai simulator kinematik 2D (project1_sim/sim2d.py).

Memvalidasi logika inti (encoder->odometri->koreksi scan, sensor jarak, navigasi, gerbang, kamera->deteksi->LED,
status misi) pada geometri lapangan yang sama. Ini BUKAN uji Gazebo/ROS: plugin, fisika kontak, rendering
dan jaringan topik ROS 2 hanya dapat diuji di mesin yang memiliki ROS 2 Jazzy + Gazebo Harmonic.
"""
import pytest

pytest.importorskip("shapely")
from project1_sim.field import load_field  # noqa: E402
from project1_sim.sim2d import run_sim  # noqa: E402


@pytest.fixture(scope="module")
def field():
    return load_field(scale=0.30)


@pytest.fixture(scope="module")
def nominal(field):
    return run_sim(field, seed=2, max_time=250)


def test_mission_completes_without_collision(nominal):
    r = nominal
    assert r.finished and not r.fault
    assert r.collisions == 0 and r.min_clearance > 0.03
    assert r.final_goal_error < 0.2
    assert r.time < 200


def test_all_gates_passed_through_middle(nominal):
    assert all(g.passed for g in nominal.gates.values()) and len(nominal.gates) == 10
    for gid, g in nominal.gates.items():
        assert abs(g.lateral_offset) < 0.08, (gid, g.lateral_offset)
        assert g.free_margin > 0.02, (gid, g.free_margin)


def test_avoidance_affects_motion_and_speed_varies(nominal):
    r = nominal
    assert r.avoid_time > 1.0                       # status penghindaran benar-benar aktif
    speeds = [abs(t[4]) for t in r.traj if t[0] > 5]
    assert max(speeds) > 0.2 and min(speeds) < 0.12  # melambat di celah/tikungan, cepat di ruas bebas


def test_led_follows_blue_detection_only(nominal):
    r = nominal
    assert r.blue_seen and r.green_seen
    # LED menyala hanya jika biru terkonfirmasi dalam toleransi 1 s terakhir
    last_blue = -1e9
    on_time = 0
    for t, on, st, blue, green in r.led:
        if blue:
            last_blue = t
        if on:
            on_time += 1
            assert t - last_blue <= 1.0 + 0.11, f"LED menyala tanpa deteksi biru pada t={t}"
        else:
            assert not (blue and st != "FAILSAFE"), f"LED mati padahal biru terdeteksi t={t}"
    assert on_time > 5
    # saat HANYA hijau terdeteksi (sudah lewat toleransi), LED mati
    saw_green_only = False
    for i, (t, on, st, blue, green) in enumerate(r.led):
        if green and not blue and t - last_blue > 0 and not on:
            saw_green_only = True
    assert saw_green_only


@pytest.mark.parametrize("wheel_err,sep_err,seed", [((0.98, 1.02), 1.03, 3), ((1.03, 0.97), 0.97, 4)])
def test_robust_to_odometry_errors(field, wheel_err, sep_err, seed):
    r = run_sim(field, wheel_err=wheel_err, sep_err=sep_err, seed=seed, max_time=250)
    assert r.finished and r.collisions == 0 and all(g.passed for g in r.gates.values())


def test_without_scan_correction_odometry_drifts(field):
    """Pembanding: tanpa koreksi scan, galat odometri 3% membuat robot gagal/terjebak (alasan scan_localizer ada)."""
    r = run_sim(field, wheel_err=(1.03, 0.97), sep_err=0.97, seed=4, max_time=150, use_localizer=False)
    assert not (r.finished and r.collisions == 0 and all(g.passed for g in r.gates.values()))


def test_lidar_failure_triggers_safe_stop(field):
    r = run_sim(field, seed=2, max_time=60, lidar_fail_after=25.0)
    assert not r.finished
    after = [t for t in r.traj if t[0] > 28.0]
    assert after and max(abs(t[4]) for t in after) < 0.01          # robot berhenti total
    assert r.states[-1][2] == "SAFE_STOP" and r.states[-1][1] == "SAFE_STOP"


def test_camera_failure_turns_led_off(field):
    r = run_sim(field, seed=2, max_time=90, camera_fail_after=80.0)
    assert any(on for t, on, *_ in r.led if t < 80.0)             # LED sempat menyala sebelum kamera gagal
    late = [(t, on, st) for t, on, st, *_ in r.led if t > 81.5]
    assert late and all((not on) and st == "FAILSAFE" for t, on, st in late)


def test_larger_scale_still_works():
    f = load_field(scale=0.35)
    r = run_sim(f, seed=6, max_time=250)
    assert r.finished and r.collisions == 0
