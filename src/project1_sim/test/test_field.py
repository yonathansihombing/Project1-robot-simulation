import math
from project1_sim.field import load_field


def test_counts_and_orientation():
    f = load_field(scale=0.30)
    assert len(f.gates) == 10
    assert len(f.circles()) == 20              # 10 pasang bola gerbang; dock dihapus
    assert {b.color for b in f.boxes} == {"blue", "green"}
    assert abs(f.size - 9.0) < 1e-9
    assert abs(f.start[2] - math.pi / 2) < 1e-9        # START menghadap ke atas (panah pada gambar)
    # START di kiri-bawah, FINISH juga di dekat dock (kiri-bawah) seperti pada gambar
    assert f.start[0] < 0 and f.start[1] < 0 and f.finish[0] < 0 and f.finish[1] < 0


def test_gate_widths_match_figure():
    f = load_field(scale=1.0)   # 1 satuan = 1 m -> lebar gerbang = jarak antar bola dalam satuan gambar
    for g in f.gates:
        assert 3.8 < g.width < 4.2, (g.id, g.width)


def test_scale_changes_size_not_shape():
    a, b = load_field(scale=0.2), load_field(scale=0.4)
    for (xa, ya), (xb, yb) in zip(a.waypoints, b.waypoints):
        assert abs(xb - 2 * xa) < 1e-9 and abs(yb - 2 * ya) < 1e-9


def test_waypoints_pass_gate_centres():
    f = load_field(scale=0.30)
    centres = {g.id: g.center for g in f.gates}
    marked = {gid: f.waypoints[i] for i, gid in enumerate(f.waypoint_gate) if gid}
    assert set(marked) == set(centres)
    for gid, p in marked.items():
        assert math.hypot(p[0] - centres[gid][0], p[1] - centres[gid][1]) < 1e-2
    # gerbang dilewati berurutan sepanjang jalur
    order = [gid for gid in f.waypoint_gate if gid]
    assert order == sorted(order)


def test_everything_inside_field():
    f = load_field(scale=0.30)
    h = f.size / 2
    for x, y, r in f.circles():
        assert abs(x) + r < h and abs(y) + r < h
    for x, y in f.waypoints:
        assert abs(x) < h and abs(y) < h
