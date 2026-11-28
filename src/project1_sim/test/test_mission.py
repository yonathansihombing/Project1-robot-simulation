from project1_sim.core.mission import (FINISHED, NAVIGATING, OBJECT_DETECTED, OBSTACLE_AVOIDANCE, SAFE_STOP, START,
                                       WAITING, GateTracker, MissionParams, MissionStateMachine)
from project1_sim.field import load_field

NONE = {"blue": False, "green": False}


def test_state_sequence():
    m = MissionStateMachine(MissionParams(ready_hold=1.0, start_delay=2.0, object_hold=1.0, avoid_hold=1.0))
    assert m.update(0.0, False, "IDLE", NONE) == WAITING and not m.enable
    assert m.update(0.5, True, "IDLE", NONE) == WAITING
    assert m.update(1.6, True, "IDLE", NONE) == START and not m.enable
    assert m.update(3.7, True, "IDLE", NONE) == NAVIGATING and m.enable
    assert m.update(4.0, True, "FOLLOWING", {"blue": True, "green": False}) == OBJECT_DETECTED
    assert m.object_color == "blue"
    assert m.update(4.5, True, "FOLLOWING", {"blue": False, "green": True}) == OBJECT_DETECTED and m.object_color == "green"
    assert m.update(6.0, True, "FOLLOWING", NONE) == NAVIGATING
    assert m.update(6.1, True, "AVOIDING", NONE) == OBSTACLE_AVOIDANCE
    assert m.update(6.6, True, "FOLLOWING", NONE) == OBSTACLE_AVOIDANCE        # ditahan agar tidak berkedip
    assert m.update(7.5, True, "FOLLOWING", NONE) == NAVIGATING
    assert m.update(8.0, True, "SAFE_STOP", NONE) == SAFE_STOP
    assert m.update(9.0, True, "FOLLOWING", NONE) == NAVIGATING
    assert m.update(10.0, True, "FINISHED", NONE) == FINISHED and not m.enable
    assert m.update(11.0, True, "FOLLOWING", NONE) == FINISHED                 # terkunci
    m.reset()
    assert m.state == WAITING


def test_not_ready_returns_to_waiting_before_start():
    m = MissionStateMachine(MissionParams(ready_hold=1.0, start_delay=2.0))
    m.update(0.0, True, "IDLE", NONE)
    m.update(1.2, True, "IDLE", NONE)
    assert m.state == START
    assert m.update(1.5, False, "IDLE", NONE) == WAITING


def test_gate_tracker_detects_forward_crossing_through_middle():
    f = load_field(scale=0.30)
    g = f.gates[3]                      # gerbang 4 (baris atas, arah +x)
    gt = GateTracker(f.gates, f.ball_radius, 0.075)
    cx, cy = g.center
    gt.update(cx - 0.3, cy)
    assert gt.update(cx + 0.3, cy) == [g.id]
    r = gt.results[g.id]
    assert r.passed and abs(r.lateral_offset) < 1e-6 and r.free_margin > 0


def test_gate_tracker_ignores_wrong_direction_and_outside_gap():
    f = load_field(scale=0.30)
    g = f.gates[3]
    cx, cy = g.center
    gt = GateTracker(f.gates, f.ball_radius, 0.075)
    gt.update(cx + 0.3, cy)
    assert gt.update(cx - 0.3, cy) == []                       # mundur melintasi garis
    gt2 = GateTracker(f.gates, f.ball_radius, 0.075)
    gt2.update(cx - 0.3, cy + 0.8)
    assert gt2.update(cx + 0.3, cy + 0.8) == []                # lewat di luar celah (melewati bola)
