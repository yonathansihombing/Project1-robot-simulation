"""Logika misi: pelacak gerbang dan mesin status misi (murni Python, waktu diinjeksikan)."""
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

WAITING, START, NAVIGATING, OBSTACLE_AVOIDANCE, OBJECT_DETECTED, SAFE_STOP, FINISHED = (
    "WAITING", "START", "NAVIGATING", "OBSTACLE_AVOIDANCE", "OBJECT_DETECTED", "SAFE_STOP", "FINISHED")


@dataclass
class GateResult:
    passed: bool = False
    lateral_offset: float = 0.0     # dari titik tengah gerbang [m], + ke arah bola kanan
    free_margin: float = 0.0        # sisa celah antara badan robot dan bola terdekat [m] (< 0 = menyentuh)


class GateTracker:
    """Mendeteksi robot melintasi garis antar dua bola gerbang (arah maju) dan menilai posisi lintasan."""

    def __init__(self, gates, ball_radius: float, robot_half_width: float):
        self.gates = gates
        self.ball_r = ball_radius
        self.half_w = robot_half_width
        self.results: Dict[int, GateResult] = {g.id: GateResult() for g in gates}
        self._prev: Optional[Tuple[float, float]] = None

    def reset(self):
        self.results = {g.id: GateResult() for g in self.gates}
        self._prev = None

    @property
    def passed_count(self) -> int:
        return sum(1 for r in self.results.values() if r.passed)

    def update(self, x: float, y: float) -> List[int]:
        newly = []
        if self._prev is not None:
            px, py = self._prev
            for g in self.gates:
                res = self.results[g.id]
                if res.passed:
                    continue
                lx, ly = g.left
                rx, ry = g.right
                ux, uy = rx - lx, ry - ly            # kiri -> kanan (arah gerak)
                w = math.hypot(ux, uy)
                uh = (ux / w, uy / w)
                nx, ny = -uh[1], uh[0]               # arah maju = rot +90 deg dari (kanan - kiri)
                cx, cy = g.center
                sd0 = (px - cx) * nx + (py - cy) * ny
                sd1 = (x - cx) * nx + (y - cy) * ny
                if sd0 < 0.0 <= sd1:
                    t = sd0 / (sd0 - sd1) if sd0 != sd1 else 0.0
                    qx, qy = px + t * (x - px), py + t * (y - py)
                    lat = (qx - cx) * uh[0] + (qy - cy) * uh[1]
                    if abs(lat) <= w / 2.0:
                        res.passed = True
                        res.lateral_offset = lat
                        res.free_margin = (w / 2.0 - abs(lat)) - self.ball_r - self.half_w
                        newly.append(g.id)
        self._prev = (x, y)
        return newly


@dataclass
class MissionParams:
    ready_hold: float = 1.0        # sensor harus siap selama ini sebelum START [s]
    start_delay: float = 2.0       # jeda status START sebelum bergerak [s]
    object_hold: float = 1.0       # lama status OBJECT_DETECTED ditahan setelah deteksi [s]
    avoid_hold: float = 1.0        # lama minimum status OBSTACLE_AVOIDANCE (hindari kedip status) [s]


class MissionStateMachine:
    def __init__(self, params: Optional[MissionParams] = None):
        self.p = params or MissionParams()
        self.reset()

    def reset(self):
        self.state = WAITING
        self._ready_since: Optional[float] = None
        self._start_at: Optional[float] = None
        self._last_object: Optional[float] = None
        self._last_avoid: Optional[float] = None
        self.object_color = ""
        self.enable = False

    def update(self, now: float, ready: bool, nav_state: str, confirmed_colors: Dict[str, bool]) -> str:
        if self.state == FINISHED:
            self.enable = False
            return self.state
        if nav_state == "FINISHED":
            self.state, self.enable = FINISHED, False
            return self.state

        if self.state in (WAITING, START):
            if not ready:
                self.state, self._ready_since, self._start_at = WAITING, None, None
                return self.state
            if self._ready_since is None:
                self._ready_since = now
            if self.state == WAITING and now - self._ready_since >= self.p.ready_hold:
                self.state, self._start_at = START, now
            if self.state == START and now - self._start_at >= self.p.start_delay:
                self.state = NAVIGATING
            self.enable = self.state == NAVIGATING
            if self.state != NAVIGATING:
                return self.state

        self.enable = True
        if confirmed_colors.get("blue"):
            self._last_object, self.object_color = now, "blue"
        elif confirmed_colors.get("green"):
            self._last_object, self.object_color = now, "green"
        object_active = self._last_object is not None and (now - self._last_object) <= self.p.object_hold

        if nav_state == "AVOIDING":
            self._last_avoid = now
        avoid_active = self._last_avoid is not None and (now - self._last_avoid) <= self.p.avoid_hold
        if nav_state in ("SAFE_STOP", "FAULT"):
            self.state = SAFE_STOP
        elif avoid_active:
            self.state = OBSTACLE_AVOIDANCE
        elif object_active:
            self.state = OBJECT_DETECTED
        else:
            self.state = NAVIGATING
        return self.state
