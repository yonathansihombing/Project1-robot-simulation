"""Navigasi waypoint + penghindaran rintangan berbasis sensor jarak (murni Python, tanpa ROS).

Pendekatan:
  * Pure-pursuit pada polyline waypoint (target = titik pada jalur sejauh ``lookahead`` di depan posisi terdekat).
  * Medan potensial: setiap objek (klaster titik sensor jarak) mendorong robot menjauh sesuai kedekatan
    badan robot ke objek. Dorongan ini DIJUMLAHKAN dengan arah ke target, sehingga:
      - rintangan benar-benar mengubah heading dan kecepatan robot,
      - pada gerbang (dua bola di kiri-kanan) dorongan kiri-kanan saling meniadakan -> robot terpusat di tengah.
  * Kecepatan diturunkan saat mendekati rintangan, tikungan, dan saat melewati celah sempit.
  * Mekanisme aman: data sensor tidak valid -> berhenti (SAFE_STOP); terjebak lama -> FAULT (terkunci).
"""
import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

from .obstacles import cluster_points, closest_point_on_footprint, footprint_clearance

IDLE, FOLLOWING, AVOIDING, SAFE_STOP, FAULT, FINISHED = "IDLE", "FOLLOWING", "AVOIDING", "SAFE_STOP", "FAULT", "FINISHED"


@dataclass
class NavParams:
    max_v: float = 0.30
    min_v: float = 0.06
    max_w: float = 2.0
    lookahead: float = 0.35
    k_heading: float = 2.0
    half_length: float = 0.10        # setengah panjang badan (footprint persegi panjang) [m]
    half_width: float = 0.085        # setengah lebar termasuk roda + margin 1 cm [m]
    influence: float = 0.22          # clearance badan->objek di bawah nilai ini mulai menolak [m]
    k_rep: float = 0.03
    rep_max: float = 3.0
    tangent_bias: float = 0.25       # rotasi vektor tolak (rad) untuk memecah simetri saat rintangan tepat di depan
    d_slow: float = 0.45             # clearance depan untuk mulai melambat [m]
    d_stop: float = 0.04             # clearance depan: berhenti maju [m]
    front_extra: float = 0.02        # lebar koridor depan = half_width + front_extra
    gap_slow_clearance: float = 0.12  # clearance minimum (semua arah) untuk faktor lambat di celah sempit
    cluster_gap: float = 0.08
    finish_tolerance: float = 0.12
    blocked_timeout: float = 10.0
    max_accel: float = 0.8           # [m/s^2]
    max_decel: float = 2.5
    max_alpha: float = 8.0           # [rad/s^2]
    curve_gain: float = 1.2


@dataclass
class NavCommand:
    v: float = 0.0
    w: float = 0.0
    state: str = IDLE
    wp_index: int = 0
    progress: float = 0.0            # 0..1 sepanjang jalur
    cross_track: float = 0.0
    min_clearance: float = float("inf")
    front_clearance: float = float("inf")
    repulsion: float = 0.0
    fault: str = ""


class WaypointPath:
    def __init__(self, pts: Sequence[Tuple[float, float]]):
        self.pts = np.asarray(pts, dtype=float)
        seg = np.hypot(*np.diff(self.pts, axis=0).T)
        self.S = np.concatenate([[0.0], np.cumsum(seg)])
        self.length = float(self.S[-1])
        self.seg_idx = 0

    def reset(self):
        self.seg_idx = 0

    def closest(self, x: float, y: float, window: int = 25) -> Tuple[float, float]:
        """(s_terdekat, jarak_lateral). Pencarian monoton maju (tidak melompat ke bagian lain loop)."""
        lo = max(self.seg_idx - 1, 0)
        hi = min(self.seg_idx + window, len(self.pts) - 2)
        best = (1e9, lo, 0.0)
        for i in range(lo, hi + 1):
            a, b = self.pts[i], self.pts[i + 1]
            d = b - a
            L2 = float(d @ d)
            t = 0.0 if L2 < 1e-12 else min(max(((x - a[0]) * d[0] + (y - a[1]) * d[1]) / L2, 0.0), 1.0)
            q = a + t * d
            dist = math.hypot(x - q[0], y - q[1])
            if dist < best[0]:
                best = (dist, i, t)
        dist, i, t = best
        self.seg_idx = i
        return float(self.S[i] + t * (self.S[i + 1] - self.S[i])), dist

    def point_at(self, s: float) -> Tuple[float, float]:
        s = min(max(s, 0.0), self.length)
        i = int(np.searchsorted(self.S, s, side="right") - 1)
        i = min(max(i, 0), len(self.pts) - 2)
        seg = self.S[i + 1] - self.S[i]
        t = 0.0 if seg < 1e-9 else (s - self.S[i]) / seg
        q = self.pts[i] + t * (self.pts[i + 1] - self.pts[i])
        return float(q[0]), float(q[1])


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class PathFollower:
    def __init__(self, waypoints: Sequence[Tuple[float, float]], params: Optional[NavParams] = None):
        self.p = params or NavParams()
        self.path = WaypointPath(waypoints)
        self.goal = tuple(self.path.pts[-1])
        self.reset()

    def reset(self) -> None:
        self.path.reset()
        self.v_prev = 0.0
        self.w_prev = 0.0
        self.finished = False
        self.fault = ""
        self.best_s = 0.0
        self.progress_t: Optional[float] = None

    # -------------------------------------------------------------------------------------------
    def step(self, now: float, dt: float, pose: Tuple[float, float, float], obstacles: np.ndarray,
             sensors_valid: bool, enabled: bool = True) -> NavCommand:
        """pose = (x, y, yaw) pada frame map; obstacles = titik Nx2 pada base_link."""
        p = self.p
        x, y, yaw = pose
        s_c, cte = self.path.closest(x, y)
        cmd = NavCommand(progress=s_c / max(self.path.length, 1e-6), cross_track=cte,
                         wp_index=int(self.path.seg_idx))
        if self.finished:
            cmd.state, cmd.progress = FINISHED, 1.0
            return self._out(cmd, 0.0, 0.0, dt, force=True)
        if self.fault:
            cmd.state, cmd.fault = FAULT, self.fault
            return self._out(cmd, 0.0, 0.0, dt, force=True)
        if not enabled:
            self.progress_t = None
            cmd.state = IDLE
            return self._out(cmd, 0.0, 0.0, dt, force=True)
        if not sensors_valid:
            self.progress_t = None
            cmd.state, cmd.fault = SAFE_STOP, "sensor jarak tidak valid"
            return self._out(cmd, 0.0, 0.0, dt, force=True)

        # selesai?
        dist_goal = math.hypot(self.goal[0] - x, self.goal[1] - y)
        if dist_goal < p.finish_tolerance or s_c >= self.path.length - 0.02:
            self.finished = True
            cmd.state, cmd.progress = FINISHED, 1.0
            return self._out(cmd, 0.0, 0.0, dt, force=True)

        # target pure-pursuit pada frame robot
        tx, ty = self.path.point_at(s_c + p.lookahead)
        dx, dy = tx - x, ty - y
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        alpha = math.atan2(ly, lx)
        attract = np.array([math.cos(alpha), math.sin(alpha)])

        # medan potensial dari klaster rintangan
        force = np.zeros(2)
        c_min = float("inf")
        c_front = float("inf")
        corridor = p.half_width + p.front_extra
        if len(obstacles):
            for grp in cluster_points(obstacles, p.cluster_gap):
                cl = [footprint_clearance(q[0], q[1], p.half_length, p.half_width) for q in grp]
                k = int(np.argmin(cl))
                cm = cl[k]
                q = grp[k]
                c_min = min(c_min, cm)
                if cm < p.influence:
                    cx, cy = closest_point_on_footprint(q[0], q[1], p.half_length, p.half_width)
                    away = np.array([cx - q[0], cy - q[1]])
                    n = np.hypot(*away)
                    away = np.array([-q[0], -q[1]]) / max(np.hypot(*q), 1e-6) if n < 1e-6 else away / n
                    mag = p.k_rep * (1.0 / max(cm, 0.01) - 1.0 / p.influence)
                    force += mag * away
            fr = obstacles[(obstacles[:, 0] > 0.0) & (np.abs(obstacles[:, 1]) < corridor)]
            if len(fr):
                c_front = float(np.min(fr[:, 0]) - p.half_length)
        fn = float(np.hypot(*force))
        if fn > p.rep_max:
            force *= p.rep_max / fn
        rb = p.tangent_bias
        force = np.array([math.cos(rb) * force[0] - math.sin(rb) * force[1],
                          math.sin(rb) * force[0] + math.cos(rb) * force[1]])
        desired = attract + force
        theta_e = math.atan2(desired[1], desired[0]) if np.hypot(*desired) > 1e-6 else alpha

        w = float(np.clip(p.k_heading * theta_e, -p.max_w, p.max_w))
        v = p.max_v * max(0.0, math.cos(theta_e))
        v /= (1.0 + p.curve_gain * abs(theta_e))
        if c_front < p.d_slow:
            f = (c_front - p.d_stop) / max(p.d_slow - p.d_stop, 1e-6)
            v *= min(max(f, 0.0), 1.0)
        if c_min < float("inf"):
            v *= min(max((c_min - 0.02) / max(p.gap_slow_clearance, 1e-6), 0.4), 1.0)
        if c_front > p.d_stop and v < p.min_v and abs(theta_e) < math.radians(80):
            v = p.min_v
        if c_front <= p.d_stop:
            v = 0.0

        cmd.min_clearance, cmd.front_clearance = c_min, c_front
        cmd.repulsion = float(np.hypot(*force))
        avoiding = cmd.repulsion > 0.25 or c_front < p.d_slow
        cmd.state = AVOIDING if avoiding else FOLLOWING

        # terjebak? (tidak ada kemajuan sepanjang jalur selama blocked_timeout)
        if s_c > self.best_s + 0.03 or self.progress_t is None:
            self.best_s, self.progress_t = max(s_c, self.best_s), now
        elif now - self.progress_t > p.blocked_timeout:
            self.fault = "jalur tidak dapat dilalui (terjebak)"
            cmd.state, cmd.fault = FAULT, self.fault
            return self._out(cmd, 0.0, 0.0, dt, force=True)
        return self._out(cmd, v, w, dt)

    def _out(self, cmd: NavCommand, v: float, w: float, dt: float, force: bool = False) -> NavCommand:
        p = self.p
        if force:
            self.v_prev = self.w_prev = 0.0
            cmd.v = cmd.w = 0.0
            return cmd
        dv = v - self.v_prev
        dv = min(dv, p.max_accel * dt) if dv > 0 else max(dv, -p.max_decel * dt)
        dw = float(np.clip(w - self.w_prev, -p.max_alpha * dt, p.max_alpha * dt))
        self.v_prev += dv
        self.w_prev += dw
        cmd.v, cmd.w = self.v_prev, self.w_prev
        return cmd
