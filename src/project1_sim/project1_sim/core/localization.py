"""Koreksi pose odometri dengan pencocokan scan sensor jarak ke peta lapangan yang diketahui (ICP titik-ke-fitur).

Odometri encoder pasti drift (slip roda, galat diameter/jarak roda). Karena geometri lapangan diketahui
(bola, kotak, dinding), setiap scan dipakai untuk mengoreksi transformasi map->odom secara halus
(dibatasi per langkah, hanya jika kualitas pencocokan cukup). Murni numpy, tanpa ROS.
"""
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass
class MatchParams:
    gate: float = 0.12            # jarak maks titik ke fitur agar dianggap inlier [m]
    iterations: int = 6
    min_inliers: int = 10
    min_inlier_fraction: float = 0.5
    max_rms: float = 0.035
    max_step_xy: float = 0.05     # batas koreksi per update [m]
    max_step_yaw: float = 0.05    # [rad]
    gain: float = 0.6             # redaman koreksi


def _rot(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


class ScanMatcher:
    def __init__(self, circles: Sequence[Tuple[float, float, float]], segments: Sequence[Tuple[float, float, float, float]],
                 params: Optional[MatchParams] = None):
        self.p = params or MatchParams()
        self.C = np.array([[c[0], c[1]] for c in circles]) if len(circles) else np.zeros((0, 2))
        self.R = np.array([c[2] for c in circles]) if len(circles) else np.zeros(0)
        self.S = np.array(segments, dtype=float).reshape(-1, 4)

    @staticmethod
    def segments_from(rects, walls) -> List[Tuple[float, float, float, float]]:
        segs = list(walls)
        for b in rects:
            c, s = math.cos(b.yaw), math.sin(b.yaw)
            corners = []
            for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                lx, ly = sx * b.size_x / 2, sy * b.size_y / 2
                corners.append((b.x + c * lx - s * ly, b.y + s * lx + c * ly))
            for i in range(4):
                segs.append((*corners[i], *corners[(i + 1) % 4]))
        return segs

    def _nearest(self, P: np.ndarray):
        """Titik terdekat pada fitur peta untuk tiap titik P (Nx2) -> (Q Nx2, jarak N)."""
        N = len(P)
        best_d = np.full(N, np.inf)
        best_q = np.zeros((N, 2))
        if len(self.C):
            diff = P[:, None, :] - self.C[None, :, :]
            dist = np.hypot(diff[..., 0], diff[..., 1])
            surf = np.abs(dist - self.R[None, :])
            k = np.argmin(surf, axis=1)
            idx = np.arange(N)
            d = surf[idx, k]
            dirv = diff[idx, k] / np.maximum(dist[idx, k], 1e-9)[:, None]
            q = self.C[k] + dirv * self.R[k][:, None]
            m = d < best_d
            best_d[m], best_q[m] = d[m], q[m]
        if len(self.S):
            a = self.S[:, 0:2]
            b = self.S[:, 2:4]
            ab = b - a
            L2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
            t = ((P[:, None, :] - a[None]) * ab[None]).sum(axis=2) / L2[None]
            t = np.clip(t, 0.0, 1.0)
            q = a[None] + t[..., None] * ab[None]
            d = np.hypot(*(P[:, None, :] - q).transpose(2, 0, 1))
            k = np.argmin(d, axis=1)
            idx = np.arange(N)
            dm = d[idx, k]
            m = dm < best_d
            best_d[m], best_q[m] = dm[m], q[idx, k][m]
        return best_q, best_d

    def match(self, pose: Tuple[float, float, float], pts_base: np.ndarray):
        """Kembalikan (pose_baru, info). pts_base = titik scan Nx2 pada frame base_link."""
        p = self.p
        x, y, th = pose
        info = {"ok": False, "inliers": 0, "fraction": 0.0, "rms": 0.0}
        if len(pts_base) < p.min_inliers:
            return pose, info
        cur = np.array([x, y]), th
        pos, ang = cur
        for _ in range(p.iterations):
            P = (_rot(ang) @ pts_base.T).T + pos
            Q, d = self._nearest(P)
            inl = d < p.gate
            n = int(inl.sum())
            if n < p.min_inliers:
                return pose, info
            Pi, Qi = P[inl], Q[inl]
            mp, mq = Pi.mean(axis=0), Qi.mean(axis=0)
            H = (Pi - mp).T @ (Qi - mq)
            delta = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
            t = mq - _rot(delta) @ mp
            pos = _rot(delta) @ pos + t
            ang = ang + delta
        P = (_rot(ang) @ pts_base.T).T + pos
        Q, d = self._nearest(P)
        inl = d < p.gate
        n = int(inl.sum())
        rms = float(np.sqrt(np.mean(d[inl] ** 2))) if n else 1e9
        frac = n / len(pts_base)
        info.update(inliers=n, fraction=frac, rms=rms)
        if n < p.min_inliers or frac < p.min_inlier_fraction or rms > p.max_rms:
            return pose, info
        dxy = pos - np.array([x, y])
        dth = math.atan2(math.sin(ang - th), math.cos(ang - th))
        dxy = dxy * p.gain
        dth = dth * p.gain
        nxy = np.hypot(*dxy)
        if nxy > p.max_step_xy:
            dxy *= p.max_step_xy / nxy
        dth = max(-p.max_step_yaw, min(p.max_step_yaw, dth))
        info["ok"] = True
        return (x + float(dxy[0]), y + float(dxy[1]), th + dth), info


class PoseCorrector:
    """Menjaga koreksi map->odom: pose_map = Tcorr o (start o odom)."""

    def __init__(self, matcher: ScanMatcher, start: Tuple[float, float, float]):
        self.m = matcher
        self.start = start
        self.reset()

    def reset(self):
        self.delta = 0.0
        self.t = np.zeros(2)
        self.last_info = {}

    def raw_map_pose(self, odom_x: float, odom_y: float, odom_yaw: float):
        sx, sy, sth = self.start
        r = _rot(sth) @ np.array([odom_x, odom_y]) + np.array([sx, sy])
        return float(r[0]), float(r[1]), sth + odom_yaw

    def apply(self, raw) -> Tuple[float, float, float]:
        p = _rot(self.delta) @ np.array(raw[:2]) + self.t
        return float(p[0]), float(p[1]), math.atan2(math.sin(raw[2] + self.delta), math.cos(raw[2] + self.delta))

    def update(self, raw, pts_base: np.ndarray):
        cur = self.apply(raw)
        new, info = self.m.match(cur, pts_base)
        self.last_info = info
        if info["ok"]:
            self.delta = new[2] - raw[2]
            self.t = np.array(new[:2]) - _rot(self.delta) @ np.array(raw[:2])
        return self.apply(raw), info

    def map_to_odom(self):
        """Transformasi map->odom (x, y, yaw) = Tcorr o start."""
        sx, sy, sth = self.start
        p = _rot(self.delta) @ np.array([sx, sy]) + self.t
        return float(p[0]), float(p[1]), sth + self.delta
