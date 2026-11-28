"""Pemrosesan sensor jarak (LaserScan) menjadi titik rintangan pada frame base_link (murni Python/numpy)."""
import math
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np


@dataclass
class ScanParams:
    mount_x: float = 0.115       # posisi sensor jarak pada base_link [m] (harus sama dengan URDF)
    mount_y: float = 0.0
    mount_yaw: float = 0.0
    use_range: float = 1.0       # hanya titik dengan jarak <= nilai ini yang dipakai navigasi [m]
    cluster_gap: float = 0.08    # jarak antar titik berurutan agar dianggap satu objek [m]
    min_valid_fraction: float = 0.5   # minimal sampel sah (angka terhingga atau +inf) agar scan dianggap valid
    max_range_margin: float = 0.01


def scan_to_points(ranges, angle_min: float, angle_increment: float, range_min: float, range_max: float,
                   p: ScanParams) -> Tuple[np.ndarray, bool, float]:
    """Kembalikan (titik Nx2 pada base_link, valid, fraksi_sampel_sah).

    Sampel +inf = tidak ada objek (sah). NaN atau jarak negatif = sampel rusak (tidak sah).
    """
    r = np.asarray(ranges, dtype=float)
    if r.size == 0:
        return np.zeros((0, 2)), False, 0.0
    sound = ~np.isnan(r) & (r >= 0.0)
    frac = float(np.count_nonzero(sound)) / r.size
    valid = frac >= p.min_valid_fraction
    ang = angle_min + angle_increment * np.arange(r.size)
    hit = sound & np.isfinite(r) & (r > range_min) & (r < range_max - p.max_range_margin) & (r <= p.use_range)
    rr, aa = r[hit], ang[hit]
    sx = rr * np.cos(aa)
    sy = rr * np.sin(aa)
    c, s = math.cos(p.mount_yaw), math.sin(p.mount_yaw)
    bx = p.mount_x + c * sx - s * sy
    by = p.mount_y + s * sx + c * sy
    return np.stack([bx, by], axis=1), valid, frac


def cluster_points(points: np.ndarray, gap: float) -> List[np.ndarray]:
    """Kelompokkan titik berurutan (urutan sudut scan) berdasarkan jarak antar titik."""
    if len(points) == 0:
        return []
    groups, cur = [], [points[0]]
    for q in points[1:]:
        if np.hypot(*(q - cur[-1])) <= gap:
            cur.append(q)
        else:
            groups.append(np.array(cur))
            cur = [q]
    groups.append(np.array(cur))
    return groups


def closest_point_on_footprint(px: float, py: float, hl: float, hw: float) -> Tuple[float, float]:
    return (min(max(px, -hl), hl), min(max(py, -hw), hw))


def footprint_clearance(px: float, py: float, hl: float, hw: float) -> float:
    cx, cy = closest_point_on_footprint(px, py, hl, hw)
    return math.hypot(px - cx, py - cy)
