"""Perhitungan encoder dan odometri differential drive (murni Python, tanpa ROS).

Konvensi: sudut roda positif = roda berputar maju (robot bergerak ke +x base_link).
"""
import math
from dataclasses import dataclass


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class OdomState:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0          # kecepatan linear [m/s]
    w: float = 0.0          # kecepatan sudut [rad/s]
    left_rad_s: float = 0.0
    right_rad_s: float = 0.0
    left_ticks: int = 0
    right_ticks: int = 0


class EncoderOdometry:
    """Mengubah sudut roda -> tick encoder -> kecepatan roda -> pose (x, y, yaw)."""

    def __init__(self, wheel_radius: float, wheel_separation: float, ticks_per_rev: int):
        if wheel_radius <= 0 or wheel_separation <= 0 or ticks_per_rev <= 0:
            raise ValueError("wheel_radius, wheel_separation, ticks_per_rev harus > 0")
        self.r = wheel_radius
        self.b = wheel_separation
        self.tpr = ticks_per_rev
        self.reset()

    def reset(self) -> None:
        self.state = OdomState()
        self._prev = None  # (left_ticks, right_ticks)

    def set_yaw(self, yaw: float) -> None:
        """Koreksi / fusi sudut heading dari sensor IMU / kompas."""
        self.state.yaw = normalize_angle(yaw)


    # ---- encoder
    def angle_to_ticks(self, angle_rad: float) -> int:
        """Tick kumulatif (terkuantisasi) dari sudut roda kumulatif."""
        return int(math.floor(angle_rad / (2.0 * math.pi) * self.tpr))

    def ticks_to_dist(self, ticks: int) -> float:
        return ticks / self.tpr * 2.0 * math.pi * self.r

    # ---- odometri
    def update(self, left_ticks: int, right_ticks: int, dt: float) -> OdomState:
        s = self.state
        s.left_ticks, s.right_ticks = left_ticks, right_ticks
        if self._prev is None:
            self._prev = (left_ticks, right_ticks)
            return s
        dl = self.ticks_to_dist(left_ticks - self._prev[0])
        dr = self.ticks_to_dist(right_ticks - self._prev[1])
        self._prev = (left_ticks, right_ticks)
        d = (dl + dr) / 2.0
        dth = (dr - dl) / self.b
        # integrasi titik-tengah (midpoint)
        s.x += d * math.cos(s.yaw + dth / 2.0)
        s.y += d * math.sin(s.yaw + dth / 2.0)
        s.yaw = normalize_angle(s.yaw + dth)
        if dt > 1e-6:
            s.v = d / dt
            s.w = dth / dt
            s.left_rad_s = dl / self.r / dt
            s.right_rad_s = dr / self.r / dt
        return s
