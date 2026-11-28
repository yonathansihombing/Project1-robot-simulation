"""Geometri lapangan: memuat config/field.yaml (satuan gambar) dan mengubahnya ke meter.

Konvensi:
  * frame ``map`` = frame world Gazebo, origin di PUSAT lapangan, X ke kanan, Y ke atas.
  * world = (satuan - field_size/2) * field_scale  [meter].
  * field_scale = meter per satuan gambar. Gambar asli 30 satuan = 30 cm (scale 0.01) terlalu kecil untuk
    robot yang stabil, default proyek ini 0.30 (lapangan 9 x 9 m agar celah gerbang aman). Ubah lewat argumen launch/parameter.
"""
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import yaml

DEFAULT_SCALE = 0.46


def default_config_path(name: str = "field.yaml") -> Path:
    """Cari file konfigurasi: share dir hasil install, atau folder config pada source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory("project1_sim")) / "config" / name
        if p.exists():
            return p
    except Exception:  # noqa: BLE001 - ament tidak tersedia (mis. pengujian offline)
        pass
    return Path(__file__).resolve().parents[1] / "config" / name


@dataclass
class Gate:
    id: int
    left: Tuple[float, float]    # bola kiri terhadap arah gerak (hijau), meter
    right: Tuple[float, float]   # bola kanan terhadap arah gerak (merah), meter
    left_color: str
    right_color: str

    @property
    def center(self) -> Tuple[float, float]:
        return ((self.left[0] + self.right[0]) / 2.0, (self.left[1] + self.right[1]) / 2.0)

    @property
    def width(self) -> float:
        return math.hypot(self.left[0] - self.right[0], self.left[1] - self.right[1])


@dataclass
class Box:
    color: str
    x: float
    y: float
    size_x: float
    size_y: float
    yaw: float


class Field:
    """Seluruh elemen lapangan dalam meter (frame map)."""

    def __init__(self, raw: dict, scale: float = DEFAULT_SCALE, box_height: float = 0.08,
                 wall_height: float = 0.06):
        self.raw = raw
        self.scale = float(scale)
        self.size_units = float(raw["field_size_units"])
        self.size = self.size_units * self.scale
        self.ball_radius = raw["ball_diameter_units"] * self.scale / 2.0
        self.box_height = box_height
        self.wall_height = wall_height

        self.start = (*self.to_world(raw["start"]["x"], raw["start"]["y"]),
                      math.radians(raw["start"]["yaw_deg"]))
        self.finish = self.to_world(raw["finish"]["x"], raw["finish"]["y"])
        self.finish_tolerance = float(raw["finish"]["tolerance_m"])
        self.waypoints = [self.to_world(w[0], w[1]) for w in raw["waypoints"]]
        self.waypoint_gate = [int(w[2]) for w in raw["waypoints"]]
        self.gates: List[Gate] = [
            Gate(g["id"], self.to_world(g["left"]["x"], g["left"]["y"]),
                 self.to_world(g["right"]["x"], g["right"]["y"]), g["left"]["color"], g["right"]["color"])
            for g in raw["gates"]]
        self.boxes: List[Box] = [
            Box(b["color"], *self.to_world(b["x"], b["y"]), b["size_x"] * self.scale,
                b["size_y"] * self.scale, math.radians(b.get("yaw_deg", 0.0))) for b in raw["boxes"]]

    # ------------------------------------------------------------------ transformasi
    def to_world(self, ux: float, uy: float) -> Tuple[float, float]:
        h = self.size_units / 2.0
        return ((ux - h) * self.scale, (uy - h) * self.scale)

    # ------------------------------------------------------------------ rintangan
    def circles(self) -> List[Tuple[float, float, float]]:
        """Semua bola rintangan gerbang. (x, y, radius)."""
        out = []
        for g in self.gates:
            out.append((*g.left, self.ball_radius))
            out.append((*g.right, self.ball_radius))
        return out

    def rectangles(self) -> List[Box]:
        """Objek kotak misi yang tertangkap sensor jarak."""
        return list(self.boxes)

    def walls(self) -> List[Tuple[float, float, float, float]]:
        """Dinding batas lapangan sebagai segmen (x1, y1, x2, y2)."""
        h = self.size / 2.0
        return [(-h, -h, h, -h), (h, -h, h, h), (h, h, -h, h), (-h, h, -h, -h)]


def load_field(path: Optional[str] = None, scale: float = DEFAULT_SCALE, **kw) -> Field:
    p = Path(path) if path else default_config_path()
    with open(p, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    return Field(raw, scale=scale, **kw)
