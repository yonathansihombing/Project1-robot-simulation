"""Deteksi kotak biru dan hijau pada citra BGR dengan HSV + filter bentuk (OpenCV, tanpa ROS).

Bola hijau/biru (rintangan, bola dock) tidak boleh dianggap kotak, jadi selain warna dan luas minimum,
kontur harus 'berbentuk kotak': (extent >= min_extent) atau (bentuk lebar dengan extent >= min_extent_wide),
dan solidity tinggi. Lingkaran punya extent ~0.785 dan aspek ~1.0 sehingga ditolak.
"""
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


@dataclass
class DetectionParams:
    # HSV OpenCV: H 0-179, S/V 0-255
    blue_lower: Tuple[int, int, int] = (95, 110, 40)
    blue_upper: Tuple[int, int, int] = (130, 255, 255)
    green_lower: Tuple[int, int, int] = (40, 90, 40)
    green_upper: Tuple[int, int, int] = (85, 255, 255)
    min_area: float = 120.0          # luas minimum kontur [piksel]
    max_area_fraction: float = 0.6   # luas maksimum sbg fraksi citra (hindari seluruh layar)
    min_extent: float = 0.80         # luas kontur / luas bounding box (bentuk persegi panjang utuh)
    min_extent_wide: float = 0.55    # batas extent untuk bentuk lebar (aspek >= wide_aspect): kotak rendah tampak heksagon
    wide_aspect: float = 1.5         # rasio sisi bounding box yang dianggap 'lebar' (bola ~1.0 sehingga ditolak)
    min_solidity: float = 0.82       # luas kontur / luas convex hull
    min_aspect: float = 1.50        # objek kotak lapangan berbentuk persegi panjang; bola/gate hampir 1:1
    max_aspect: float = 8.0          # rasio sisi bounding box maksimum
    max_circularity: float = 0.72    # bola cenderung >0.85; kotak bersudut umumnya lebih rendah
    morph_kernel: int = 3            # kernel pembuka/penutup morfologi (piksel), 0 = nonaktif


@dataclass
class Detection:
    color: str
    area: float
    cx: float
    cy: float
    x: int
    y: int
    w: int
    h: int
    cx_norm: float = 0.0   # -1 (kiri) .. +1 (kanan)
    cy_norm: float = 0.0


def _color_mask(hsv, lo, hi, k):
    m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    if k and k > 0:
        ker = np.ones((k, k), np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, ker)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, ker)
    return m


def detect_boxes(bgr: np.ndarray, p: Optional[DetectionParams] = None) -> Dict[str, List[Detection]]:
    """Kembalikan {'blue': [...], 'green': [...]} (terurut dari luas terbesar)."""
    p = p or DetectionParams()
    h_img, w_img = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    out: Dict[str, List[Detection]] = {"blue": [], "green": []}
    for color, lo, hi in (("blue", p.blue_lower, p.blue_upper), ("green", p.green_lower, p.green_upper)):
        mask = _color_mask(hsv, lo, hi, p.morph_kernel)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = cv2.contourArea(c)
            if area < p.min_area or area > p.max_area_fraction * w_img * h_img:
                continue
            x, y, w, h = cv2.boundingRect(c)
            if w == 0 or h == 0:
                continue
            extent = area / float(w * h)
            hull = cv2.contourArea(cv2.convexHull(c))
            solidity = area / hull if hull > 0 else 0.0
            aspect = max(w / h, h / w)
            # Reject round/oval objects using contour geometry, not color alone.
            # Boxes under perspective may have 4-6 corners; circles normally
            # approximate to many more vertices and must never trigger an LED.
            perimeter = cv2.arcLength(c, True)
            circularity = (4.0 * np.pi * area / (perimeter * perimeter)) if perimeter > 0 else 1.0
            # Gunakan epsilon lebih ketat: kontur bola yang terlihat agak kotak
            # pada resolusi rendah biasanya tetap menghasilkan banyak vertex.
            approx = cv2.approxPolyDP(c, 0.015 * perimeter, True) if perimeter > 0 else []
            polygon_vertices = len(approx)
            polygon_area = cv2.contourArea(approx) if polygon_vertices >= 3 else 0.0
            polygon_fill = area / polygon_area if polygon_area > 0 else 0.0
            # Box boleh tampak sebagai 4-6 vertex akibat perspektif, tetapi lingkaran
            # / oval ditolak bila kontur tidak membentuk poligon bersudut yang jelas.
            polygon_ok = (4 <= polygon_vertices <= 6
                          and cv2.isContourConvex(approx)
                          and 0.92 <= polygon_fill <= 1.05)
            shape_ok = extent >= p.min_extent or (aspect >= p.wide_aspect and extent >= p.min_extent_wide)
            if (not polygon_ok or not shape_ok or solidity < p.min_solidity
                    or aspect < p.min_aspect or aspect > p.max_aspect
                    or circularity > p.max_circularity):
                continue
            m = cv2.moments(c)
            cx = m["m10"] / m["m00"] if m["m00"] else x + w / 2.0
            cy = m["m01"] / m["m00"] if m["m00"] else y + h / 2.0
            out[color].append(Detection(color, float(area), float(cx), float(cy), x, y, w, h,
                                        (cx - w_img / 2.0) / (w_img / 2.0), (cy - h_img / 2.0) / (h_img / 2.0)))
        out[color].sort(key=lambda d: d.area, reverse=True)
    return out


class DetectionTracker:
    """Konfirmasi deteksi: sebuah warna dianggap 'confirmed' setelah terlihat ``confirm_frames`` frame berturut-turut."""

    def __init__(self, confirm_frames: int = 2):
        self.n = max(1, int(confirm_frames))
        self.count = {"blue": 0, "green": 0}

    def reset(self):
        self.count = {"blue": 0, "green": 0}

    def update(self, dets: Dict[str, List[Detection]]) -> Dict[str, bool]:
        res = {}
        for color in ("blue", "green"):
            self.count[color] = self.count[color] + 1 if dets.get(color) else 0
            res[color] = self.count[color] >= self.n
        return res


def annotate(bgr: np.ndarray, dets: Dict[str, List[Detection]], confirmed: Dict[str, bool]) -> np.ndarray:
    img = bgr.copy()
    colors = {"blue": (255, 80, 0), "green": (0, 220, 0)}
    for color, lst in dets.items():
        for d in lst:
            cv2.rectangle(img, (d.x, d.y), (d.x + d.w, d.y + d.h), colors[color], 2)
            cv2.putText(img, f"{color.upper()} {int(d.area)}{'' if confirmed.get(color) else '?'}",
                        (d.x, max(12, d.y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colors[color], 1)
    return img
