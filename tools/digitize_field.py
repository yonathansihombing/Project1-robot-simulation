#!/usr/bin/env python3
"""Digitalisasi bagian KANAN lapangan dari gambar referensi (Gambar 1. Lintasan ASV, Panduan KKI 2026).

Keluaran: src/project1_sim/config/field.yaml (koordinat dalam 'satuan gambar'; lapangan 30 x 30 satuan,
origin = pojok kiri-bawah bagian kanan lapangan, sumbu X ke kanan, sumbu Y ke atas).

Garis lintasan hitam diekstrak otomatis (threshold + skeletonize) dari gambar. Posisi bola, kotak, dock
diukur dari gambar yang sama (komponen terhubung, lihat docs/reference/). Waypoint dibuat dari garis
lintasan lalu 'diselaraskan' ke titik tengah tiap gerbang (pasangan bola) agar robot melewati bagian
tengah gerbang.

Pemakaian (butuh numpy, scipy, scikit-image, pillow, pyyaml), dari root workspace:
    python3 tools/digitize_field.py docs/reference/figure_asv_track_from_pdf.png
"""
import sys
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage as ndi
from scipy.ndimage import gaussian_filter1d
from skimage.morphology import skeletonize

# Frame bagian kanan pada gambar PDF (1170x946 px): 30 satuan = 524.5 px
X0, Y0, U = 539.5, 777.0, 524.5 / 30.0
BALL_D = 0.74  # diameter bola (satuan), diukur dari gambar

# --- Hasil pengukuran gambar (satuan gambar) -------------------------------------------------------
# Urutan gerbang = urutan dilewati robot: sisi kiri naik, sisi atas ke kanan, sisi kanan turun.
# 'left'/'right' = kiri/kanan terhadap ARAH GERAK robot. Gambar hanya memberi label baris atas
# (Hijau di atas, Merah di bawah => hijau di kiri arah gerak). Aturan yang sama dipakai semua pasangan.
GATES = [
    (1, (3.69, 9.61), (5.55, 9.67)),
    (2, (4.75, 12.93), (6.58, 12.98)),
    (3, (3.49, 15.67), (5.26, 16.04)),
    (4, (11.87, 23.95), (11.87, 21.95)),
    (5, (13.64, 23.95), (13.64, 21.95)),
    (6, (15.53, 23.95), (15.53, 21.95)),
    (7, (17.36, 23.95), (17.36, 21.95)),
    (8, (26.25, 18.39), (24.51, 18.07)),
    (9, (27.77, 14.99), (25.97, 14.96)),
    (10, (27.97, 11.75), (26.19, 11.90)),
]
BOXES = [
    {"color": "blue", "x": 24.85, "y": 6.23, "size_x": 1.5, "size_y": 0.8, "yaw_deg": 0.0},
    {"color": "green", "x": 22.05, "y": 3.20, "size_x": 1.2, "size_y": 0.5, "yaw_deg": 0.0},
]
DOCK = {
    "box": {"x": 4.37, "y": 2.15, "size_x": 1.15, "size_y": 2.3},
    "balls": [[5.29, 3.09], [5.29, 2.23], [5.29, 1.43]],
}
START = {"x": 4.30, "y": 4.90, "yaw_deg": 90.0}
FINISH_X = 6.6  # lintasan dipotong di titik pertama (bagian akhir) yang x-nya < FINISH_X


def extract_centerline(img_path):
    a = np.array(Image.open(img_path).convert("RGB"))
    g = a.astype(int).sum(axis=2) / 3
    x0, x1, y0, y1 = 545, 1060, 256, 773
    dark = g < 140
    dark[:y0, :] = False
    dark[y1:, :] = False
    dark[:, :x0] = False
    dark[:, x1:] = False
    er = ndi.binary_erosion(dark, structure=np.ones((3, 3)), iterations=2)
    thick = ndi.binary_dilation(er, structure=np.ones((3, 3)), iterations=2) & dark
    lab, n = ndi.label(thick, structure=np.ones((3, 3)))
    sizes = ndi.sum(thick, lab, range(1, n + 1))
    path = lab == (int(np.argmax(sizes)) + 1)
    pts = set(map(tuple, np.argwhere(skeletonize(path))))

    def nbrs(p):
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if (dy or dx) and (p[0] + dy, p[1] + dx) in pts:
                    yield (p[0] + dy, p[1] + dx)

    def bfs(s):
        d = {s: 0}
        par = {s: None}
        q = deque([s])
        while q:
            u = q.popleft()
            for v in nbrs(u):
                if v not in d:
                    d[v] = d[u] + 1
                    par[v] = u
                    q.append(v)
        return d, par

    d, _ = bfs(next(iter(pts)))
    a_ = max(d, key=d.get)
    d, par = bfs(a_)
    b_ = max(d, key=d.get)
    chain = []
    p = b_
    while p:
        chain.append(p)
        p = par[p]
    chain = np.array(chain)[:, ::-1].astype(float)
    if np.hypot(*(chain[0] - [608, 676])) > np.hypot(*(chain[-1] - [608, 676])):
        chain = chain[::-1]
    sm = np.stack([gaussian_filter1d(chain[:, 0], 4, mode="nearest"),
                   gaussian_filter1d(chain[:, 1], 4, mode="nearest")], 1)
    seg = np.hypot(*np.diff(sm, axis=0).T)
    L = np.concatenate([[0], np.cumsum(seg)])
    n_pts = int(L[-1] / U / 0.25)
    t = np.linspace(0, L[-1], n_pts)
    rs = np.stack([np.interp(t, L, sm[:, 0]), np.interp(t, L, sm[:, 1])], 1)
    return np.stack([(rs[:, 0] - X0) / U, (Y0 - rs[:, 1]) / U], 1)  # satuan, jarak antar titik ~0.25


def arclen(p):
    return np.concatenate([[0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])


def align_to_gates(line):
    """Geser garis agar melewati titik tengah tiap gerbang (pemindahan halus, Gaussian sigma 1.2 satuan)."""
    s = arclen(line)
    disp = np.zeros_like(line)
    gate_idx = []
    for _, a, b in GATES:
        c = (np.array(a) + np.array(b)) / 2.0
        i = int(np.argmin(np.hypot(*(line - c).T)))
        w = np.exp(-((s - s[i]) ** 2) / (2 * 1.2 ** 2))
        disp += w[:, None] * (c - line[i])[None, :]
        gate_idx.append(i)
    out = line + disp
    for (_, a, b), i in zip(GATES, gate_idx):
        out[i] = (np.array(a) + np.array(b)) / 2.0   # titik tepat di tengah gerbang
    return out, gate_idx


def main():
    img = sys.argv[1] if len(sys.argv) > 1 else "docs/reference/figure_asv_track_from_pdf.png"
    line = extract_centerline(img)
    tail = np.where(line[:, 0] < FINISH_X)[0]
    tail = tail[tail > len(line) // 2]
    end_i = int(tail[0]) if len(tail) else len(line) - 1
    line = line[:end_i + 1]
    wp, gate_idx = align_to_gates(line)
    sel = set(range(0, len(wp), 5)) | {len(wp) - 1}
    for i in gate_idx:
        sel = {k for k in sel if abs(k - i) > 3}
        sel.add(i)
    sel = sorted(sel)
    gate_of = {i: gid for (gid, _, _), i in zip(GATES, gate_idx)}
    waypoints = [[round(float(wp[k][0]), 3), round(float(wp[k][1]), 3), gate_of.get(k, 0)] for k in sel]
    waypoints.insert(0, [START["x"], START["y"], 0])
    data = {
        "description": "Lapangan bagian kanan, Gambar 1 Lintasan ASV Panduan KKI 2026. Satuan = satuan gambar "
                       "(30 x 30). World Gazebo = (satuan - 15) * field_scale [m].",
        "field_size_units": 30.0,
        "ball_diameter_units": BALL_D,
        "line_width_units": 0.43,
        "start": START,
        "finish": {"x": waypoints[-1][0], "y": waypoints[-1][1], "tolerance_m": 0.12},
        "waypoints": waypoints,
        "gates": [{"id": gid,
                   "left": {"x": a[0], "y": a[1], "color": "green"},
                   "right": {"x": b[0], "y": b[1], "color": "red"}} for gid, a, b in GATES],
        "boxes": BOXES,
        "dock": DOCK,
    }
    out = Path("src/project1_sim/config/field.yaml")
    out.parent.mkdir(parents=True, exist_ok=True)

    class Flow(yaml.SafeDumper):
        pass

    def rep_list(dumper, value):
        flow = all(not isinstance(v, (dict, list)) for v in value) or \
            all(isinstance(v, list) and all(not isinstance(x, (dict, list)) for x in v) for v in value) and False
        return dumper.represent_sequence("tag:yaml.org,2002:seq", value, flow_style=flow)

    Flow.add_representer(list, rep_list)
    text = yaml.dump(data, Dumper=Flow, sort_keys=False, width=140)
    out.write_text(text)
    print("ditulis", out, "| waypoint:", len(waypoints))
    for (gid, a, b), i in zip(GATES, gate_idx):
        c = (np.array(a) + np.array(b)) / 2
        print("gerbang", gid, "jarak garis-gambar ke tengah gerbang: %.2f satuan" % np.hypot(*(c - line[i])))


if __name__ == "__main__":
    main()
