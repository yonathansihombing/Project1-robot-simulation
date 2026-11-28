"""Simulator kinematik 2D (hanya untuk validasi OFFLINE tanpa ROS/Gazebo).

Memakai geometri lapangan yang sama, pipeline encoder -> odometri, sensor jarak (raycast), navigasi, kamera
(render pinhole sederhana) -> deteksi warna -> logika LED. Ini BUKAN pengganti simulasi Gazebo: fisika kontak,
rendering, dan plugin Gazebo tidak diuji di sini.  Dipakai oleh test/ dan scripts/offline_validation.py.
Butuh numpy, opencv, shapely (shapely hanya untuk pengujian, bukan dependensi runtime).
"""
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import cv2
import numpy as np

from .core.detection import DetectionParams, DetectionTracker, detect_boxes
from .core.led_logic import LedLogic, LedParams
from .core.mission import GateTracker, MissionParams, MissionStateMachine
from .core.localization import PoseCorrector, ScanMatcher
from .core.navigation import NavParams, PathFollower
from .core.obstacles import ScanParams, scan_to_points
from .core.odometry import EncoderOdometry
from .field import Field

# geometri robot (harus sama dengan URDF)
WHEEL_R = 0.0385
WHEEL_SEP = 0.143
TICKS_PER_REV = 1024
LIDAR = (0.115, 0.0)
CAM_POS = (0.0935, 0.0, 0.125)     # x, y, tinggi dari lantai
CAM_PITCH = 0.26
CAM_HFOV = 1.396
CAM_W, CAM_H = 640, 480
ROBOT_HL, ROBOT_HW = 0.11, 0.0825


def _ray_circle(ox, oy, dx, dy, cx, cy, r):
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    t = np.full(dx.shape, np.inf)
    ok = disc >= 0
    sq = np.sqrt(np.where(ok, disc, 0))
    t1 = -b - sq
    t = np.where(ok & (t1 > 0), t1, t)
    return t


def _ray_box(ox, oy, dx, dy, b):
    c, s = math.cos(-b.yaw), math.sin(-b.yaw)
    px, py = ox - b.x, oy - b.y
    lox, loy = c * px - s * py, s * px + c * py
    ldx, ldy = c * dx - s * dy, s * dx + c * dy
    hx, hy = b.size_x / 2, b.size_y / 2
    with np.errstate(divide="ignore", invalid="ignore"):
        tx1, tx2 = (-hx - lox) / ldx, (hx - lox) / ldx
        ty1, ty2 = (-hy - loy) / ldy, (hy - loy) / ldy
    tmin = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
    tmax = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
    ok = (tmax >= np.maximum(tmin, 0)) & np.isfinite(tmin)
    return np.where(ok & (tmin > 0), tmin, np.inf)


def _ray_segment(ox, oy, dx, dy, seg):
    x1, y1, x2, y2 = seg
    sx, sy = x2 - x1, y2 - y1
    den = dx * sy - dy * sx
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((x1 - ox) * sy - (y1 - oy) * sx) / den
        u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
    ok = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
    return np.where(ok, t, np.inf)


class World2D:
    def __init__(self, field: Field):
        self.f = field
        self.circles = field.circles()
        self.rects = field.rectangles()
        self.walls = field.walls()

    def lidar(self, x, y, yaw, n=241, fov=math.radians(240), rmin=0.05, rmax=3.0, sigma=0.004, rng=None):
        ox = x + math.cos(yaw) * LIDAR[0] - math.sin(yaw) * LIDAR[1]
        oy = y + math.sin(yaw) * LIDAR[0] + math.cos(yaw) * LIDAR[1]
        ang = yaw + (-fov / 2 + fov * np.arange(n) / (n - 1))
        dx, dy = np.cos(ang), np.sin(ang)
        best = np.full(n, np.inf)
        for cx, cy, r in self.circles:
            best = np.minimum(best, _ray_circle(ox, oy, dx, dy, cx, cy, r))
        for b in self.rects:
            best = np.minimum(best, _ray_box(ox, oy, dx, dy, b))
        for w in self.walls:
            best = np.minimum(best, _ray_segment(ox, oy, dx, dy, w))
        if rng is not None and sigma > 0:
            best = best + rng.normal(0, sigma, n)
        best = np.where((best < rmin) | (best > rmax), np.inf, best)
        return best, -fov / 2, fov / (n - 1), rmin, rmax

    def clearance(self, x, y, yaw):
        """Jarak terdekat footprint robot ke semua objek (negatif = tumpang tindih)."""
        from shapely.geometry import Point, box as sbox
        from shapely import affinity
        body = affinity.rotate(affinity.translate(sbox(-ROBOT_HL, -ROBOT_HW, ROBOT_HL, ROBOT_HW), x, y),
                               math.degrees(yaw), origin=(x, y))
        m = 1e9
        for cx, cy, r in self.circles:
            m = min(m, body.distance(Point(cx, cy)) - r)
        for b in self.rects:
            poly = affinity.rotate(sbox(b.x - b.size_x / 2, b.y - b.size_y / 2, b.x + b.size_x / 2, b.y + b.size_y / 2),
                                   math.degrees(b.yaw), origin=(b.x, b.y))
            m = min(m, body.distance(poly))
        h = self.f.size / 2
        m = min(m, h - max(abs(c[0]) for c in body.exterior.coords), h - max(abs(c[1]) for c in body.exterior.coords))
        return m

    # ---- kamera pinhole sederhana
    def render_camera(self, x, y, yaw, rng=None):
        fpx = (CAM_W / 2) / math.tan(CAM_HFOV / 2)
        cx0 = x + math.cos(yaw) * CAM_POS[0]
        cy0 = y + math.sin(yaw) * CAM_POS[0]
        cz0 = CAM_POS[2]
        cp, sp = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
        cy_, sy_ = math.cos(-yaw), math.sin(-yaw)

        def proj(X, Y, Z):
            dx, dy, dz = X - cx0, Y - cy0, Z - cz0
            lx, ly = cy_ * dx - sy_ * dy, sy_ * dx + cy_ * dy
            xc = lx * cp - dz * sp
            yc = ly
            zc = lx * sp + dz * cp
            return xc, yc, zc

        img = np.full((CAM_H, CAM_W, 3), 215, np.uint8)
        # horizon: lantai abu-abu terang
        xc, _, zc = proj(cx0 + 100 * math.cos(yaw), cy0 + 100 * math.sin(yaw), 0.0)
        hv = int(CAM_H / 2 - fpx * (zc / xc))
        img[max(hv, 0):, :] = (225, 225, 225)
        items = []
        colors_bgr = {"blue": (242, 38, 0), "green": (25, 190, 0), "red": (13, 13, 217)}
        for gx, gy, r in self.circles:
            xc, yc, zc = proj(gx, gy, r)
            if xc > 0.08:
                items.append((xc, "ball", gx, gy, r))
        for g in self.f.gates:
            pass
        ball_color = {}
        for g in self.f.gates:
            ball_color[(round(g.left[0], 4), round(g.left[1], 4))] = g.left_color
            ball_color[(round(g.right[0], 4), round(g.right[1], 4))] = g.right_color
        for b in self.f.boxes:
            xc, yc, zc = proj(b.x, b.y, self.f.box_height / 2)
            if xc > 0.08:
                items.append((xc, "box", b))
        items.sort(key=lambda t: -t[0])
        for it in items:
            if it[1] == "ball":
                _, _, gx, gy, r = it
                xc, yc, zc = proj(gx, gy, r)
                u = CAM_W / 2 - fpx * yc / xc
                v = CAM_H / 2 - fpx * zc / xc
                rad = max(1, int(fpx * r / xc))
                col = colors_bgr[ball_color.get((round(gx, 4), round(gy, 4)), "red")]
                cv2.circle(img, (int(u), int(v)), rad, col, -1)
            else:
                b = it[2]
                pts = []
                ok = True
                for sx in (-1, 1):
                    for sy in (-1, 1):
                        for z in (0.0, self.f.box_height):
                            c, s = math.cos(b.yaw), math.sin(b.yaw)
                            X = b.x + c * sx * b.size_x / 2 - s * sy * b.size_y / 2
                            Y = b.y + s * sx * b.size_x / 2 + c * sy * b.size_y / 2
                            xc, yc, zc = proj(X, Y, z)
                            if xc <= 0.05:
                                ok = False
                                break
                            pts.append((CAM_W / 2 - fpx * yc / xc, CAM_H / 2 - fpx * zc / xc))
                        if not ok:
                            break
                    if not ok:
                        break
                if ok:
                    hull = cv2.convexHull(np.array(pts, np.float32)).astype(np.int32)
                    cv2.fillConvexPoly(img, hull, colors_bgr[b.color])
        if rng is not None:
            img = np.clip(img.astype(np.int16) + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
        return img


@dataclass
class SimResult:
    finished: bool = False
    fault: str = ""
    time: float = 0.0
    min_clearance: float = 1e9
    collisions: int = 0
    gates: Dict[int, object] = field(default_factory=dict)
    traj: List = field(default_factory=list)       # (t, x, y, yaw, v, w) pose benar
    est: List = field(default_factory=list)        # pose estimasi odometri (map)
    states: List = field(default_factory=list)     # (t, mission_state, nav_state)
    led: List = field(default_factory=list)        # (t, led_on, led_state, blue, green)
    final_pose: Optional[tuple] = None
    final_goal_error: float = 0.0
    avoid_time: float = 0.0
    max_cross_track: float = 0.0


def run_sim(f: Field, nav: Optional[NavParams] = None, wheel_err=(1.0, 1.0), sep_err=1.0, seed=1,
            max_time=400.0, lidar_enabled=True, lidar_fail_after=None, camera_fail_after=None,
            world: Optional[World2D] = None, render_every=0.1, use_localizer=True) -> SimResult:
    rng = np.random.default_rng(seed)
    world = world or World2D(f)
    nav = nav or NavParams()
    nav.half_length, nav.half_width = ROBOT_HL, ROBOT_HW + 0.01   # +1 cm margin
    follower = PathFollower(f.waypoints, nav)
    odo = EncoderOdometry(WHEEL_R, WHEEL_SEP, TICKS_PER_REV)
    scan_p = ScanParams()
    scan_far = ScanParams(use_range=2.5)
    sx0, sy0, syaw0 = f.start
    corrector = PoseCorrector(ScanMatcher(f.circles(), ScanMatcher.segments_from(f.rectangles(), f.walls())), (sx0, sy0, syaw0))
    far_pts = np.zeros((0, 2))
    gates = GateTracker(f.gates, f.ball_radius, ROBOT_HW)
    mission = MissionStateMachine(MissionParams())
    led = LedLogic(LedParams())
    tracker = DetectionTracker(2)
    det_p = DetectionParams()

    sx, sy, syaw = f.start
    x, y, yaw = sx, sy, syaw
    wl_ang = wr_ang = 0.0
    v_act = w_act = 0.0
    dt = 0.02
    t = 0.0
    next_ctrl = next_lidar = next_cam = 0.0
    scan_pts, scan_valid = np.zeros((0, 2)), False
    nav_state = "IDLE"
    cmd_v = cmd_w = 0.0
    conf = {"blue": False, "green": False}
    res = SimResult()
    blue_seen = green_seen = False
    while t < max_time:
        # --- sensor jarak (10 Hz)
        if t >= next_lidar:
            next_lidar += 0.1
            if lidar_enabled and not (lidar_fail_after is not None and t >= lidar_fail_after):
                r, amin, ainc, rmin, rmax = world.lidar(x, y, yaw, rng=rng)
                scan_pts, scan_valid, _ = scan_to_points(r, amin, ainc, rmin, rmax, scan_p)
                far_pts, _, _ = scan_to_points(r, amin, ainc, rmin, rmax, scan_far)
                if use_localizer:
                    raw = corrector.raw_map_pose(odo.state.x, odo.state.y, odo.state.yaw)
                    corrector.update(raw, far_pts)
            else:
                scan_valid = False
                scan_pts = np.zeros((0, 2))
        # --- kamera (10 Hz) -> deteksi -> LED
        if t >= next_cam:
            next_cam += render_every
            if camera_fail_after is not None and t >= camera_fail_after:
                led.on_detection(t, False, False)
            else:
                img = world.render_camera(x, y, yaw, rng)
                d = detect_boxes(img, det_p)
                conf = tracker.update(d)
                blue_seen |= bool(d["blue"])
                green_seen |= bool(d["green"])
                led.on_detection(t, conf["blue"], True)
        led_on, led_state = led.evaluate(t)
        # --- kontrol (20 Hz)
        if t >= next_ctrl:
            next_ctrl += 0.05
            ox = np.array([odo.state.x, odo.state.y, odo.state.yaw])
            raw = corrector.raw_map_pose(ox[0], ox[1], ox[2])
            ex, ey, eyaw = corrector.apply(raw) if use_localizer else raw
            ready = scan_valid and t > 0.5
            mstate = mission.update(t, ready, nav_state, conf)
            c = follower.step(t, 0.05, (ex, ey, eyaw), scan_pts, scan_valid, enabled=mission.enable)
            nav_state = c.state
            cmd_v, cmd_w = c.v, c.w
            res.max_cross_track = max(res.max_cross_track, c.cross_track) if mission.enable else res.max_cross_track
            res.states.append((t, mstate, nav_state))
            res.led.append((t, led_on, led_state, conf["blue"], conf["green"]))
            res.est.append((t, ex, ey, eyaw))
            if nav_state == "AVOIDING":
                res.avoid_time += 0.05
        # --- dinamika robot (orde-1 + galat kalibrasi/slip)
        wl_cmd = (cmd_v - cmd_w * WHEEL_SEP / 2) / WHEEL_R
        wr_cmd = (cmd_v + cmd_w * WHEEL_SEP / 2) / WHEEL_R
        tau = 0.12
        a = dt / (tau + dt)
        wl_s = (v_act - w_act * WHEEL_SEP / 2) / WHEEL_R
        wr_s = (v_act + w_act * WHEEL_SEP / 2) / WHEEL_R
        wl_s += a * (wl_cmd - wl_s)
        wr_s += a * (wr_cmd - wr_s)
        wl_true = wl_s * wheel_err[0] * (1 + rng.normal(0, 0.004))
        wr_true = wr_s * wheel_err[1] * (1 + rng.normal(0, 0.004))
        v_act = (wl_s + wr_s) / 2 * WHEEL_R
        w_act = (wr_s - wl_s) * WHEEL_R / WHEEL_SEP
        v_true = (wl_true + wr_true) / 2 * WHEEL_R
        w_true = (wr_true - wl_true) * WHEEL_R / (WHEEL_SEP * sep_err)
        x += v_true * math.cos(yaw + w_true * dt / 2) * dt
        y += v_true * math.sin(yaw + w_true * dt / 2) * dt
        yaw = math.atan2(math.sin(yaw + w_true * dt), math.cos(yaw + w_true * dt))
        wl_ang += wl_true * dt
        wr_ang += wr_true * dt
        odo.update(odo.angle_to_ticks(wl_ang), odo.angle_to_ticks(wr_ang), dt)
        gates.update(x, y)
        t += dt
        if int(t / dt) % 5 == 0:
            cl = world.clearance(x, y, yaw)
            res.min_clearance = min(res.min_clearance, cl)
            if cl <= 0.0:
                res.collisions += 1
            res.traj.append((t, x, y, yaw, v_true, w_true))
        if mission.state == "FINISHED" and abs(v_act) < 0.005:
            break
        if follower.fault:
            res.fault = follower.fault
            break
    res.time = t
    res.finished = mission.state == "FINISHED"
    res.gates = gates.results
    res.final_pose = (x, y, yaw)
    res.final_goal_error = math.hypot(f.finish[0] - x, f.finish[1] - y)
    res.blue_seen, res.green_seen = blue_seen, green_seen
    return res
