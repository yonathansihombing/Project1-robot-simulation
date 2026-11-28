"""Node camera_detector: citra kamera Gazebo -> deteksi kotak biru/hijau (HSV, OpenCV) -> /camera/detection."""
import math
import numpy as np
import cv2
import os
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from .core.detection import DetectionParams, DetectionTracker, annotate, detect_boxes
from .ros_helpers import now_sec, to_json, declare_field_params, field_from_params, quat_to_yaw


def image_to_bgr(msg: Image) -> np.ndarray:
    """Konversi sensor_msgs/Image -> BGR uint8 tanpa cv_bridge (rgb8, bgr8, rgba8, bgra8, mono8)."""
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    ch = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(msg.encoding)
    if ch is None:
        raise ValueError(f"encoding citra tidak didukung: {msg.encoding}")
    img = buf.reshape(msg.height, msg.step)[:, : msg.width * ch].reshape(msg.height, msg.width, ch)
    if msg.encoding == "rgb8":
        return img[:, :, ::-1].copy()
    if msg.encoding == "rgba8":
        return img[:, :, 2::-1].copy()
    if msg.encoding == "bgra8":
        return img[:, :, :3].copy()
    if msg.encoding == "mono8":
        return np.repeat(img, 3, axis=2)
    return img.copy()


def bgr_to_msg(bgr: np.ndarray, stamp, frame_id: str) -> Image:
    m = Image()
    m.header.stamp, m.header.frame_id = stamp, frame_id
    m.height, m.width = bgr.shape[:2]
    m.encoding, m.is_bigendian, m.step = "bgr8", 0, bgr.shape[1] * 3
    m.data = bgr.tobytes()
    return m


def annotate_gate_pairs(bgr: np.ndarray, field=None, camera_height: float = 2.935,
                        hfov: float = 1.05, blue_box_px=None, green_box_px=None) -> np.ndarray:
    """Overlay gate lines anchored to each configured red/green ball pair.

    Candidate image blobs are associated with their expected field positions, rather
    than pairing any nearby red/green pixels. This prevents a line from jumping to
    the robot wheels or connecting balls from adjacent gates.
    """
    img = bgr.copy()
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    red1 = cv2.inRange(hsv, np.array([0, 90, 45]), np.array([12, 255, 255]))
    red2 = cv2.inRange(hsv, np.array([168, 90, 45]), np.array([179, 255, 255]))
    red_mask = cv2.bitwise_or(red1, red2)
    green_mask = cv2.inRange(hsv, np.array([35, 65, 35]), np.array([95, 255, 255]))
    kernel = np.ones((3, 3), np.uint8)
    red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_OPEN, kernel)
    green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_OPEN, kernel)

    def centers(mask):
        found = []
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        image_area = float(mask.shape[0] * mask.shape[1])
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < 8 or area > image_area * 0.025:
                continue
            perimeter = cv2.arcLength(contour, True)
            circularity = (4.0 * math.pi * area / (perimeter * perimeter)) if perimeter > 1e-6 else 0.0
            x, y, ww, hh = cv2.boundingRect(contour)
            aspect = max(ww, hh) / max(1.0, min(ww, hh))
            # Reject elongated box edges; gate balls should be approximately round.
            if circularity < 0.38 or aspect > 1.7:
                continue
            (cx, cy), radius = cv2.minEnclosingCircle(contour)
            if radius >= 2.0:
                found.append((int(round(cx)), int(round(cy)), float(area)))
        return sorted(found, key=lambda item: item[2], reverse=True)[:30]

    reds, greens = centers(red_mask), centers(green_mask)
    pairs = []
    if field is not None and reds and greens:
        h, w = img.shape[:2]
        focal = (w / 2.0) / math.tan(hfov / 2.0)
        depth = max(0.1, camera_height - field.ball_radius)
        cx, cy = (w - 1) / 2.0, (h - 1) / 2.0
        expected = []
        for gate in field.gates:
            # In Project 1, gate.right is the red ball and gate.left is the green ball.
            rxy = np.asarray(gate.right, dtype=float)
            gxy = np.asarray(gate.left, dtype=float)
            rp = (cx + rxy[0] * focal / depth, cy - rxy[1] * focal / depth)
            gp = (cx + gxy[0] * focal / depth, cy - gxy[1] * focal / depth)
            expected.append((gate.id, rp, gp))
        candidates = []
        for gid, er, eg in expected:
            for ri, r in enumerate(reds):
                rd = math.hypot(r[0] - er[0], r[1] - er[1])
                if rd > 95.0:
                    continue
                for gi, g in enumerate(greens):
                    gd = math.hypot(g[0] - eg[0], g[1] - eg[1])
                    if gd > 95.0:
                        continue
                    separation = math.hypot(r[0] - g[0], r[1] - g[1])
                    expected_sep = math.hypot(er[0] - eg[0], er[1] - eg[1])
                    if abs(separation - expected_sep) > max(20.0, expected_sep * 0.35):
                        continue
                    candidates.append((rd + gd, gid, ri, gi, r, g, er, eg))
        used_r, used_g, used_gate = set(), set(), set()
        for _, gid, ri, gi, r, g, er, eg in sorted(candidates):
            if ri in used_r or gi in used_g or gid in used_gate:
                continue
            used_r.add(ri); used_g.add(gi); used_gate.add(gid)
            pairs.append((r, g, er, eg, gid))
    else:
        # Fallback for offline callers that do not provide the field configuration.
        candidates = []
        for ri, r in enumerate(reds):
            for gi, g in enumerate(greens):
                dist = math.hypot(r[0] - g[0], r[1] - g[1])
                if 45.0 <= dist <= min(img.shape[1], img.shape[0]) * 0.18:
                    candidates.append((abs(dist - 78.0), ri, gi))
        used_r, used_g = set(), set()
        for _, ri, gi in sorted(candidates):
            if ri not in used_r and gi not in used_g:
                used_r.add(ri); used_g.add(gi)
                pairs.append((reds[ri], greens[gi], reds[ri], greens[gi], None))

    # Peta midpoint piksel tiap gate berdasarkan gid agar panah mengarah ke tengah gate berikutnya
    pair_mid = {}
    for r, g, er, eg, gid in pairs:
        if gid is not None:
            pair_mid[gid] = ((int(round(r[0])) + int(round(g[0]))) // 2,
                             (int(round(r[1])) + int(round(g[1]))) // 2)

    for r, g, er, eg, gid in pairs:
        # Garis digambar dari proyeksi koordinat gate yang tetap, bukan centroid blob.
        # Blob hanya memvalidasi bahwa kedua bola benar-benar terlihat; roda robot tidak
        # pernah menjadi titik ujung garis.
        if field is not None:
            if r is not None and g is not None:
                rp = (int(round(r[0])), int(round(r[1])))
                gp = (int(round(g[0])), int(round(g[1])))
            else:
                rp = (int(round(er[0])), int(round(er[1])))
                gp = (int(round(eg[0])), int(round(eg[1])))
        else:
            rp, gp = (r[0], r[1]), (g[0], g[1])
        # Gambar garis utuh penghubung bola merah dan hijau, serta panah arah mengarah ke tengah gate selanjutnya
        cv2.line(img, rp, gp, (255, 220, 0), 2, cv2.LINE_AA)
        midpoint = ((rp[0] + gp[0]) // 2, (rp[1] + gp[1]) // 2)
        if field is not None and gid is not None:
            if gid < len(field.gates):
                if (gid + 1) in pair_mid:
                    nxt_px = pair_mid[gid + 1]
                else:
                    nc = field.gates[gid].center
                    h, w = img.shape[:2]
                    focal = (w / 2.0) / math.tan(hfov / 2.0)
                    depth = max(0.1, camera_height - field.ball_radius)
                    nxt_px = ((w - 1) / 2.0 + nc[0] * focal / depth, (h - 1) / 2.0 - nc[1] * focal / depth)
            else:
                blue_b = next((b for b in field.boxes if b.color == "blue"), None)
                side_off = (blue_b.size_x * 0.5 + 0.70) if blue_b is not None else 0.90
                if blue_box_px is not None:
                    h, w = img.shape[:2]
                    focal = (w / 2.0) / math.tan(hfov / 2.0)
                    depth = max(0.1, camera_height - field.box_height * 0.5)
                    nxt_px = (blue_box_px[0] + side_off * focal / depth, blue_box_px[1])
                else:
                    nc = (blue_b.x + side_off, blue_b.y) if blue_b is not None else field.finish
                    h, w = img.shape[:2]
                    focal = (w / 2.0) / math.tan(hfov / 2.0)
                    depth = max(0.1, camera_height - field.box_height * 0.5)
                    nxt_px = ((w - 1) / 2.0 + nc[0] * focal / depth, (h - 1) / 2.0 - nc[1] * focal / depth)
            nx_px = float(nxt_px[0] - midpoint[0])
            ny_px = float(nxt_px[1] - midpoint[1])
        else:
            nx_px = float(rp[1] - gp[1])
            ny_px = float(gp[0] - rp[0])
        nlen = math.hypot(nx_px, ny_px)
        if nlen > 1e-6:
            ux, uy = nx_px / nlen, ny_px / nlen
            arrow_len = max(18.0, min(36.0, 0.45 * math.hypot(gp[0] - rp[0], gp[1] - rp[1])))
            arrow_start = (
                int(round(midpoint[0] - ux * arrow_len * 0.4)),
                int(round(midpoint[1] - uy * arrow_len * 0.4)),
            )
            arrow_end = (
                int(round(midpoint[0] + ux * arrow_len * 0.6)),
                int(round(midpoint[1] + uy * arrow_len * 0.6)),
            )
            cv2.arrowedLine(img, arrow_start, arrow_end, (0, 255, 255), 2, cv2.LINE_AA, tipLength=0.42)
        cv2.circle(img, rp, 5, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.circle(img, gp, 5, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.circle(img, midpoint, 3, (255, 255, 255), -1, cv2.LINE_AA)

    if field is not None:
        h, w = img.shape[:2]
        focal = (w / 2.0) / math.tan(hfov / 2.0)
        depth_b = max(0.1, camera_height - field.box_height * 0.5)
        depth_g = max(0.1, camera_height - field.ball_radius)
        def _w2px(xy, depth):
            return (float((w - 1) / 2.0 + xy[0] * focal / depth), float((h - 1) / 2.0 - xy[1] * focal / depth))

        def _draw_dir_arrow(p0, p1):
            dx, dy = float(p1[0] - p0[0]), float(p1[1] - p0[1])
            ln = math.hypot(dx, dy)
            if ln > 1e-6:
                ux, uy = dx / ln, dy / ln
                s_pt = (int(round(p0[0] - ux * 6.0)), int(round(p0[1] - uy * 6.0)))
                e_pt = (int(round(p0[0] + ux * 24.0)), int(round(p0[1] + uy * 24.0)))
                cv2.arrowedLine(img, s_pt, e_pt, (0, 255, 255), 2, cv2.LINE_AA, tipLength=0.42)

        if field.gates:
            g1_px = pair_mid[1] if 1 in pair_mid else _w2px(field.gates[0].center, depth_g)
            _draw_dir_arrow(_w2px((field.start[0], field.start[1]), depth_g), g1_px)
        blue_b = next((b for b in field.boxes if b.color == "blue"), None)
        green_b = next((b for b in field.boxes if b.color == "green"), None)
        b_px = blue_box_px if blue_box_px is not None else (_w2px((blue_b.x, blue_b.y), depth_b) if blue_b else None)
        g_px = green_box_px if green_box_px is not None else (_w2px((green_b.x, green_b.y), depth_b) if green_b else None)
        if b_px is not None and g_px is not None:
            bp_i = (int(round(b_px[0])), int(round(b_px[1])))
            gp_i = (int(round(g_px[0])), int(round(g_px[1])))
            mid_bg = ((bp_i[0] + gp_i[0]) // 2, (bp_i[1] + gp_i[1]) // 2)
            cv2.line(img, bp_i, gp_i, (255, 220, 0), 2, cv2.LINE_AA)
            cv2.circle(img, mid_bg, 6, (0, 0, 255), -1, cv2.LINE_AA)
            _draw_dir_arrow(b_px, g_px)
            _draw_dir_arrow(mid_bg, _w2px(field.finish, depth_g))
        if g_px is not None:
            _draw_dir_arrow(g_px, _w2px(field.finish, depth_g))

    cv2.putText(img, f"GATE PAIRS: {len(pairs)}", (18, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 220, 0), 2, cv2.LINE_AA)
    return img


class CameraDetectorNode(Node):
    def __init__(self):
        super().__init__("camera_detector")
        d = self.declare_parameter
        d("detection_mode", "image")  # field_geometry = simulasi memakai geometri objek yang sama dengan marker RViz
        d("field_of_view_deg", 70.0)
        d("field_max_range", 2.5)
        d("camera_height", 13.30)
        d("camera_hfov", 1.05)
        declare_field_params(self)
        self.field = field_from_params(self)
        self.detection_mode = str(self.get_parameter("detection_mode").value)
        self.fov = float(self.get_parameter("field_of_view_deg").value) * np.pi / 180.0
        self.camera_hfov = float(self.get_parameter("camera_hfov").value)
        self.max_range = float(self.get_parameter("field_max_range").value)
        self.camera_height = float(self.get_parameter("camera_height").value)
        self.pose = None
        d("image_topic", "/overhead_camera/image_raw")
        d("blue_lower", [95, 110, 40])
        d("blue_upper", [130, 255, 255])
        d("green_lower", [40, 90, 40])
        d("green_upper", [85, 255, 255])
        d("min_area", 120.0)
        d("min_extent", 0.80)
        d("min_extent_wide", 0.55)
        d("wide_aspect", 1.5)
        d("min_solidity", 0.82)
        d("min_aspect", 1.50)
        d("max_circularity", 0.72)
        d("confirm_frames", 2)
        d("process_rate", 10.0)
        d("image_timeout", 1.0)      # tidak ada citra selama ini -> image_ok = false [s]
        d("publish_debug_image", True)
        d("show_gui", True)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.dp = DetectionParams(
            blue_lower=tuple(g("blue_lower")), blue_upper=tuple(g("blue_upper")),
            green_lower=tuple(g("green_lower")), green_upper=tuple(g("green_upper")),
            min_area=float(g("min_area")), min_extent=float(g("min_extent")),
            min_extent_wide=float(g("min_extent_wide")), wide_aspect=float(g("wide_aspect")),
            min_solidity=float(g("min_solidity")), min_aspect=float(g("min_aspect")),
            max_circularity=float(g("max_circularity")))
        self.tracker = DetectionTracker(int(g("confirm_frames")))
        self.min_period = 1.0 / float(g("process_rate"))
        self.timeout = float(g("image_timeout"))
        self.debug = bool(g("publish_debug_image"))
        self.show_gui = bool(g("show_gui")) and bool(os.environ.get("DISPLAY"))
        self.latest_disp = np.zeros((640, 640, 3), dtype=np.uint8)
        cv2.putText(self.latest_disp, "Connecting to overhead camera...", (24, 320),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (230, 230, 230), 2, cv2.LINE_AA)
        if self.show_gui:
            try:
                cv2.namedWindow("Project 1 - Overhead Camera", cv2.WINDOW_NORMAL)
                cv2.resizeWindow("Project 1 - Overhead Camera", 720, 720)
                cv2.imshow("Project 1 - Overhead Camera", self.latest_disp)
                cv2.waitKey(1)
                self.create_timer(0.033, self._pump_gui)
            except Exception as e:
                self.show_gui = False
                self.get_logger().warning(f"Jendela kamera tidak dapat dibuka: {e}")
        self.last_img_t = None
        self.last_proc_t = 0.0
        self.last_blue_px = None
        self.last_green_px = None
        self.prev_summary = "NONE"
        self.pub_det = self.create_publisher(String, "/camera/detection", 10)
        self.pub_sum = self.create_publisher(String, "/camera/detection/summary", 10)
        self.pub_dbg = self.create_publisher(Image, "/camera/detection_image", 5)
        self.pub_objects = self.create_publisher(String, "/camera/objects", 10)
        self.create_subscription(Image, g("image_topic"), self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_pose, 10)
        self.create_timer(0.1, self.publish_field_geometry)
        self.create_timer(0.2, self.watchdog)
        self.get_logger().info(f"camera_detector siap; image_topic={g('image_topic')}; mode={self.detection_mode}; GUI={self.show_gui}; publish_debug_image={self.debug}")

    def _pump_gui(self):
        if not self.show_gui:
            return
        try:
            cv2.imshow("Project 1 - Overhead Camera", self.latest_disp)
            cv2.waitKey(1)
        except Exception:
            self.show_gui = False

    def on_pose(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (float(p.x), float(p.y), quat_to_yaw(q))

    def publish_field_geometry(self):
        """Mode simulasi: gunakan geometri kotak pada field.yaml (sumber marker RViz), bukan warna kamera.

        Hanya kotak yang berada di depan robot, dalam FOV dan jarak maksimum yang dilaporkan.
        Gate/bola tidak pernah masuk daftar karena tidak termasuk field.boxes.
        """
        if self.detection_mode != "field_geometry":
            return
        if self.pose is None:
            self._publish(False)
            return
        rx, ry, yaw = self.pose
        visible = {"blue": [], "green": []}
        half_fov = self.fov / 2.0
        for box in self.field.boxes:
            dx, dy = box.x - rx, box.y - ry
            distance = float(np.hypot(dx, dy))
            if distance < 0.18 or distance > self.max_range:
                continue
            bearing = float(np.arctan2(dy, dx) - yaw)
            bearing = float((bearing + np.pi) % (2.0 * np.pi) - np.pi)
            # Ukuran kotak memberi toleransi sudut agar tepi kotak yang masuk kamera tetap terhitung.
            half_diag = 0.5 * float(np.hypot(box.size_x, box.size_y))
            angular_radius = float(np.arcsin(min(0.95, half_diag / max(distance, 1e-6))) )
            if abs(bearing) <= half_fov + angular_radius:
                visible[box.color].append((distance, box))
        dets = {"blue": [], "green": []}
        for color, candidates in visible.items():
            if candidates:
                distance, box = min(candidates, key=lambda item: item[0])
                # Detection-like record sufficient for existing LED + RViz status consumers.
                dets[color] = [type("FieldDetection", (), {
                    "area": 1.0 / max(distance, 0.1), "cx": 0.0, "cy": 0.0,
                    "cx_norm": 0.0, "cy_norm": 0.0
                })()]
        confirmed = {c: bool(dets[c]) for c in ("blue", "green")}
        self._publish(True, dets, confirmed)

    def _publish(self, image_ok, dets=None, conf=None):
        out = {"stamp": now_sec(self), "image_ok": bool(image_ok)}
        for c in ("blue", "green"):
            lst = (dets or {}).get(c) or []
            if lst:
                b = lst[0]
                out[c] = {"detected": True, "confirmed": bool((conf or {}).get(c)), "area": b.area,
                          "cx": b.cx, "cy": b.cy, "cx_norm": b.cx_norm}
            else:
                out[c] = {"detected": False, "confirmed": False}
        m = String()
        m.data = to_json(out)
        self.pub_det.publish(m)
        names = [c.upper() for c in ("blue", "green") if out[c]["confirmed"]]
        summary = "+".join(names) if (names and image_ok) else ("NO_IMAGE" if not image_ok else "NONE")
        s = String()
        s.data = summary
        self.pub_sum.publish(s)
        if summary != self.prev_summary:
            self.get_logger().info(f"Deteksi kamera: {summary}")
            self.prev_summary = summary

    def on_image(self, msg: Image):
        t = now_sec(self)
        if self.detection_mode == "field_geometry":
            self.last_img_t = t
            return
        self.last_img_t = t
        try:
            # Update the live preview on every incoming frame (normally 10 Hz),
            # while the expensive colour/contour detection below remains rate-limited.
            bgr = image_to_bgr(msg)
            h, w = bgr.shape[:2]
            if max(h, w) > 640:
                factor = 640.0 / max(h, w)
                bgr = cv2.resize(bgr, (max(1, int(round(w * factor))), max(1, int(round(h * factor)))),
                                  interpolation=cv2.INTER_AREA)
            # Overlay gerbang dihitung sekali per frame. Hindari dua kali segmentasi
            # warna pada frame yang sama karena itu membuat GUI kamera patah-patah.
            overlay = annotate_gate_pairs(
                bgr, self.field, camera_height=self.camera_height, hfov=self.camera_hfov,
                blue_box_px=self.last_blue_px, green_box_px=self.last_green_px,
            )
            if self.show_gui:
                self.latest_disp = overlay.copy()
            if t - self.last_proc_t < self.min_period:
                return
            self.last_proc_t = t
            dets = detect_boxes(bgr, self.dp)
            if dets.get("blue"):
                self.last_blue_px = (float(dets["blue"][0].cx), float(dets["blue"][0].cy))
            if dets.get("green"):
                self.last_green_px = (float(dets["green"][0].cx), float(dets["green"][0].cy))
            conf = self.tracker.update(dets)
        except Exception as e:  # noqa: BLE001 - kegagalan deteksi -> kondisi aman
            self.get_logger().error(f"deteksi gagal: {e}", throttle_duration_sec=2.0)
            self.tracker.reset()
            self._publish(False)
            return
        self._publish(True, dets, conf)
        # Publikasikan posisi objek real-time hasil proyeksi kamera overhead ke frame world/map
        # Menggunakan self.camera_hfov (1.05 rad) sesuai kamera overhead Gazebo agar posisi di RViz akurat
        try:
            depth = max(0.1, self.camera_height - self.field.box_height / 2.0)
            h_img, w_img = bgr.shape[:2]
            fx = (w_img / 2.0) / math.tan(self.camera_hfov / 2.0)
            fy = (h_img / 2.0) / math.tan(self.camera_hfov / 2.0)
            obj_payload = {"boxes": {}}
            for c in ("blue", "green"):
                lst = dets.get(c) or []
                if lst:
                    bx = float(((lst[0].cx - (w_img - 1) / 2.0) / fx) * depth)
                    by = float((((h_img - 1) / 2.0 - lst[0].cy) / fy) * depth)
                    obj_payload["boxes"][c] = [round(bx, 4), round(by, 4)]
            if obj_payload["boxes"]:
                s = String()
                s.data = to_json(obj_payload)
                self.pub_objects.publish(s)
        except Exception:
            pass
        # Satu overlay yang sama dipakai untuk GUI dan topic ROS; jangan menunggu subscriber
        # agar tampilan kamera tidak kosong saat RViz belum membuka Image display.
        overlay = annotate(overlay, dets, conf)
        self.latest_disp = overlay.copy()
        if self.debug:
            self.pub_dbg.publish(bgr_to_msg(overlay, msg.header.stamp, msg.header.frame_id))

    def watchdog(self):
        if self.detection_mode == "field_geometry":
            return
        if self.last_img_t is None or (now_sec(self) - self.last_img_t) > self.timeout:
            self.tracker.reset()
            self._publish(False)
            self.get_logger().warn("tidak ada citra pada /overhead_camera/image_raw; periksa ros_gz_bridge dan sensor Gazebo -> image_ok=false", throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = CameraDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            cv2.destroyWindow("Project 1 - Overhead Camera")
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
