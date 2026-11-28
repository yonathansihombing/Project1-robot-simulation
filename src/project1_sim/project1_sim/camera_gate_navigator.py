"""Camera-driven gate and track navigation for Project 1 (ROS 2 Jazzy, no LiDAR).

Menggunakan titik waypoint RViz sebagai acuan awal/referensi lintasan, namun
memprioritaskan penghindaran rintangan (kotak biru/hijau, bola gerbang, dinding)
secara real-time melalui replanning A* lokal dan penjaga jarak aman.
Saat mendekati kotak biru atau hijau, robot melambat dan berhenti stabil sejenak
untuk inspeksi LED tanpa menabrak kotak, lalu melanjutkan lintasan dan berhenti
penuh ketika tiba di FINISH.
"""
import heapq
import json
import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

try:
    from tf2_msgs.msg import TFMessage
    HAS_TF2_MSGS = True
except ImportError:
    TFMessage = None
    HAS_TF2_MSGS = False

from .camera_detector import image_to_bgr
from .core.navigation import WaypointPath
from .ros_helpers import declare_field_params, field_from_params, from_json, now_sec, quat_to_yaw, to_json


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _rect_distance(px: float, py: float, bx: float, by: float, yaw: float, hx: float, hy: float) -> float:
    dx, dy = px - bx, py - by
    c, s = math.cos(yaw), math.sin(yaw)
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    return math.hypot(max(abs(lx) - hx, 0.0), max(abs(ly) - hy, 0.0))


class CameraGateNavigator(Node):
    def __init__(self):
        super().__init__('camera_gate_navigator')
        declare_field_params(self)
        self.declare_parameter('camera_topic', '/overhead_camera/image_raw')
        self.declare_parameter('camera_process_hz', 5.0)
        self.declare_parameter('camera_height', 12.22)
        self.declare_parameter('camera_hfov', 1.05)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('pose_timeout', 0.5)
        self.declare_parameter('gate_detection_timeout', 2.0)
        self.declare_parameter('max_v', 1.55)
        self.declare_parameter('gate_speed', 0.95)
        self.declare_parameter('box_slow_speed', 0.78)
        self.declare_parameter('max_w', 2.8)
        self.declare_parameter('k_w', 2.8)
        self.declare_parameter('lookahead', 0.95)
        self.declare_parameter('gate_approach', 0.35)
        self.declare_parameter('goal_tolerance', 0.35)
        self.declare_parameter('grid_resolution', 0.14)
        self.declare_parameter('robot_radius', 0.68)
        self.declare_parameter('box_clearance', 0.08)
        self.declare_parameter('inspect_surface_distance', 0.68)
        self.declare_parameter('slow_surface_distance', 0.72)
        self.declare_parameter('inspect_hold_time', 0.0)
        self.declare_parameter('start_enabled', False)
        self.declare_parameter('resume_at_finish', False)

        g = lambda n: self.get_parameter(n).value
        self.field = field_from_params(self)
        self.track_path = WaypointPath(self.field.waypoints)

        self.pose = None
        self.prev_pose = None
        self.pose_t = None
        self.enabled = bool(g('start_enabled'))
        self.phase = 'WAITING_CAMERA'
        self.resume_phase = 'TO_GATE'

        self.gates = {
            gate.id: {
                'id': gate.id,
                'red': np.array(gate.right, dtype=float),
                'green': np.array(gate.left, dtype=float),
                'center': np.array(gate.center, dtype=float),
                'seen': False,
            }
            for gate in self.field.gates
        }
        # Panjang busur referensi masing-masing gerbang di sepanjang lintasan waypoint
        self.gate_s = {}
        for gid, gd in self.gates.items():
            best_s, best_d = 0.0, 1e9
            for idx in range(len(self.track_path.pts)):
                d = float(np.linalg.norm(self.track_path.pts[idx] - gd['center']))
                if d < best_d:
                    best_d, best_s = d, float(self.track_path.S[idx])
            self.gate_s[gid] = best_s

        self.box_poses = {
            b.color: {'pos': np.array([b.x, b.y], dtype=float), 'yaw': float(b.yaw),
                      'hx': float(b.size_x * 0.5), 'hy': float(b.size_y * 0.5)}
            for b in self.field.boxes
        }
        self.last_box_snapshot = {c: v['pos'].copy() for c, v in self.box_poses.items()}

        self.gate_seen_t = None
        self._camera_seen_logged = False
        self.last_camera_proc = 0.0
        self.camera_period = 1.0 / max(1.0, float(g('camera_process_hz')))
        self.camera_height = float(g('camera_height'))
        self.camera_hfov = float(g('camera_hfov'))

        self.max_v = float(g('max_v'))
        self.gate_speed = float(g('gate_speed'))
        self.box_slow_speed = float(g('box_slow_speed'))
        self.max_w = float(g('max_w'))
        self.lookahead = float(g('lookahead'))
        self.k_w = float(g('k_w'))
        self.gate_approach = float(g('gate_approach'))
        self.goal_tol = float(g('goal_tolerance'))
        self.grid = float(g('grid_resolution'))
        self.pose_timeout = float(g('pose_timeout'))
        self.robot_radius = float(g('robot_radius'))
        self.robot_half_width = max(0.50, self.robot_radius * 0.90)
        self.box_clearance = float(g('box_clearance'))
        self.inspect_surf_dist = float(g('inspect_surface_distance'))
        self.slow_surf_dist = float(g('slow_surface_distance'))
        self.inspect_hold = float(g('inspect_hold_time'))

        self.visited = set()
        self.objects_done = set()
        self.target_gate = 1
        self.inspect_start_time = None
        self.inspect_color = None

        if bool(g('resume_at_finish')):
            self.visited = set(self.gates.keys())
            self.objects_done = {'blue', 'green'}
            self.target_gate = None
            self.phase = 'TO_FINISH'

        self.detour_pts = None
        self.detour_index = 0
        self.detour_rejoin_s = 0.0
        self.last_replan_t = -1e9
        self.last_obstacle_check = -1e9
        self.avoiding_active = False

        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.stop_reason = 'none'
        self.blocked_cycles = 0
        self.final_goal = np.array(self.field.finish, dtype=float)

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_status = self.create_publisher(String, '/navigation/status', 10)
        self.pub_path = self.create_publisher(Path, '/navigator/planned_path', 10)

        self.create_subscription(Odometry, '/ground_truth/odom', self.on_pose, 10)
        self.create_subscription(Image, str(g('camera_topic')), self.on_image, qos_profile_sensor_data)
        self.create_subscription(Bool, '/mission/enable', self.on_enable, 10)
        self.create_subscription(String, '/camera/objects', self.on_camera_objects, 10)

        if HAS_TF2_MSGS:
            self.create_subscription(TFMessage, '/gazebo/model_poses', self.on_tf, 10)
            self.create_subscription(TFMessage, '/world/p1_world/pose/info', self.on_tf, 10)
            self.create_subscription(TFMessage, '/tf', self.on_tf, 10)

        self.create_timer(1.0 / float(g('control_rate')), self.loop)
        self.get_logger().info(
            'camera_gate_navigator aktif: referensi waypoint RViz + penghindaran objek real-time + inspeksi LED stabil'
        )

    def on_pose(self, msg):
        p = msg.pose.pose.position
        new_pose = (float(p.x), float(p.y), quat_to_yaw(msg.pose.pose.orientation))
        if self.pose is not None:
            self.prev_pose = self.pose
        self.pose = new_pose
        self.pose_t = now_sec(self)

    def on_tf(self, msg):
        for tf in msg.transforms:
            name = tf.child_frame_id.split('/')[-1].lower()
            tx = float(tf.transform.translation.x)
            ty = float(tf.transform.translation.y)
            tyaw = quat_to_yaw(tf.transform.rotation)
            if 'box_blue' in name:
                if 'blue' in self.box_poses:
                    self.box_poses['blue']['pos'] = np.array([tx, ty], dtype=float)
                    self.box_poses['blue']['yaw'] = tyaw
            elif 'box_green' in name:
                if 'green' in self.box_poses:
                    self.box_poses['green']['pos'] = np.array([tx, ty], dtype=float)
                    self.box_poses['green']['yaw'] = tyaw
            elif 'gate' in name:
                for gid, gate in self.gates.items():
                    if name.startswith(f'gate{gid}_left'):
                        gate['green'] = np.array([tx, ty], dtype=float)
                        gate['center'] = 0.5 * (gate['green'] + gate['red'])
                    elif name.startswith(f'gate{gid}_right'):
                        gate['red'] = np.array([tx, ty], dtype=float)
                        gate['center'] = 0.5 * (gate['green'] + gate['red'])

    def on_camera_objects(self, msg: String):
        d = from_json(msg.data)
        if not d or not isinstance(d, dict):
            return
        boxes = d.get('boxes', {})
        for c in ('blue', 'green'):
            if c in boxes and boxes[c] and len(boxes[c]) >= 2 and c in self.box_poses:
                self.box_poses[c]['pos'] = np.array([float(boxes[c][0]), float(boxes[c][1])], dtype=float)
        gates = d.get('gates', {})
        for gid_str, gdata in gates.items():
            try:
                gid = int(gid_str)
                if gid in self.gates:
                    if 'left' in gdata:
                        self.gates[gid]['green'] = np.array([float(gdata['left'][0]), float(gdata['left'][1])], dtype=float)
                    if 'right' in gdata:
                        self.gates[gid]['red'] = np.array([float(gdata['right'][0]), float(gdata['right'][1])], dtype=float)
                    self.gates[gid]['center'] = 0.5 * (self.gates[gid]['green'] + self.gates[gid]['red'])
            except (ValueError, KeyError):
                pass

    def on_enable(self, msg):
        resume = bool(self.get_parameter('resume_at_finish').value)
        if bool(msg.data) and not self.enabled:
            if resume:
                self.visited = set(self.gates.keys())
                self.objects_done = {'blue', 'green'}
                self.target_gate = None
                self.phase = 'TO_FINISH'
            elif self.visited or self.objects_done or self.resume_phase != 'TO_GATE':
                # Lanjutkan misi dari fase terakhir setelah jeda/SAFE_STOP singkat (jangan reset ke Gerbang 1)
                self.phase = self.resume_phase if self.resume_phase not in ('WAITING_CAMERA', 'SAFE_STOP_POSE', 'SAFE_STOP') else 'TO_GATE'
            else:
                self.visited.clear()
                self.objects_done.clear()
                self.target_gate = 1
                self.detour_pts = None
                self.track_path.reset()
                self.phase = 'TO_GATE'
        elif not bool(msg.data) and self.phase != 'FINISHED':
            if self.phase not in ('WAITING_CAMERA', 'SAFE_STOP_POSE', 'SAFE_STOP'):
                self.resume_phase = self.phase
            self.phase = 'WAITING_CAMERA'
        self.enabled = bool(msg.data)

    def on_image(self, msg):
        now = now_sec(self)
        if now - self.last_camera_proc < self.camera_period:
            return
        self.last_camera_proc = now
        try:
            bgr = image_to_bgr(msg)
            h0, w0 = bgr.shape[:2]
            small = cv2.resize(bgr, (640, 640), interpolation=cv2.INTER_AREA) if max(h0, w0) > 640 else bgr
            hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
            red = cv2.bitwise_or(cv2.inRange(hsv, np.array([0, 85, 35]), np.array([12, 255, 255])),
                                 cv2.inRange(hsv, np.array([168, 85, 35]), np.array([179, 255, 255])))
            green = cv2.inRange(hsv, np.array([35, 55, 30]), np.array([95, 255, 255]))
            kernel = np.ones((3, 3), np.uint8)
            red = cv2.morphologyEx(red, cv2.MORPH_OPEN, kernel)
            green = cv2.morphologyEx(green, cv2.MORPH_OPEN, kernel)
            if self._centers(red) and self._centers(green):
                self.gate_seen_t = now
                if not self._camera_seen_logged:
                    self.get_logger().info('Kamera overhead mendeteksi pasangan gerbang lapangan')
                    self._camera_seen_logged = True
        except Exception as e:
            self.get_logger().warning(f'Pemrosesan kamera gagal: {e}', throttle_duration_sec=3.0)

    @staticmethod
    def _centers(mask, min_area=10, max_area=900):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for c in contours:
            area = cv2.contourArea(c)
            if not min_area <= area <= max_area:
                continue
            (x, y), r = cv2.minEnclosingCircle(c)
            if r >= 2.0:
                out.append((float(x), float(y), float(area)))
        return sorted(out, key=lambda z: z[2], reverse=True)[:24]

    # ------------------------------------------------------------------ Rintangan & A*
    def _obstacles(self, exclude_gate=None):
        circles = []
        other_infl = self.field.ball_radius + self.robot_half_width + 0.10
        for gid, gate in self.gates.items():
            if exclude_gate is not None and gid in (exclude_gate, exclude_gate - 1):
                gap = float(np.linalg.norm(gate['red'] - gate['green']))
                r_tgt = min(self.field.ball_radius + self.robot_half_width + 0.08, gap * 0.455)
                circles.extend([(gate['red'].copy(), r_tgt), (gate['green'].copy(), r_tgt)])
            else:
                circles.extend([(gate['red'].copy(), other_infl), (gate['green'].copy(), other_infl)])
        rects = []
        margin = self.robot_radius + max(self.box_clearance, 0.20)
        for b in self.box_poses.values():
            rects.append((b['pos'].copy(), float(b['yaw']), b['hx'] + margin, b['hy'] + margin))
        return circles, rects

    def _free(self, p, circles, rects, extra: float = 0.0) -> bool:
        wall_margin = self.robot_radius + 0.04 + extra
        half = self.field.size * 0.5 - wall_margin
        if not (-half <= p[0] <= half and -half <= p[1] <= half):
            return False
        for c, r in circles:
            if float(np.linalg.norm(p - c)) < (r + extra):
                return False
        for c, yaw, hx, hy in rects:
            d = p - c
            cs, sn = math.cos(yaw), math.sin(yaw)
            lx, ly = cs * d[0] + sn * d[1], -sn * d[0] + cs * d[1]
            if abs(lx) < (hx + extra) and abs(ly) < (hy + extra):
                return False
        return True

    def _segment_free(self, a, b, circles, rects, step=0.10, extra=0.0) -> bool:
        delta = b - a
        dist = float(np.linalg.norm(delta))
        n = max(2, int(math.ceil(dist / step)))
        for k in range(n + 1):
            if not self._free(a + delta * (k / n), circles, rects, extra=extra):
                return False
        return True

    def _astar(self, start, goal, circles, rects):
        res = self.grid
        half = self.field.size * 0.5
        def cell(p): return (int(round((p[0] + half) / res)), int(round((p[1] + half) / res)))
        def point(c): return np.array([c[0] * res - half, c[1] * res - half], dtype=float)

        s, t = cell(start), cell(goal)
        if not self._free(point(s), circles, rects):
            found = None
            for rad in range(1, 10):
                for dx in range(-rad, rad + 1):
                    for dy in range(-rad, rad + 1):
                        cc = (s[0] + dx, s[1] + dy)
                        if self._free(point(cc), circles, rects):
                            found = cc
                            break
                    if found:
                        break
                if found:
                    break
            if found is None:
                return None
            s = found

        if not self._free(point(t), circles, rects):
            found_t = None
            for rad in range(1, 8):
                for dx in range(-rad, rad + 1):
                    for dy in range(-rad, rad + 1):
                        cc = (t[0] + dx, t[1] + dy)
                        if self._free(point(cc), circles, rects):
                            found_t = cc
                            break
                    if found_t:
                        break
                if found_t:
                    break
            if found_t is None:
                return None
            t = found_t

        track_pts = np.array(self.track_path.pts, dtype=float)
        dirs = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
        pq = [(float(np.linalg.norm(point(s) - point(t))), 0.0, s)]
        came, cost = {}, {s: 0.0}
        closed = set()
        while pq:
            _, _, cur = heapq.heappop(pq)
            if cur in closed:
                continue
            if cur == t:
                break
            closed.add(cur)
            for dx, dy in dirs:
                nxt = (cur[0] + dx, cur[1] + dy)
                q = point(nxt)
                if not self._free(q, circles, rects):
                    continue
                if dx and dy and (
                    not self._free(point((cur[0] + dx, cur[1])), circles, rects)
                    or not self._free(point((cur[0], cur[1] + dy)), circles, rects)
                ):
                    continue
                step = res * (math.sqrt(2.0) if dx and dy else 1.0)
                # Penalti lembut deviasi dari garis utama agar robot tetap rapat ke alur referensi
                track_dev = float(np.min(np.linalg.norm(track_pts - q, axis=1)))
                ng = cost[cur] + step + 0.25 * step * min(3.0, track_dev)
                if ng < cost.get(nxt, 1e9):
                    cost[nxt] = ng
                    came[nxt] = cur
                    heapq.heappush(pq, (ng + float(np.linalg.norm(q - point(t))), ng, nxt))

        if t not in cost:
            return None
        cells = [t]
        while cells[-1] != s:
            cells.append(came[cells[-1]])
        cells.reverse()
        start_pt = np.asarray(start, dtype=float)
        if self._free(start_pt, circles, rects):
            out = [start_pt] + [point(c) for c in cells[1:-1]] + [point(t)]
        else:
            out = [point(c) for c in cells]

        pruned = [out[0]]
        i = 0
        while i < len(out) - 1:
            j = len(out) - 1
            while j > i + 1:
                if self._segment_free(out[i], out[j], circles, rects, step=0.08):
                    break
                j -= 1
            pruned.append(out[j])
            i = j
        return pruned

    @staticmethod
    def _chaikin(points, iterations=2):
        pts = np.asarray(points, dtype=float)
        if len(pts) < 3:
            return pts.copy()
        for _ in range(iterations):
            out = [pts[0]]
            for a, b in zip(pts[:-1], pts[1:]):
                out.extend((0.75 * a + 0.25 * b, 0.25 * a + 0.75 * b))
            out.append(pts[-1])
            pts = np.asarray(out, dtype=float)
        return pts

    @staticmethod
    def _resample_polyline(points, spacing=0.12):
        pts = np.asarray(points, dtype=float)
        if len(pts) < 2:
            return pts.copy()
        result = [pts[0].copy()]
        for a, b in zip(pts[:-1], pts[1:]):
            length = float(np.linalg.norm(b - a))
            n = max(1, int(math.ceil(length / spacing)))
            result.extend(a + (b - a) * (k / n) for k in range(1, n + 1))
        return np.asarray(result, dtype=float)

    def _smooth_safe_route(self, points, circles, rects, spacing=0.12):
        raw = np.asarray(points, dtype=float)
        if len(raw) < 3:
            return self._resample_polyline(raw, spacing)
        candidate = self._resample_polyline(self._chaikin(raw, 2), spacing)
        for a, b in zip(candidate[:-1], candidate[1:]):
            if not self._segment_free(a, b, circles, rects, step=0.08):
                return self._resample_polyline(raw, spacing)
        return candidate

    def _plan_detour(self, start_xy, s_c, circles, rects):
        """Cari titik aman berikutnya di alur referensi RViz lalu rencanakan jalur A* menghindari rintangan."""
        rejoin_s = min(self.track_path.length, s_c + 2.5)
        rejoin_pt = np.array(self.track_path.point_at(rejoin_s), dtype=float)
        s_max = min(self.track_path.length, s_c + 2.5)
        s_scan = min(s_max, s_c + 0.30)
        while s_scan <= s_max:
            pt = np.array(self.track_path.point_at(s_scan), dtype=float)
            pt_ahead = np.array(self.track_path.point_at(min(self.track_path.length, s_scan + 0.35)), dtype=float)
            if self._free(pt, circles, rects, extra=0.04) and self._free(pt_ahead, circles, rects, extra=0.03):
                rejoin_s = s_scan
                rejoin_pt = pt
                break
            if self._free(pt, circles, rects, extra=-0.05):
                rejoin_s = s_scan
                rejoin_pt = pt
            s_scan += 0.20

        raw = self._astar(start_xy, rejoin_pt, circles, rects)
        if raw is None or len(raw) == 0:
            return None, rejoin_s

        track_pts = np.array(self.track_path.pts, dtype=float)
        filtered = [p for p in raw if float(np.min(np.linalg.norm(track_pts - p, axis=1))) <= 2.5]
        if len(filtered) < 2:
            filtered = raw
        return self._smooth_safe_route(filtered, circles, rects), rejoin_s

    def _track_ahead_blocked(self, x, y, s_c, circles, rects) -> bool:
        """Periksa apakah segmen jalur referensi RViz di depan terhalang objek atau terlalu dekat kotak."""
        s_end = min(self.track_path.length, s_c + 1.8)
        s = s_c + 0.20
        while s <= s_end:
            pt = np.array(self.track_path.point_at(s), dtype=float)
            if not self._free(pt, circles, rects):
                return True
            s += 0.18
        lk = np.array(self.track_path.point_at(min(self.track_path.length, s_c + self.lookahead)), dtype=float)
        if not self._segment_free(np.array([x, y]), lk, circles, rects, step=0.12):
            return True
        return False

    def _min_surface_clearance(self, x: float, y: float):
        """Jarak permukaan terdekat dari bodi robot ke kotak dan bola bukan-target."""
        best = float('inf')
        for b in self.box_poses.values():
            d = _rect_distance(x, y, b['pos'][0], b['pos'][1], b['yaw'], b['hx'], b['hy']) - self.robot_radius
            best = min(best, d)
        for gid, gate in self.gates.items():
            if self.phase == 'TO_GATE' and self.target_gate is not None and gid in (self.target_gate, self.target_gate - 1):
                continue
            for key in ('red', 'green'):
                d = float(np.linalg.norm(np.array([x, y]) - gate[key])) - self.field.ball_radius - self.robot_half_width
                best = min(best, d)
        return best

    def _publish_path(self, s_c: float):
        if self.pose is None:
            return
        x, y, _ = self.pose
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        p0 = PoseStamped()
        p0.header = msg.header
        p0.pose.position.x, p0.pose.position.y, p0.pose.position.z = float(x), float(y), 0.05
        p0.pose.orientation.w = 1.0
        msg.poses.append(p0)

        s_start = s_c
        if self.detour_pts is not None and len(self.detour_pts) > 0:
            for pt in self.detour_pts[self.detour_index:]:
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(pt[0]), float(pt[1]), 0.05
                ps.pose.orientation.w = 1.0
                msg.poses.append(ps)
            s_start = max(s_c, self.detour_rejoin_s)

        s = s_start
        while s <= self.track_path.length:
            pt = self.track_path.point_at(s)
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(pt[0]), float(pt[1]), 0.05
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
            s += 0.35

        p_end = PoseStamped()
        p_end.header = msg.header
        p_end.pose.position.x = float(self.final_goal[0])
        p_end.pose.position.y = float(self.final_goal[1])
        p_end.pose.position.z = 0.05
        p_end.pose.orientation.w = 1.0
        msg.poses.append(p_end)

        self.pub_path.publish(msg)

    def _check_gate_crossing(self, s_c: float):
        if self.target_gate is None or self.target_gate not in self.gates:
            return False
        gate = self.gates[self.target_gate]
        center = gate['center']
        x, y = self.pose[0], self.pose[1]
        gate_width = float(np.linalg.norm(gate['green'] - gate['red']))
        dist_to_center = float(np.linalg.norm(np.array([x, y]) - center))

        crossed = False
        if self.prev_pose is not None:
            a = np.array(self.prev_pose[:2], dtype=float)
            b = np.array(self.pose[:2], dtype=float)
            q = np.array(gate['red'], dtype=float)
            r = np.array(gate['green'], dtype=float)
            def orient(p1, p2, p3):
                return float(np.cross(p2 - p1, p3 - p1))
            crossed = (
                orient(a, b, q) * orient(a, b, r) <= 0.0
                and orient(q, r, a) * orient(q, r, b) <= 0.0
                and float(np.linalg.norm(b - a)) > 1e-4
            )

        return crossed or dist_to_center < 0.14

    def _follow_detour_target(self, x: float, y: float):
        pts = np.asarray(self.detour_pts, dtype=float)
        lo = min(max(0, self.detour_index), len(pts) - 1)
        hi = min(len(pts), lo + 30)
        d2 = (pts[lo:hi, 0] - x) ** 2 + (pts[lo:hi, 1] - y) ** 2
        self.detour_index = max(self.detour_index, lo + int(np.argmin(d2)))
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1) if len(pts) > 1 else np.array([0.0])
        arc = np.concatenate(([0.0], np.cumsum(seg)))
        rem = max(0.0, float(arc[-1] - arc[self.detour_index]))
        dist_end = float(np.linalg.norm(pts[-1] - np.array([x, y])))
        if rem < 0.35 or dist_end < 0.45:
            return None, True
        eff_la = 0.40 if self.phase == 'TO_GATE' else self.lookahead
        target_s = min(float(arc[self.detour_index]) + eff_la, float(arc[-1]))
        ti = min(int(np.searchsorted(arc, target_s, side='right')), len(pts) - 1)
        if ti <= 0:
            return pts[0], False
        seg_len = float(arc[ti] - arc[ti - 1])
        frac = 0.0 if seg_len < 1e-9 else (target_s - float(arc[ti - 1])) / seg_len
        pt = pts[ti - 1] + (pts[ti] - pts[ti - 1]) * max(0.0, min(1.0, frac))
        return pt, False

    def _latch_finished(self, cmd: Twist):
        self.phase = 'FINISHED'
        self.detour_pts = None
        self.avoiding_active = False
        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.pub_cmd.publish(cmd)
        self.get_logger().info('Robot tiba di FINISH dan berhenti penuh! Seluruh misi selesai.')
        self._status(0.0, 0.0)

    def loop(self):
        now = now_sec(self)
        cmd = Twist()

        if self.phase == 'FINISHED':
            self.last_cmd_v = 0.0
            self.last_cmd_w = 0.0
            self.pub_cmd.publish(cmd)
            self._status()
            return

        if not self.enabled:
            self.phase = 'WAITING_CAMERA'
            self.last_cmd_v = 0.0
            self.last_cmd_w = 0.0
            self.pub_cmd.publish(cmd)
            self._status()
            return

        if self.pose is None or self.pose_t is None or (now - self.pose_t > self.pose_timeout):
            if self.phase not in ('SAFE_STOP_POSE', 'SAFE_STOP'):
                self.resume_phase = self.phase
            self.phase = 'SAFE_STOP_POSE'
            self.last_cmd_v = 0.0
            self.last_cmd_w = 0.0
            self.pub_cmd.publish(cmd)
            self._status()
            return

        if self.phase == 'SAFE_STOP_POSE':
            self.phase = self.resume_phase if self.resume_phase not in ('SAFE_STOP_POSE', 'WAITING_CAMERA') else 'TO_GATE'

        x, y, yaw = self.pose
        s_c, _ = self.track_path.closest(x, y)
        remaining = max(0.0, self.track_path.length - s_c)
        dist_finish = float(np.linalg.norm(np.array([x, y]) - self.final_goal))

        if self.phase in ('WAITING_CAMERA', 'SELECT_GATE'):
            self.phase = 'TO_GATE'

        # ---- FASE JEDA INSPEKSI KOTAK BIRU / HIJAU (BERHENTI STABIL, LED MENYALA)
        if self.phase in ('INSPECT_BLUE', 'INSPECT_GREEN'):
            if self.inspect_start_time is None:
                self.inspect_start_time = now
            if now - self.inspect_start_time >= self.inspect_hold:
                if self.inspect_color:
                    self.objects_done.add(self.inspect_color)
                self.get_logger().info(
                    f'Inspeksi kotak {str(self.inspect_color).upper()} selesai; lanjut jalan tanpa menabrak objek'
                )
                self.inspect_color = None
                self.inspect_start_time = None
                if self.resume_phase == 'TO_BLUE' and 'blue' in self.objects_done:
                    if 'green' not in self.objects_done and 'blue' in self.box_poses and 'green' in self.box_poses:
                        self.phase = 'TO_BOX_MID'
                    else:
                        self.phase = 'TO_GREEN' if 'green' not in self.objects_done else 'TO_FINISH'
                    self.detour_pts = None
                elif self.resume_phase == 'TO_GREEN' and 'green' in self.objects_done:
                    self.phase = 'TO_FINISH'
                    self.detour_pts = None
                else:
                    self.phase = self.resume_phase if self.resume_phase not in ('INSPECT_BLUE', 'INSPECT_GREEN') else 'TO_GATE'
            else:
                self.last_cmd_v = 0.0
                self.last_cmd_w = 0.0
                self.pub_cmd.publish(cmd)
                self._status(0.0, 0.0)
                return

        # ---- CEK KEDEKATAN DENGAN KOTAK BIRU / HIJAU (MELAMBAT TANPA BERHENTI AGAR KOMPETITIF)
        near_box_slow = False
        for color in ('blue', 'green'):
            if color in self.objects_done or color not in self.box_poses:
                continue
            b = self.box_poses[color]
            surf_d = _rect_distance(x, y, b['pos'][0], b['pos'][1], b['yaw'], b['hx'], b['hy']) - self.robot_radius
            if surf_d <= self.inspect_surf_dist:
                if self.inspect_hold <= 0.0:
                    self.objects_done.add(color)
                    near_box_slow = True
                    self.get_logger().info(
                        f'Melewati kotak {color.upper()} (celah={surf_d:.2f} m) dengan pelan tanpa berhenti'
                    )
                    if self.phase == 'TO_GREEN' and color == 'green':
                        self.phase = 'TO_FINISH'
                        self.detour_pts = None
                else:
                    self.resume_phase = self.phase
                    self.inspect_color = color
                    self.phase = 'INSPECT_BLUE' if color == 'blue' else 'INSPECT_GREEN'
                    self.inspect_start_time = now
                    self.last_cmd_v = 0.0
                    self.last_cmd_w = 0.0
                    self.pub_cmd.publish(cmd)
                    self.get_logger().info(
                        f'Dekat kotak {color.upper()} (celah={surf_d:.2f} m). Berhenti sejenak memastikan LED {color.upper()} menyala...'
                    )
                    self._status(0.0, 0.0)
                    return
            elif surf_d <= self.slow_surf_dist:
                near_box_slow = True

        # ---- UPDATE GERBANG & TRANSISI FASE
        if self.phase == 'TO_GATE':
            if len(self.visited) >= len(self.gates) or (self.target_gate is not None and self.target_gate > len(self.gates)):
                self.phase = 'TO_BLUE' if 'blue' not in self.objects_done else ('TO_GREEN' if 'green' not in self.objects_done else 'TO_FINISH')
                self.get_logger().info('Semua 10 gerbang dilewati! Lanjut menuju area objek & finish')
            elif self._check_gate_crossing(s_c):
                self.visited.add(self.target_gate)
                self.get_logger().info(f'Gerbang {self.target_gate} dilewati ({len(self.visited)}/{len(self.gates)})')
                self.target_gate += 1
                if self.target_gate > len(self.gates):
                    self.phase = 'TO_BLUE' if 'blue' not in self.objects_done else ('TO_GREEN' if 'green' not in self.objects_done else 'TO_FINISH')
                    self.get_logger().info('Semua 10 gerbang dilewati! Lanjut menuju area objek & finish')

        elif self.phase == 'TO_BLUE':
            if 'blue' in self.box_poses:
                b = self.box_poses['blue']
                blue_side = b['pos'] + np.array([(b['hx'] + self.robot_radius + 0.40), -0.25], dtype=float)
                if float(np.linalg.norm(np.array([x, y]) - blue_side)) <= 0.60:
                    self.objects_done.add('blue')
                    self.phase = 'TO_BOX_MID' if ('green' in self.box_poses and 'green' not in self.objects_done) else 'TO_FINISH'
                    self.detour_pts = None
            elif 'blue' in self.objects_done:
                self.phase = 'TO_BOX_MID' if ('green' in self.box_poses and 'green' not in self.objects_done) else 'TO_FINISH'
        elif self.phase == 'TO_BOX_MID':
            if 'green' in self.objects_done:
                self.phase = 'TO_FINISH'
            elif 'blue' in self.box_poses and 'green' in self.box_poses:
                box_mid = 0.5 * (self.box_poses['blue']['pos'] + self.box_poses['green']['pos'])
                circles_m, rects_m = self._obstacles(exclude_gate=None)
                if (not self._free(box_mid, circles_m, rects_m)) or float(np.linalg.norm(np.array([x, y]) - box_mid)) <= 0.45:
                    self.phase = 'TO_FINISH'
                    self.detour_pts = None
            else:
                self.phase = 'TO_FINISH'
        elif self.phase == 'TO_GREEN' and 'green' in self.objects_done:
            self.phase = 'TO_FINISH'

        # ---- DETEKSI TIBA DI FINISH (BERHENTI TOTAL, JANGAN BERPUTAR!)
        heading_vec = np.array([math.cos(yaw), math.sin(yaw)])
        to_finish = self.final_goal - np.array([x, y])
        passed_finish_plane = float(np.dot(to_finish, heading_vec)) <= 0.0
        at_end_of_track = remaining <= 0.30 and (dist_finish <= self.goal_tol + 0.25 or passed_finish_plane)
        if dist_finish <= self.goal_tol or (self.phase == 'TO_FINISH' and at_end_of_track) or (remaining <= 0.20 and dist_finish <= 0.70):
            self._latch_finished(cmd)
            return

        # ---- RINTANGAN REAL-TIME & NAVIGASI BERBASIS KAMERA (GATE-KE-GATE, TANPA WAYPOINT RVIZ)
        active_gate = self.target_gate if self.phase == 'TO_GATE' else None
        circles, rects = self._obstacles(exclude_gate=active_gate)

        box_moved = False
        for c, b in self.box_poses.items():
            prev = self.last_box_snapshot.get(c, b['pos'])
            if float(np.linalg.norm(b['pos'] - prev)) >= 0.12:
                box_moved = True
                self.last_box_snapshot[c] = b['pos'].copy()

        # Tentukan tujuan aktif murni dari posisi gerbang & kotak kamera (bukan waypoint RViz)
        if self.phase == 'TO_GATE' and self.target_gate in self.gates:
            goal_xy = self.gates[self.target_gate]['center'].copy()
        elif self.phase == 'TO_BLUE' and 'blue' in self.box_poses:
            b = self.box_poses['blue']
            # Titik pendekatan aman di samping kanan-bawah kotak biru agar garis ke titik tengah bebas hambatan
            goal_xy = b['pos'] + np.array([(b['hx'] + self.robot_radius + 0.40), -0.25], dtype=float)
        elif self.phase == 'TO_BOX_MID' and 'blue' in self.box_poses and 'green' in self.box_poses:
            # Lewati titik tengah antara box biru dan box hijau agar tidak melebar ke luar
            goal_xy = 0.5 * (self.box_poses['blue']['pos'] + self.box_poses['green']['pos'])
        elif self.phase == 'TO_GREEN' and 'green' in self.box_poses:
            b = self.box_poses['green']
            # Titik pendekatan aman menghadap titik tengah biru-hijau / arah datang robot
            ref_pt = (0.5 * (self.box_poses['blue']['pos'] + b['pos'])) if 'blue' in self.box_poses else np.array([x, y], dtype=float)
            dvec = ref_pt - b['pos']
            dn = float(np.linalg.norm(dvec))
            uvec = (dvec / dn) if dn > 1e-4 else np.array([0.0, 1.0], dtype=float)
            goal_xy = b['pos'] + uvec * (max(b['hx'], b['hy']) + self.robot_radius + 0.30)
        else:
            goal_xy = self.final_goal.copy()

        start_xy = np.array([x, y], dtype=float)
        straight_free = self._segment_free(start_xy, goal_xy, circles, rects, step=0.12, extra=0.02)

        # Re-evaluasi jalur A* jika jalur lurus terhalang atau objek bergerak
        if self.detour_pts is not None:
            rem_pts = self.detour_pts[self.detour_index:]
            detour_blocked = any(not self._free(p, circles, rects, extra=-0.04) for p in rem_pts)
            goal_changed = float(np.linalg.norm(self.detour_pts[-1] - goal_xy)) > 0.45
            if straight_free and not detour_blocked:
                self.detour_pts = None
                self.avoiding_active = False
            elif box_moved or goal_changed or (detour_blocked and now - self.last_replan_t > 0.35):
                self.last_replan_t = now
                raw = self._astar(start_xy, goal_xy, circles, rects)
                if raw is not None and len(raw) > 0:
                    self.detour_pts = self._smooth_safe_route(raw, circles, rects)
                    self.detour_index = 0
        elif not straight_free and (box_moved or now - self.last_obstacle_check >= 0.30):
            self.last_obstacle_check = now
            raw = self._astar(start_xy, goal_xy, circles, rects)
            if raw is not None and len(raw) > 0:
                self.detour_pts = self._smooth_safe_route(raw, circles, rects)
                self.detour_index = 0
                self.last_replan_t = now
                self.avoiding_active = True

        # ---- TENTUKAN TITIK TARGET (JALUR A* ATAU LANGSUNG KE TARGET GERBANG/FINISH)
        target_pt = None
        if self.detour_pts is not None:
            target_pt, detour_done = self._follow_detour_target(x, y)
            if detour_done:
                self.detour_pts = None
                self.avoiding_active = False

        if target_pt is None:
            self.avoiding_active = False
            tx, ty = float(goal_xy[0]), float(goal_xy[1])
        else:
            self.avoiding_active = True
            tx, ty = float(target_pt[0]), float(target_pt[1])

        alpha = wrap(math.atan2(float(ty - y), float(tx - x)) - yaw)

        # ---- KECEPATAN LINEAR & PERLINDUNGAN KONTAK LOKAL
        v_target = self.max_v
        if self.phase == 'TO_GATE' and self.target_gate in self.gates:
            gate_c = self.gates[self.target_gate]['center']
            if float(np.linalg.norm(gate_c - np.array([x, y]))) < 1.35:
                v_target = min(v_target, self.gate_speed)
        if near_box_slow:
            v_target = min(v_target, self.box_slow_speed)
        if self.phase == 'TO_FINISH' and dist_finish < 1.8:
            v_target = min(v_target, max(0.22, dist_finish * 0.55))

        heading_factor = math.cos(max(-math.pi, min(math.pi, alpha)) * 0.5) ** 2
        v = v_target * max(0.35, heading_factor)
        if abs(alpha) > math.radians(95):
            v = min(v, 0.25)

        w = max(-self.max_w, min(self.max_w, self.k_w * alpha))

        # Jaga jarak aman dari bola gerbang agar tidak menyerempet saat berbelok
        for gate in self.gates.values():
            for key in ('red', 'green'):
                vec = np.array([x, y]) - gate[key]
                dist_b = float(np.linalg.norm(vec))
                clear_b = dist_b - self.field.ball_radius - self.robot_half_width
                if clear_b < 0.135 and dist_b > 1e-4:
                    desired_away = math.atan2(vec[1], vec[0])
                    w += 6.0 * (0.135 - clear_b) * math.sin(wrap(desired_away - yaw))
        w = max(-self.max_w, min(self.max_w, w))

        # Penjaga lokal jarak permukaan rintangan: perlambat ringan hanya jika sangat mepet
        surf_clear = self._min_surface_clearance(x, y)
        self.stop_reason = 'none'
        if surf_clear < 0.18:
            v *= max(0.50, surf_clear / 0.18)
            self.avoiding_active = True

        # Cek busur prediksi pendek agar tidak menabrak objek mendadak
        arc_blocked = False
        if v > 0.05:
            px, py, pyaw = x, y, yaw
            horizon = min(0.55, max(0.22, v * 0.5))
            steps = 6
            dt_step = horizon / steps / max(0.10, v)
            for _ in range(steps):
                if abs(w) < 1e-4:
                    px += v * math.cos(pyaw) * dt_step
                    py += v * math.sin(pyaw) * dt_step
                else:
                    pyaw_n = pyaw + w * dt_step
                    px += (v / w) * (math.sin(pyaw_n) - math.sin(pyaw))
                    py += -(v / w) * (math.cos(pyaw_n) - math.cos(pyaw))
                    pyaw = pyaw_n
                if not self._free(np.array([px, py]), circles, rects, extra=-0.10):
                    arc_blocked = True
                    break

        if arc_blocked and surf_clear < 0.02:
            # Cek apakah titik sedikit di depan masih menjauh dari rintangan; hanya tahan v=0 jika benar-benar mepet & mengarah ke rintangan
            ahead_pt = np.array([x + 0.15 * math.cos(yaw), y + 0.15 * math.sin(yaw)])
            moving_away = self._min_surface_clearance(ahead_pt[0], ahead_pt[1]) > surf_clear + 0.01
            if not moving_away:
                self.blocked_cycles += 1
                self.stop_reason = 'avoiding_close_obstacle'
                self.avoiding_active = True
                v = 0.25 if self.phase in ('TO_BLUE', 'TO_BOX_MID', 'TO_GREEN', 'TO_FINISH') else 0.0
                if now - self.last_replan_t > 0.4:
                    self.last_replan_t = now
                    new_pts, rejoin_s = self._plan_detour(np.array([x, y]), s_c, circles, rects)
                    if new_pts is not None and len(new_pts) > 0:
                        self.detour_pts = new_pts
                        self.detour_index = 0
                        self.detour_rejoin_s = rejoin_s
                # Pilih arah putar ke sisi yang lebih lapang
                probes = []
                for sign in (1.0, -1.0):
                    ang = yaw + sign * 0.9
                    probe = np.array([x, y]) + 1.0 * np.array([math.cos(ang), math.sin(ang)])
                    probes.append((self._free(probe, circles, rects, extra=-0.08), self._min_surface_clearance(probe[0], probe[1]), sign))
                probes.sort(key=lambda it: (it[0], it[1]), reverse=True)
                w = probes[0][2] * max(0.45, min(0.95, abs(w)))
            else:
                self.blocked_cycles = 0
        else:
            self.blocked_cycles = 0

        dv = max(-0.12, min(0.12, float(v) - self.last_cmd_v))
        dw = max(-0.35, min(0.35, float(w) - self.last_cmd_w))
        v = self.last_cmd_v + dv
        w = self.last_cmd_w + dw
        if arc_blocked and surf_clear < 0.02 and self.stop_reason == 'avoiding_close_obstacle':
            if self.phase not in ('TO_BLUE', 'TO_BOX_MID', 'TO_GREEN', 'TO_FINISH'):
                v = 0.0

        self.last_cmd_v, self.last_cmd_w = float(v), float(w)
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub_cmd.publish(cmd)

        self._publish_path(s_c)
        progress = min(1.0, (len(self.visited) + len(self.objects_done)) / max(1.0, float(len(self.gates) + 2)))
        self._status(v, w, progress=progress)

    def _status(self, v=0.0, w=0.0, progress=0.0):
        if self.phase in ('SAFE_STOP_POSE', 'SAFE_STOP'):
            state = 'SAFE_STOP'
        elif self.phase in ('INSPECT_BLUE', 'INSPECT_GREEN'):
            state = 'OBJECT_DETECTED'
        elif self.phase in ('TO_GATE', 'TO_BLUE', 'TO_GREEN', 'TO_FINISH'):
            state = 'AVOIDING' if self.avoiding_active else 'NAVIGATING'
        else:
            state = self.phase

        if self.phase == 'FINISHED':
            progress = 1.0

        m = String()
        m.data = to_json({
            'state': state,
            'phase': self.phase,
            'v': round(float(v), 3),
            'w': round(float(w), 3),
            'progress': round(float(progress), 3),
            'gate': self.target_gate,
            'gates_passed': len(self.visited),
            'gates_total': len(self.gates),
            'objects_done': sorted(self.objects_done),
            'camera_gates_seen': sum(1 for g in self.gates.values() if g['seen']),
        })

        try:
            payload = json.loads(m.data)
            payload['stop_reason'] = self.stop_reason
            payload['blocked_cycles'] = int(self.blocked_cycles)
            if self.pose is not None:
                payload['goal_distance'] = round(
                    float(np.linalg.norm(self.final_goal - np.asarray(self.pose[:2]))), 3
                )
            m.data = json.dumps(payload, separators=(',', ':'))
        except Exception:
            pass
        self.pub_status.publish(m)

    def destroy_node(self):
        try:
            self.pub_cmd.publish(Twist())
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraGateNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
