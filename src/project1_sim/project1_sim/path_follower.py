"""Node path_follower: mengikuti waypoint + menghindari rintangan -> /cmd_vel. Logika di core/navigation.py."""
import math
import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String
try:
    from tf2_msgs.msg import TFMessage
    HAS_TF2_MSGS = True
except ImportError:
    TFMessage = None
    HAS_TF2_MSGS = False


from .core.localization import PoseCorrector, ScanMatcher
from .core.navigation import NavParams, PathFollower
from .ros_helpers import (declare_field_params, field_from_params, from_json, now_sec, quat_to_yaw, to_json)


class PathFollowerNode(Node):
    def __init__(self):
        super().__init__("path_follower")
        declare_field_params(self)
        defaults = NavParams()
        for k, v in defaults.__dict__.items():
            self.declare_parameter(k, v)
        self.declare_parameter("pose_source", "localizer")    # localizer | odom | ground_truth
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("sensor_timeout", 0.6)
        self.declare_parameter("allow_sensorless", True)
        self.declare_parameter("pose_timeout", 0.5)
        self.declare_parameter("start_enabled", False)         # True: jalan tanpa menunggu mission_manager
        self.declare_parameter("inspect_radius", 0.70)
        self.declare_parameter("inspect_duration", 2.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        params = NavParams(**{k: type(v)(g(k)) for k, v in defaults.__dict__.items()})
        self.field = field_from_params(self)
        self.follower = PathFollower(self.field.waypoints, params)
        self.pose_source = g("pose_source")
        self.sensor_timeout, self.pose_timeout = float(g("sensor_timeout")), float(g("pose_timeout"))
        self.allow_sensorless = bool(g("allow_sensorless"))
        self.enabled = bool(g("start_enabled"))
        self.inspect_radius = float(g("inspect_radius"))
        self.inspect_duration = float(g("inspect_duration"))
        self.boxes = {b.color: (b.x, b.y) for b in self.field.boxes}
        self.inspected_boxes = set()
        self.inspecting_box = None
        self.inspect_start_time = None
        # jalur odom murni (cadangan) memakai koreksi nol
        self.raw = PoseCorrector(ScanMatcher([], []), self.field.start)
        self.pose = None
        self.pose_t = None
        self.obst = np.zeros((0, 2))
        self.obst_valid = False
        self.obst_t = None
        self.last_t = None
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_status = self.create_publisher(String, "/navigation/status", 10)
        self.create_subscription(PoseArray, "/obstacle/points", self.on_points, 10)
        self.create_subscription(String, "/obstacle/status", self.on_obst_status, 10)
        self.create_subscription(PoseStamped, "/localization/pose", self.on_loc_pose, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_gt, 20)
        self.create_subscription(Bool, "/mission/enable", self.on_enable, 10)
        self.create_subscription(Empty, "/navigation/reset", self.on_reset, 1)
        if HAS_TF2_MSGS:
            self.create_subscription(TFMessage, "/gazebo/model_poses", self.on_tf, 10)
            self.create_subscription(TFMessage, "/world/p1_world/pose/info", self.on_tf, 10)
            self.create_subscription(TFMessage, "/tf", self.on_tf, 10)
        self.create_timer(1.0 / float(g("control_rate")), self.loop)
        self.get_logger().info(
            f"path_follower siap: {len(self.field.waypoints)} waypoint, obstacle_source=field_geometry_no_lidar, panjang jalur {self.follower.path.length:.1f} m, "
            f"pose_source={self.pose_source}")

    # ---- callback
    def _set_pose(self, x, y, yaw):
        self.pose, self.pose_t = (x, y, yaw), now_sec(self)

    def on_loc_pose(self, m: PoseStamped):
        if self.pose_source == "localizer":
            self._set_pose(m.pose.position.x, m.pose.position.y, quat_to_yaw(m.pose.orientation))

    def on_odom(self, m: Odometry):
        if self.pose_source == "odom":
            p = m.pose.pose
            self._set_pose(*self.raw.raw_map_pose(p.position.x, p.position.y, quat_to_yaw(p.orientation)))

    def on_gt(self, m: Odometry):
        if self.pose_source == "ground_truth":
            p = m.pose.pose
            self._set_pose(p.position.x, p.position.y, quat_to_yaw(p.orientation))

    def on_points(self, m: PoseArray):
        self.obst = np.array([[p.position.x, p.position.y] for p in m.poses]).reshape(-1, 2)
        self.obst_t = now_sec(self)

    def on_obst_status(self, m: String):
        d = from_json(m.data)
        self.obst_valid = bool(d and d.get("valid"))

    def on_enable(self, m: Bool):
        self.enabled = bool(m.data)

    def on_reset(self, _m):
        self.follower.reset()
        self.inspected_boxes.clear()
        self.inspecting_box = None
        self.inspect_start_time = None
        self.get_logger().info("navigasi di-reset")

    def on_tf(self, msg):
        for tf in msg.transforms:
            name = tf.child_frame_id.split("/")[-1].lower()
            if "box_blue" in name or name == "box_blue":
                self.boxes["blue"] = (float(tf.transform.translation.x), float(tf.transform.translation.y))
            elif "box_green" in name or name == "box_green":
                self.boxes["green"] = (float(tf.transform.translation.x), float(tf.transform.translation.y))

    # ---- obstacles dari geometri lapangan (tanpa LiDAR)
    def _field_obstacles_in_base(self):
        """Sampel permukaan bola gate, kotak, dan dinding dari field.yaml ke frame base_link.

        Ini adalah model rintangan simulasi, bukan klaim deteksi visual real-time. Titik
        hanya dikirim ke pengendali bila berada dekat robot sehingga tidak menarik jalur
        menjauhi objek yang jauh.
        """
        if self.pose is None:
            return np.zeros((0, 2), dtype=float)
        x, y, yaw = self.pose
        c, sn = np.cos(yaw), np.sin(yaw)
        pts = []
        # Bola merah/hijau gate: sampel permukaan tiap 30 derajat.
        for gx, gy, radius in self.field.circles():
            for a in np.linspace(0.0, 2.0 * np.pi, 12, endpoint=False):
                pts.append((gx + radius * np.cos(a), gy + radius * np.sin(a)))
        # Kotak: sampel keliling persegi panjang dengan koordinat dinamis dari self.boxes
        for box in self.field.rectangles():
            bx, by = self.boxes.get(box.color, (box.x, box.y))
            cb, sb = np.cos(box.yaw), np.sin(box.yaw)
            hx, hy = box.size_x * 0.5, box.size_y * 0.5
            corners = [(-hx,-hy),(hx,-hy),(hx,hy),(-hx,hy)]
            world_corners = [(bx + cb*px - sb*py, by + sb*px + cb*py) for px,py in corners]
            for i in range(4):
                ax, ay = world_corners[i]; bx_c, by_c = world_corners[(i+1)%4]
                length = np.hypot(bx_c-ax, by_c-ay)
                count = max(2, int(np.ceil(length / 0.04)))
                for t in np.linspace(0.0, 1.0, count):
                    pts.append((ax + t*(bx_c-ax), ay + t*(by_c-ay)))
        # Dinding: sampel tiap 5 cm di garis batas, agak di sisi dalam arena.
        half = self.field.size * 0.5 - 0.015
        count = max(2, int(np.ceil(self.field.size / 0.05)))
        for t in np.linspace(-half, half, count):
            pts.extend([(t,-half),(t,half),(-half,t),(half,t)])
        arr = np.asarray(pts, dtype=float).reshape(-1, 2)
        dx, dy = arr[:,0]-x, arr[:,1]-y
        dist = np.hypot(dx,dy)
        # Local planning range; farther objects do not affect current steering.
        keep = dist < 0.85
        dx, dy = dx[keep], dy[keep]
        bx = c*dx + sn*dy
        by = -sn*dx + c*dy
        return np.column_stack((bx,by)) if len(bx) else np.zeros((0,2), dtype=float)

    # ---- loop kontrol
    def loop(self):
        now = now_sec(self)
        dt = 0.05 if self.last_t is None else max(min(now - self.last_t, 0.2), 1e-3)
        self.last_t = now
        cmd = Twist()
        if self.pose is None or (now - self.pose_t) > self.pose_timeout:
            self._publish_status("SAFE_STOP" if self.enabled and self.pose is not None else "IDLE", cmd, None,
                                 "pose tidak tersedia" if self.pose is not None else "")
            self.pub_cmd.publish(cmd)
            return

        # Cek apakah robot berada dekat kotak misi yang belum diinspeksi (berhenti sebentar, nyala LED)
        x, y, yaw = self.pose
        if self.enabled and not self.follower.finished:
            if self.inspecting_box is None:
                for color, (bx, by) in self.boxes.items():
                    if color not in self.inspected_boxes:
                        dist = math.hypot(x - bx, y - by)
                        if dist <= self.inspect_radius:
                            self.inspecting_box = color
                            self.inspect_start_time = now
                            self.get_logger().info(
                                f"Mendekati objek {color.upper()} (jarak {dist:.2f} m). Berhenti sebentar & menyalakan LED {color.upper()}...")
                            break

            if self.inspecting_box is not None:
                elapsed = now - self.inspect_start_time
                if elapsed < self.inspect_duration:
                    cmd.linear.x, cmd.angular.z = 0.0, 0.0
                    self.follower.v_prev = self.follower.w_prev = 0.0
                    self._publish_status("OBJECT_DETECTED", cmd, None, f"inspeksi objek {self.inspecting_box}")
                    self.pub_cmd.publish(cmd)
                    return
                else:
                    self.get_logger().info(f"Selesai inspeksi objek {self.inspecting_box.upper()}. Melanjutkan navigasi...")
                    self.inspected_boxes.add(self.inspecting_box)
                    self.inspecting_box = None

        # Project 1 tidak memakai LiDAR: gunakan geometri gate/kotak/dinding yang diketahui
        # dari field.yaml sebagai sumber rintangan lokal. Sensor points, jika ada, digabung.
        field_obst = self._field_obstacles_in_base()
        if len(self.obst):
            obstacle_points = np.vstack((field_obst, self.obst)) if len(field_obst) else self.obst
        else:
            obstacle_points = field_obst
        sensors_ok = bool(len(obstacle_points) > 0)
        c = self.follower.step(now, dt, self.pose, obstacle_points, sensors_ok, self.enabled)
        cmd.linear.x, cmd.angular.z = float(c.v), float(c.w)
        self.pub_cmd.publish(cmd)
        self._publish_status(c.state, cmd, c, c.fault)

    def _publish_status(self, state, cmd, c, fault):
        s = String()
        d = {"state": state, "v": cmd.linear.x, "w": cmd.angular.z, "fault": fault}
        if c is not None:
            inf = float("inf")
            d.update(wp_index=c.wp_index, progress=round(c.progress, 3), cross_track=round(c.cross_track, 3),
                     min_clearance=-1.0 if c.min_clearance == inf else round(c.min_clearance, 3),
                     front_clearance=-1.0 if c.front_clearance == inf else round(c.front_clearance, 3),
                     repulsion=round(c.repulsion, 3))
        s.data = to_json(d)
        self.pub_status.publish(s)

    def destroy_node(self):
        try:
            self.pub_cmd.publish(Twist())
        except Exception:  # noqa: BLE001
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PathFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
